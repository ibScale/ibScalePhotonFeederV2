# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# rs485.py - RS-485 transport: zero-alloc RX ringbuffer, early address filter, PIO1 SM1 auto-DE TX.
#
# THVD1400D 500 kbps half-duplex transceiver on UART0; pins set by rs485.pin_*.
#
# RX path:
#   - UART RXIDLE reads exactly uart.any() bytes into a preallocated scratch buffer via
#     readinto(buf, nbytes). A plain readinto(buf) would keep waiting timeout_char (5 ms) for
#     bytes that never come, stalling Core 0 on every bus packet, including other nodes' traffic.
#   - _burst_relevant() walks concatenated frames in the burst and silently drops bursts whose
#     every cleanly-framed packet belongs to other nodes before copying into the ringbuffer.
#   - Relevant bursts are copied into a preallocated bytearray slab (zero heap allocation) and
#     rx_flag (asyncio.ThreadSafeFlag) wakes the Core 0 protocol task immediately.
#
# TX path:
#   - When rp2 is available, rs485.pio_tx is True, and pin_re == pin_de + 1 (GP2=DE, GP3=~RE on
#     Feeder_RP2350), PIO1 SM1 drives TX (GP0) + DE/~RE (GP2/GP3) via hardware sideset at
#     8x baudrate. Standard 6-8 byte Photon replies fit entirely in the 8-deep JOIN_TX FIFO
#     with zero CPU spin-wait; DE/~RE drops on the exact final stop-bit clock edge.
#   - Shares PIO1 instruction memory with OneWirePIO (PIO1 SM0): 17 + 12 = 29 / 32 instructions.
#   - Falls back to UART.write() + txdone() when PIO TX is disabled or unavailable.

from array import array
import time

try:
    import machine
    from machine import UART, Pin
except ImportError:
    machine = None
    UART = None
    Pin = None

try:
    import rp2
except ImportError:
    rp2 = None

from ..core.async_compat import ThreadSafeFlag
from ..core.logger import get_logger

_MAX_PACKET = 260   # Photon: 5 header bytes + up to 255 payload bytes
_SCRATCH_SIZE = 2 * _MAX_PACKET
_BROADCAST_ADDR = 0xFF
_PIO_TX_BLOCK = 1
_PIO_TX_SM_IDX = 1  # SM1 on PIO1 (SM0 is reserved for OneWirePIO)
_PIO_TX_SM_ID = _PIO_TX_BLOCK * 4 + _PIO_TX_SM_IDX

if rp2 is not None and hasattr(rp2, "asm_pio"):
    @rp2.asm_pio(
        sideset_init=(rp2.PIO.OUT_LOW, rp2.PIO.OUT_LOW),
        out_init=rp2.PIO.OUT_HIGH,
        set_init=rp2.PIO.OUT_HIGH,
        out_shiftdir=rp2.PIO.SHIFT_RIGHT,
        fifo_join=rp2.PIO.JOIN_TX,
    )
    def _rs485_tx_pio():
        # 12 instructions, clocked at 8 * baudrate (1 bit = 8 cycles).
        # Sideset bits: bit 0 = DE, bit 1 = ~RE (0 = RX listening, 3 = TX driving/no echo).
        # Each TX FIFO word is (0x100 | byte) so non-blocking pull yields 0 when FIFO is empty.
        wrap_target()
        pull(block).side(0)             # DE=0, ~RE=0; wait for first byte
        nop().side(3)[3]                # DE=1, ~RE=1; 0.5-bit driver enable settle
        label("byte_start")
        set(pins, 0).side(3)[6]         # Start bit low (7 + 1 cycles with set y below)
        set(y, 7).side(3)               # 8 data bits
        label("bitloop")
        out(pins, 1).side(3)[6]         # Data bit LSB first (7 cycles)
        jmp(y_dec, "bitloop").side(3)   # +1 cycle = 8 cycles/bit
        set(pins, 1).side(3)[3]         # Stop bit high (first 4 cycles)
        set(x, 0).side(3)               # Value copied into OSR if FIFO is empty (cycle 5)
        pull(noblock).side(3)           # Fetch next byte or OSR <- X (0) (cycle 6)
        mov(y, osr).side(3)             # Copy to Y (cycle 7)
        jmp(y_dec, "byte_start").side(3)# More bytes queued -> next start bit after cycle 8
        nop().side(3)[3]                # Last byte -> hold driven stop bit 0.5 bit for slew
        wrap()
else:
    _rs485_tx_pio = None


def burst_relevant(buf, n, addr):
    """
    Return True if the burst in buf[:n] may contain a packet for addr or broadcast (0xFF),
    or if framing is malformed (so the protocol layer can account for errors/noise).
    Returns False only when EVERY concatenated frame is cleanly bounded and for other nodes.
    """
    if addr is None:
        return True
    if n < 6:
        return True
    off = 0
    while off < n:
        if off + 6 > n:
            return True
        plen = buf[off + 3]
        if plen < 1:
            return True
        end = off + 5 + plen
        if end > n:
            return True
        to = buf[off]
        if to == addr or to == _BROADCAST_ADDR:
            return True
        off = end
    return False


class RS485:
    """
    Half-duplex RS-485 transport with zero-alloc RX ringbuffer, early address filter,
    asyncio ThreadSafeFlag notification, and optional PIO1 SM1 auto-DE TX.
    """

    name = "rs485"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("rs485")
        self.started = False

        self.uart_id = config.require("rs485.uart_id")
        self.baudrate = config.require("rs485.baudrate")
        self.pin_tx_num = config.require("rs485.pin_tx")
        self.pin_rx_num = config.require("rs485.pin_rx")
        self.pin_re_num = config.require("rs485.pin_re")
        self.pin_de_num = config.require("rs485.pin_de")
        self.use_pio_tx = bool(config.get("rs485.pio_tx", True))
        self.max_chunks = config.require("rs485.max_chunks")

        # Preallocated ringbuffer slab + scratch buffer (zero heap churn on RX)
        self._slot_cap = _SCRATCH_SIZE
        self._slab = bytearray(self.max_chunks * self._slot_cap)
        self._slab_mv = memoryview(self._slab)
        self._slot_len = array("H", [0] * self.max_chunks)
        self._head = 0
        self._tail = 0
        self._count = 0
        self._scratch = bytearray(_SCRATCH_SIZE)
        self._scratch_mv = memoryview(self._scratch)

        self._filter_addr = None
        self.rx_flag = ThreadSafeFlag()

        self.rx_chunks = 0
        self.rx_filtered = 0
        self.rx_dropped = 0
        self.tx_packets = 0
        self.tx_mode = "mock"

        self._pin_re = None
        self._pin_de = None
        self._pin_tx = None
        self.uart = None
        self._tx_sm = None

    def set_address_filter(self, addr):
        """Filter out cleanly-framed bursts aimed exclusively at other nodes (None disables)."""
        self._filter_addr = None if addr is None else (int(addr) & 0xFF)

    def start(self):
        """Claim direction pins, UART, and (when eligible) PIO1 SM1 auto-DE transmitter."""
        self.started = True
        if Pin is None or UART is None:
            self.tx_mode = "mock"
            self._log.warning("Hardware UART/Pin not available (running in host/mock mode)")
            return

        self._pin_de = Pin(self.pin_de_num, Pin.OUT, value=0)
        self._pin_re = Pin(self.pin_re_num, Pin.OUT, value=0)
        self._pin_tx = Pin(self.pin_tx_num, Pin.OUT, value=1)
        self.uart = UART(
            self.uart_id,
            baudrate=self.baudrate,
            tx=self._pin_tx,
            rx=Pin(self.pin_rx_num),
            rxbuf=_SCRATCH_SIZE,
            timeout=10,
            timeout_char=5,
        )

        # Optional PIO1 SM1 auto-DE/~RE TX (requires adjacent DE and ~RE: pin_re == pin_de + 1)
        self._tx_sm = None
        if (self.use_pio_tx and rp2 is not None and _rs485_tx_pio is not None
                and self.pin_re_num == self.pin_de_num + 1):
            try:
                tx_pin = Pin(self.pin_tx_num, Pin.OUT, value=1)
                de_pin = Pin(self.pin_de_num, Pin.OUT, value=0)
                Pin(self.pin_re_num, Pin.OUT, value=0)
                self._tx_sm = rp2.StateMachine(
                    _PIO_TX_SM_ID,
                    _rs485_tx_pio,
                    freq=self.baudrate * 8,
                    out_base=tx_pin,
                    set_base=tx_pin,
                    sideset_base=de_pin,
                )
                self._tx_sm.active(1)
                self.tx_mode = "pio1_sm1"
            except Exception as e:
                self._tx_sm = None
                self._log.warning("PIO RS-485 TX unavailable (%s); using UART TX fallback", e)

        if self._tx_sm is None:
            self.tx_mode = "uart"

        self._arm_rx()
        self._log.info(
            "RS-485 on UART%d @ %d baud (TX=GP%d RX=GP%d DE=GP%d ~RE=GP%d), tx=%s, rxbuf=%dx%d",
            self.uart_id, self.baudrate, self.pin_tx_num, self.pin_rx_num,
            self.pin_de_num, self.pin_re_num, self.tx_mode, self.max_chunks, self._slot_cap,
        )

    # ------------------------------------------------------------------ RX

    def _arm_rx(self):
        self.uart.irq(trigger=UART.IRQ_RXIDLE, handler=self._on_rxidle)

    def _read_available(self, uart):
        """Read only the bytes already received (no inter-character wait). Returns count."""
        avail = uart.any()
        if not avail:
            return 0
        if avail > _SCRATCH_SIZE:
            avail = _SCRATCH_SIZE
        return uart.readinto(self._scratch_mv, avail) or 0

    def _on_rxidle(self, uart):
        n = self._read_available(uart)
        if not n:
            return
        if not burst_relevant(self._scratch_mv, n, self._filter_addr):
            self.rx_filtered += 1
            return
        self._queue_buf(self._scratch_mv, n)

    def _queue_buf(self, src, n):
        if n <= 0:
            return
        if n > self._slot_cap:
            n = self._slot_cap
        state = machine.disable_irq() if machine is not None else None
        try:
            if self._count >= self.max_chunks:
                # Drop oldest burst so newest traffic survives
                self._head = (self._head + 1) % self.max_chunks
                self._count -= 1
                self.rx_dropped += 1
            slot = self._tail
            base = slot * self._slot_cap
            self._slab_mv[base:base + n] = src[:n]
            self._slot_len[slot] = n
            self._tail = (slot + 1) % self.max_chunks
            self._count += 1
            self.rx_chunks += 1
        finally:
            if state is not None:
                machine.enable_irq(state)
        self.rx_flag.set()

    def peek_chunk_view(self):
        """Return a zero-alloc memoryview of the oldest burst (call consume_chunk() after)."""
        state = machine.disable_irq() if machine is not None else None
        try:
            if self._count == 0:
                return None
            slot = self._head
            n = self._slot_len[slot]
            base = slot * self._slot_cap
            return self._slab_mv[base:base + n]
        finally:
            if state is not None:
                machine.enable_irq(state)

    def consume_chunk(self):
        """Release the oldest burst returned by peek_chunk_view()."""
        state = machine.disable_irq() if machine is not None else None
        try:
            if self._count > 0:
                self._head = (self._head + 1) % self.max_chunks
                self._count -= 1
        finally:
            if state is not None:
                machine.enable_irq(state)

    def pending(self):
        """Number of bursts waiting."""
        return self._count

    # ------------------------------------------------------------------ TX

    def _set_tx_mode(self):
        self._pin_de(1)
        self._pin_re(1)

    def _set_rx_mode(self):
        self._pin_de(0)
        self._pin_re(0)

    def _send_pio(self, packet):
        sm = self._tx_sm
        byte_us = max(20, 12_000_000 // max(1, self.baudrate))
        for b in packet:
            deadline = time.ticks_add(time.ticks_us(), byte_us * 16 + 2000)
            while sm.tx_fifo() >= 8:
                if time.ticks_diff(deadline, time.ticks_us()) < 0:
                    raise OSError("PIO TX FIFO stalled")
            sm.put(0x100 | b)
        self.tx_packets += 1
        return True

    def send_packet(self, packet):
        """
        Transmit one packet. With PIO1 SM1 enabled, short packets (<= 8 B) return immediately
        with hardware auto-DE/~RE drop on the exact stop-bit edge; otherwise uses UART TX fallback.
        """
        if not packet or not isinstance(packet, (bytes, bytearray, memoryview)):
            self._log.error("Invalid packet: %r", packet)
            return False
        if self._tx_sm is not None:
            try:
                return self._send_pio(packet)
            except Exception as e:
                self._log.error("PIO TX failed: %s", e)
                return False
        if self.uart is None:
            self.tx_packets += 1
            return True

        self.uart.irq(None)
        n = self._read_available(self.uart)
        if n and burst_relevant(self._scratch_mv, n, self._filter_addr):
            self._queue_buf(self._scratch_mv, n)
        self._set_tx_mode()
        try:
            self.uart.write(packet)
            deadline = time.ticks_add(time.ticks_ms(), 100 + len(packet) * 10 * 1000 // self.baudrate)
            while not self.uart.txdone():
                if time.ticks_diff(deadline, time.ticks_ms()) < 0:
                    self._log.warning("TX timeout waiting for txdone")
                    break
            self.tx_packets += 1
            return True
        except Exception as e:
            self._log.error("TX failed: %s", e)
            return False
        finally:
            if hasattr(self.uart, "any") and self.uart.any():
                self.uart.read()
            self._arm_rx()
            self._set_rx_mode()

    # ------------------------------------------------------------------ lifecycle

    def shutdown(self):
        """Stop receiving, disable PIO TX SM, and leave transceiver listening (driver off)."""
        if self.uart is not None:
            self.uart.irq(None)
        if self._tx_sm is not None:
            try:
                self._tx_sm.active(0)
            except Exception:
                pass
            self._tx_sm = None
        if Pin is not None and self._pin_de is not None:
            self._pin_de = Pin(self.pin_de_num, Pin.OUT, value=0)
            self._pin_re = Pin(self.pin_re_num, Pin.OUT, value=0)
        elif self._pin_de is not None:
            self._set_rx_mode()
        self.started = False
        self._log.debug("RS-485 shut down (driver off).")

    def __repr__(self):
        return "<RS485: UART{} @ {} baud tx={} rx={} filtered={} dropped={} tx_pkts={} pending={}>".format(
            self.uart_id, self.baudrate, self.tx_mode, self.rx_chunks,
            self.rx_filtered, self.rx_dropped, self.tx_packets, self._count)
