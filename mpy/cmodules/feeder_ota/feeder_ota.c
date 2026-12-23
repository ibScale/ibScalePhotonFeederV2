// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2026 ibScale
//
// feeder_ota.c - Native RP2350 hardware A/B partition OTA and untranslated LittleFS block device.
//
// When RP2350 boots Firmware A (0x001000) or Firmware B (0x0E1000), the mask ROM configures
// QMI_ATRANS0 to map the active 896 KB partition to virtual address 0x10000000. Upstream
// rp2_flash.c reads via XIP_BASE + offset, which faults in QMI hardware past 896 KB. This module:
//   1) Exposes _feeder_ota.Flash reading Partition 2 via XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE
//      (0x1C000000 + physical offset) and writing via checked rom_flash_op().
//   2) Exposes RP2350 partition inspection, inactive-slot sector write + verify, CRC-32 readback,
//      rom_explicit_buy() confirmation, and FLASH_UPDATE / NORMAL bootrom reboot helpers.
//   3) Leaves vendor/micropython completely unmodified.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "py/mperrno.h"
#include "py/mphal.h"
#include "py/obj.h"
#include "py/runtime.h"
#include "extmod/vfs.h"

#include "boot/picobin.h"
#include "boot/picoboot_constants.h"
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "hardware/sync.h"
#include "pico/bootrom.h"

extern void rp2_flash_set_timing(void);
extern void feeder_motion_soft_reset(void);

#define FOTA_DEFAULT_SLOT_A_BASE   0x001000u
#define FOTA_DEFAULT_SLOT_A_SIZE   0x0E0000u // 896 KB
#define FOTA_DEFAULT_SLOT_B_BASE   0x0E1000u
#define FOTA_DEFAULT_SLOT_B_SIZE   0x0E0000u // 896 KB
#define FOTA_DEFAULT_LFS_BASE      0x1C1000u
#define FOTA_DEFAULT_LFS_SIZE      0x03E000u // 248 KB
#define FOTA_LFS_PARTITION_ID      0x626c6f636b646576ULL // ASCII "blockdev"

#define FOTA_SECTOR_SIZE           FLASH_SECTOR_SIZE // 4096
#define FOTA_PAGE_SIZE             FLASH_PAGE_SIZE   // 256

#define FOTA_SLOT_NONE             0
#define FOTA_SLOT_A                1
#define FOTA_SLOT_B                2

static uint8_t g_fota_work[4096] __attribute__((aligned(4)));
static uint8_t g_fota_page_buf[FOTA_PAGE_SIZE] __attribute__((aligned(4)));

typedef struct {
    bool initialized;
    bool partitioned;
    uint8_t active_slot;   // 0=unpartitioned, 1=slot_a, 2=slot_b
    uint8_t inactive_slot; // 0=none, 1=slot_a, 2=slot_b
    uint32_t slot_a_base;
    uint32_t slot_a_size;
    uint32_t slot_b_base;
    uint32_t slot_b_size;
    uint32_t lfs_base;
    uint32_t lfs_size;
} fota_state_t;

static fota_state_t g_fota;

static inline uint32_t fota_rd_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint16_t fota_rd_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline const uint8_t *fota_untranslated_ptr(uint32_t phys_offset) {
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + phys_offset);
}

// Validate an RP2350 ARM executable PICOBIN IMAGE_DEF block within the first 4 KB sector.
static bool fota_inspect_sector0(const uint8_t *s0, bool *is_tbyb_out) {
    if (is_tbyb_out != NULL) {
        *is_tbyb_out = false;
    }
    for (uint32_t off = 0; off <= FOTA_SECTOR_SIZE - 16u; off += 4u) {
        if (fota_rd_u32_le(&s0[off]) != PICOBIN_BLOCK_MARKER_START) {
            continue;
        }
        if (s0[off + 4u] != PICOBIN_BLOCK_ITEM_1BS_IMAGE_TYPE || s0[off + 5u] != 1u) {
            continue;
        }
        uint16_t itype = fota_rd_u16_le(&s0[off + 6u]);
        // EXE (0x0001) | ARM (0x0000) | RP2350 (0x1000); ignore security (0x0030) and TBYB (0x8000).
        if ((itype & 0x770fu) != 0x1001u) {
            continue;
        }
        uint32_t scan_end = off + PICOBIN_MAX_IMAGE_DEF_BLOCK_SIZE;
        if (scan_end > FOTA_SECTOR_SIZE - 4u) {
            scan_end = FOTA_SECTOR_SIZE - 4u;
        }
        for (uint32_t end_off = off + 8u; end_off <= scan_end; end_off += 4u) {
            if (fota_rd_u32_le(&s0[end_off]) == PICOBIN_BLOCK_MARKER_END) {
                if (is_tbyb_out != NULL) {
                    *is_tbyb_out = (itype & PICOBIN_IMAGE_TYPE_EXE_TBYB_BITS) != 0u;
                }
                return true;
            }
        }
    }
    return false;
}

static void fota_ensure_init(void) {
    if (g_fota.initialized) {
        return;
    }
    g_fota.partitioned = false;
    g_fota.active_slot = FOTA_SLOT_NONE;
    g_fota.inactive_slot = FOTA_SLOT_NONE;
    g_fota.slot_a_base = FOTA_DEFAULT_SLOT_A_BASE;
    g_fota.slot_a_size = FOTA_DEFAULT_SLOT_A_SIZE;
    g_fota.slot_b_base = FOTA_DEFAULT_SLOT_B_BASE;
    g_fota.slot_b_size = FOTA_DEFAULT_SLOT_B_SIZE;
    g_fota.lfs_base = FOTA_DEFAULT_LFS_BASE;
    g_fota.lfs_size = FOTA_DEFAULT_LFS_SIZE;

    (void)rom_load_partition_table(g_fota_work, sizeof(g_fota_work), false);

    uint32_t pt_buf[64];
    uint32_t req = PT_INFO_PT_INFO | PT_INFO_PARTITION_LOCATION_AND_FLAGS | PT_INFO_PARTITION_ID;
    int nwords = rom_get_partition_table_info(pt_buf, count_of(pt_buf), req);
    if (nwords >= 4 && (pt_buf[0] & PT_INFO_PT_INFO) != 0u) {
        uint32_t pt_count = pt_buf[1] & 0xFFu;
        uint32_t has_pt = (pt_buf[1] >> 8) & 0xFFu;
        uint32_t pos = 4u; // [0]=fields, [1]=count/has_pt, [2..3]=unpartitioned entry
        bool found_lfs = false;
        if (has_pt != 0u && pt_count >= 2u) {
            g_fota.partitioned = true;
            for (uint32_t i = 0; i < pt_count && (int)(pos + 2u) <= nwords; i++) {
                uint32_t loc = pt_buf[pos++];
                uint32_t flg = pt_buf[pos++];
                uint64_t id = 0;
                bool has_id = (flg & PICOBIN_PARTITION_FLAGS_HAS_ID_BITS) != 0u;
                if (has_id) {
                    if ((int)(pos + 2u) > nwords) {
                        break;
                    }
                    id = (uint64_t)pt_buf[pos] | ((uint64_t)pt_buf[pos + 1u] << 32);
                    pos += 2u;
                }
                uint32_t first_sec = (loc >> PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB) & 0x1fffu;
                uint32_t last_sec = (loc >> PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB) & 0x1fffu;
                if (last_sec < first_sec) {
                    continue;
                }
                uint32_t start = first_sec * FOTA_SECTOR_SIZE;
                uint32_t size = (last_sec - first_sec + 1u) * FOTA_SECTOR_SIZE;
                if (i == 0u) {
                    g_fota.slot_a_base = start;
                    g_fota.slot_a_size = size;
                } else if (i == 1u) {
                    g_fota.slot_b_base = start;
                    g_fota.slot_b_size = size;
                }
                if (has_id && id == FOTA_LFS_PARTITION_ID) {
                    g_fota.lfs_base = start;
                    g_fota.lfs_size = size;
                    found_lfs = true;
                } else if (!found_lfs && i == 2u) {
                    g_fota.lfs_base = start;
                    g_fota.lfs_size = size;
                }
            }
        }
    }

    intptr_t phys = rom_flash_runtime_to_storage_addr(XIP_BASE);
    if (g_fota.partitioned && phys >= (intptr_t)XIP_BASE) {
        uint32_t active_off = (uint32_t)(phys - (intptr_t)XIP_BASE);
        if (active_off == g_fota.slot_a_base) {
            g_fota.active_slot = FOTA_SLOT_A;
            g_fota.inactive_slot = FOTA_SLOT_B;
        } else if (active_off == g_fota.slot_b_base) {
            g_fota.active_slot = FOTA_SLOT_B;
            g_fota.inactive_slot = FOTA_SLOT_A;
        }
    }

    g_fota.initialized = true;
}

static bool fota_slot_bounds(int slot_id, uint32_t *base_out, uint32_t *size_out) {
    fota_ensure_init();
    if (slot_id == FOTA_SLOT_A) {
        *base_out = g_fota.slot_a_base;
        *size_out = g_fota.slot_a_size;
        return true;
    }
    if (slot_id == FOTA_SLOT_B) {
        *base_out = g_fota.slot_b_base;
        *size_out = g_fota.slot_b_size;
        return true;
    }
    return false;
}

// Flash erase/program (and explicit_buy, which rewrites sector 0) take the QSPI flash out of
// XIP mode. Core 0 interrupts must stay masked for the whole ROM call, as upstream rp2_flash.c
// does, or any IRQ handler executing from flash (USB, UART, timers) faults mid-operation.
// Core 1 runs only from SRAM with PRIMASK set (PICO_FLASH_ASSUME_CORE1_SAFE), so it needs no
// lockout. Flash timing is restored before interrupts are re-enabled.
static inline uint32_t fota_begin_critical(void) {
    return save_and_disable_interrupts();
}

static inline void fota_end_critical(uint32_t irq_state) {
    rp2_flash_set_timing();
    restore_interrupts(irq_state);
}

static int fota_flash_erase(uint32_t phys_offset, uint32_t size) {
    cflash_flags_t flags = {
        .flags = (CFLASH_SECLEVEL_VALUE_SECURE << CFLASH_SECLEVEL_LSB) |
                 (CFLASH_ASPACE_VALUE_STORAGE << CFLASH_ASPACE_LSB) |
                 (CFLASH_OP_VALUE_ERASE << CFLASH_OP_LSB),
    };
    uint32_t irq = fota_begin_critical();
    int rc = rom_flash_op(flags, (uintptr_t)(XIP_BASE + phys_offset), size, NULL);
    fota_end_critical(irq);
    return rc;
}

static int fota_flash_program(uint32_t phys_offset, const uint8_t *src, uint32_t size) {
    cflash_flags_t flags = {
        .flags = (CFLASH_SECLEVEL_VALUE_SECURE << CFLASH_SECLEVEL_LSB) |
                 (CFLASH_ASPACE_VALUE_STORAGE << CFLASH_ASPACE_LSB) |
                 (CFLASH_OP_VALUE_PROGRAM << CFLASH_OP_LSB),
    };
    if ((uintptr_t)src >= (uintptr_t)SRAM_BASE) {
        uint32_t irq = fota_begin_critical();
        int rc = rom_flash_op(flags, (uintptr_t)(XIP_BASE + phys_offset), size, (uint8_t *)src);
        fota_end_critical(irq);
        return rc;
    }
    // Bounce through SRAM if caller passed a flash/XIP buffer.
    uint32_t done = 0;
    while (done < size) {
        uint32_t chunk = size - done;
        if (chunk > FOTA_PAGE_SIZE) {
            chunk = FOTA_PAGE_SIZE;
        }
        memcpy(g_fota_page_buf, src + done, chunk);
        uint32_t irq = fota_begin_critical();
        int rc = rom_flash_op(flags, (uintptr_t)(XIP_BASE + phys_offset + done), chunk, g_fota_page_buf);
        fota_end_critical(irq);
        if (rc != BOOTROM_OK) {
            return rc;
        }
        done += chunk;
    }
    return BOOTROM_OK;
}

static uint32_t fota_crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint32_t b = 0; b < 8u; b++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc;
}

// ------------------------------------------------------------------ _feeder_ota.Flash block device

typedef struct _fota_flash_obj_t {
    mp_obj_base_t base;
    uint32_t phys_base;
    uint32_t size;
} fota_flash_obj_t;

const mp_obj_type_t fota_flash_type;

static mp_obj_t fota_flash_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *args) {
    (void)n_args;
    (void)n_kw;
    (void)args;
    fota_ensure_init();
    fota_flash_obj_t *self = mp_obj_malloc(fota_flash_obj_t, type);
    self->phys_base = g_fota.lfs_base;
    self->size = g_fota.lfs_size;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t fota_flash_readblocks(size_t n_args, const mp_obj_t *args) {
    fota_flash_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    uint32_t offset = (uint32_t)mp_obj_get_int(args[1]) * FOTA_SECTOR_SIZE;
    mp_buffer_info_t bi;
    mp_get_buffer_raise(args[2], &bi, MP_BUFFER_WRITE);
    if (n_args == 4) {
        offset += (uint32_t)mp_obj_get_int(args[3]);
    }
    if (offset > self->size || bi.len > self->size - offset) {
        mp_raise_ValueError(MP_ERROR_TEXT("flash read out of bounds"));
    }
    if (bi.len > 0) {
        memcpy(bi.buf, fota_untranslated_ptr(self->phys_base + offset), bi.len);
    }
    mp_event_handle_nowait();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fota_flash_readblocks_obj, 3, 4, fota_flash_readblocks);

static mp_obj_t fota_flash_writeblocks(size_t n_args, const mp_obj_t *args) {
    fota_flash_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    uint32_t offset = (uint32_t)mp_obj_get_int(args[1]) * FOTA_SECTOR_SIZE;
    mp_buffer_info_t bi;
    mp_get_buffer_raise(args[2], &bi, MP_BUFFER_READ);
    if (n_args == 4) {
        offset += (uint32_t)mp_obj_get_int(args[3]);
    }
    if (offset > self->size || bi.len > self->size - offset) {
        mp_raise_ValueError(MP_ERROR_TEXT("flash write out of bounds"));
    }
    if (bi.len == 0) {
        return mp_const_none;
    }
    if (n_args == 3) {
        uint32_t erase_len = ((uint32_t)bi.len + (FOTA_SECTOR_SIZE - 1u)) & ~(FOTA_SECTOR_SIZE - 1u);
        if (offset + erase_len > self->size) {
            mp_raise_ValueError(MP_ERROR_TEXT("flash erase out of bounds"));
        }
        int erc = fota_flash_erase(self->phys_base + offset, erase_len);
        if (erc != BOOTROM_OK) {
            mp_raise_OSError(MP_EIO);
        }
    }
    int prc = fota_flash_program(self->phys_base + offset, (const uint8_t *)bi.buf, (uint32_t)bi.len);
    mp_event_handle_nowait();
    if (prc != BOOTROM_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fota_flash_writeblocks_obj, 3, 4, fota_flash_writeblocks);

static mp_obj_t fota_flash_ioctl(mp_obj_t self_in, mp_obj_t cmd_in, mp_obj_t arg_in) {
    fota_flash_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_int_t cmd = mp_obj_get_int(cmd_in);
    switch (cmd) {
        case MP_BLOCKDEV_IOCTL_INIT:
        case MP_BLOCKDEV_IOCTL_DEINIT:
        case MP_BLOCKDEV_IOCTL_SYNC:
            return MP_OBJ_NEW_SMALL_INT(0);
        case MP_BLOCKDEV_IOCTL_BLOCK_COUNT:
            return MP_OBJ_NEW_SMALL_INT((mp_int_t)(self->size / FOTA_SECTOR_SIZE));
        case MP_BLOCKDEV_IOCTL_BLOCK_SIZE:
            return MP_OBJ_NEW_SMALL_INT(FOTA_SECTOR_SIZE);
        case MP_BLOCKDEV_IOCTL_BLOCK_ERASE: {
            uint32_t offset = (uint32_t)mp_obj_get_int(arg_in) * FOTA_SECTOR_SIZE;
            if (offset > self->size || FOTA_SECTOR_SIZE > self->size - offset) {
                return MP_OBJ_NEW_SMALL_INT(-MP_EINVAL);
            }
            int rc = fota_flash_erase(self->phys_base + offset, FOTA_SECTOR_SIZE);
            return MP_OBJ_NEW_SMALL_INT(rc == BOOTROM_OK ? 0 : -MP_EIO);
        }
        default:
            return mp_const_none;
    }
}
static MP_DEFINE_CONST_FUN_OBJ_3(fota_flash_ioctl_obj, fota_flash_ioctl);

static const mp_rom_map_elem_t fota_flash_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_readblocks), MP_ROM_PTR(&fota_flash_readblocks_obj) },
    { MP_ROM_QSTR(MP_QSTR_writeblocks), MP_ROM_PTR(&fota_flash_writeblocks_obj) },
    { MP_ROM_QSTR(MP_QSTR_ioctl), MP_ROM_PTR(&fota_flash_ioctl_obj) },
};
static MP_DEFINE_CONST_DICT(fota_flash_locals_dict, fota_flash_locals_dict_table);

MP_DEFINE_CONST_OBJ_TYPE(
    fota_flash_type,
    MP_QSTR_Flash,
    MP_TYPE_FLAG_NONE,
    make_new, fota_flash_make_new,
    locals_dict, &fota_flash_locals_dict
);

// ------------------------------------------------------------------ OTA module functions

static mp_obj_t fota_info(void) {
    fota_ensure_init();
    boot_info_t bi;
    memset(&bi, 0, sizeof(bi));
    bool has_bi = rom_get_boot_info(&bi) != 0;
    bool buy_pending = has_bi && ((bi.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING) != 0u);
    bool other_valid = false;

    uint32_t base = 0, size = 0;
    if (g_fota.partitioned && fota_slot_bounds(g_fota.active_slot, &base, &size)) {
        bool active_tbyb = false;
        if (fota_inspect_sector0(fota_untranslated_ptr(base), &active_tbyb) && active_tbyb) {
            buy_pending = true;
        }
    }
    if (g_fota.partitioned && fota_slot_bounds(g_fota.inactive_slot, &base, &size)) {
        bool dummy_tbyb = false;
        other_valid = fota_inspect_sector0(fota_untranslated_ptr(base), &dummy_tbyb);
    }

    mp_obj_t tup[13] = {
        mp_obj_new_bool(g_fota.partitioned),
        MP_OBJ_NEW_SMALL_INT(g_fota.active_slot),
        MP_OBJ_NEW_SMALL_INT(g_fota.inactive_slot),
        mp_obj_new_bool(buy_pending),
        mp_obj_new_bool(other_valid),
        mp_obj_new_int_from_uint(g_fota.slot_a_base),
        mp_obj_new_int_from_uint(g_fota.slot_a_size),
        mp_obj_new_int_from_uint(g_fota.slot_b_base),
        mp_obj_new_int_from_uint(g_fota.slot_b_size),
        mp_obj_new_int_from_uint(g_fota.lfs_base),
        mp_obj_new_int_from_uint(g_fota.lfs_size),
        MP_OBJ_NEW_SMALL_INT(has_bi ? (mp_int_t)bi.boot_type : -1),
        MP_OBJ_NEW_SMALL_INT(has_bi ? (mp_int_t)bi.tbyb_and_update_info : 0),
    };
    return mp_obj_new_tuple(13, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(fota_info_obj, fota_info);

static mp_obj_t fota_read_slot_sector0(mp_obj_t slot_obj) {
    int slot_id = mp_obj_get_int(slot_obj);
    uint32_t base = 0, size = 0;
    if (!fota_slot_bounds(slot_id, &base, &size) || size < FOTA_SECTOR_SIZE) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid slot id"));
    }
    return mp_obj_new_bytes(fota_untranslated_ptr(base), FOTA_SECTOR_SIZE);
}
static MP_DEFINE_CONST_FUN_OBJ_1(fota_read_slot_sector0_obj, fota_read_slot_sector0);

static mp_obj_t fota_slot_crc32(size_t n_args, const mp_obj_t *args) {
    int slot_id = mp_obj_get_int(args[0]);
    uint32_t length = (uint32_t)mp_obj_get_int(args[1]);
    uint32_t base = 0, size = 0;
    if (!fota_slot_bounds(slot_id, &base, &size) || length > size) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid slot or length"));
    }
    const uint8_t *s0_override = NULL;
    if (n_args >= 3 && args[2] != mp_const_none) {
        mp_buffer_info_t bi;
        mp_get_buffer_raise(args[2], &bi, MP_BUFFER_READ);
        if (bi.len != FOTA_SECTOR_SIZE) {
            mp_raise_ValueError(MP_ERROR_TEXT("sector0 override must be 4096 bytes"));
        }
        s0_override = (const uint8_t *)bi.buf;
    }

    uint32_t crc = 0xFFFFFFFFu;
    uint32_t done = 0;
    if (s0_override != NULL && length > 0) {
        uint32_t first = (length < FOTA_SECTOR_SIZE) ? length : FOTA_SECTOR_SIZE;
        crc = fota_crc32_update(crc, s0_override, first);
        done = first;
    }
    while (done < length) {
        uint32_t chunk = length - done;
        if (chunk > 65536u) {
            chunk = 65536u;
        }
        crc = fota_crc32_update(crc, fota_untranslated_ptr(base + done), chunk);
        done += chunk;
        mp_event_handle_nowait();
    }
    return mp_obj_new_int_from_uint(crc ^ 0xFFFFFFFFu);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fota_slot_crc32_obj, 2, 3, fota_slot_crc32);

static mp_obj_t fota_erase_slot_sector0(mp_obj_t slot_obj) {
    int slot_id = mp_obj_get_int(slot_obj);
    uint32_t base = 0, size = 0;
    if (!fota_slot_bounds(slot_id, &base, &size) || !g_fota.partitioned || slot_id != g_fota.inactive_slot) {
        mp_raise_ValueError(MP_ERROR_TEXT("can only erase inactive slot in partitioned mode"));
    }
    int rc = fota_flash_erase(base, FOTA_SECTOR_SIZE);
    if (rc != BOOTROM_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(fota_erase_slot_sector0_obj, fota_erase_slot_sector0);

static mp_obj_t fota_write_slot_sector(mp_obj_t slot_obj, mp_obj_t off_obj, mp_obj_t data_obj) {
    int slot_id = mp_obj_get_int(slot_obj);
    uint32_t offset = (uint32_t)mp_obj_get_int(off_obj);
    mp_buffer_info_t bi;
    mp_get_buffer_raise(data_obj, &bi, MP_BUFFER_READ);
    uint32_t base = 0, size = 0;
    if (!fota_slot_bounds(slot_id, &base, &size) || !g_fota.partitioned || slot_id != g_fota.inactive_slot) {
        mp_raise_ValueError(MP_ERROR_TEXT("can only write inactive slot in partitioned mode"));
    }
    if ((offset & (FOTA_SECTOR_SIZE - 1u)) != 0u || bi.len != FOTA_SECTOR_SIZE || offset + FOTA_SECTOR_SIZE > size) {
        mp_raise_ValueError(MP_ERROR_TEXT("sector write must be 4096-aligned and 4096 bytes within slot"));
    }
    uint32_t phys = base + offset;
    int erc = fota_flash_erase(phys, FOTA_SECTOR_SIZE);
    if (erc != BOOTROM_OK) {
        mp_raise_OSError(MP_EIO);
    }
    int prc = fota_flash_program(phys, (const uint8_t *)bi.buf, FOTA_SECTOR_SIZE);
    if (prc != BOOTROM_OK) {
        mp_raise_OSError(MP_EIO);
    }
    if (memcmp(fota_untranslated_ptr(phys), bi.buf, FOTA_SECTOR_SIZE) != 0) {
        mp_raise_OSError(MP_EIO);
    }
    mp_event_handle_nowait();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_3(fota_write_slot_sector_obj, fota_write_slot_sector);

static mp_obj_t fota_explicit_buy(void) {
    fota_ensure_init();
    uint32_t irq = fota_begin_critical();
    int rc = rom_explicit_buy(g_fota_work, sizeof(g_fota_work));
    fota_end_critical(irq);
    if (rc < 0) {
        mp_raise_OSError(MP_EIO);
    }
    return MP_OBJ_NEW_SMALL_INT(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_0(fota_explicit_buy_obj, fota_explicit_buy);

static mp_obj_t fota_reboot_flash_update(size_t n_args, const mp_obj_t *args) {
    int slot_id = mp_obj_get_int(args[0]);
    uint32_t delay_ms = (n_args >= 2) ? (uint32_t)mp_obj_get_int(args[1]) : 80u;
    uint32_t base = 0, size = 0;
    if (!fota_slot_bounds(slot_id, &base, &size) || !g_fota.partitioned) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid target partition"));
    }
    feeder_motion_soft_reset();
    int rc = rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE, delay_ms, XIP_BASE + base, 0u);
    if (rc < 0) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fota_reboot_flash_update_obj, 1, 2, fota_reboot_flash_update);

static mp_obj_t fota_reboot_normal(size_t n_args, const mp_obj_t *args) {
    uint32_t delay_ms = (n_args >= 1) ? (uint32_t)mp_obj_get_int(args[0]) : 80u;
    feeder_motion_soft_reset();
    int rc = rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_NORMAL, delay_ms, 0u, 0u);
    if (rc < 0) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fota_reboot_normal_obj, 0, 1, fota_reboot_normal);

static const mp_rom_map_elem_t fota_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR__feeder_ota) },
    { MP_ROM_QSTR(MP_QSTR_Flash), MP_ROM_PTR(&fota_flash_type) },
    { MP_ROM_QSTR(MP_QSTR_info), MP_ROM_PTR(&fota_info_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_slot_sector0), MP_ROM_PTR(&fota_read_slot_sector0_obj) },
    { MP_ROM_QSTR(MP_QSTR_slot_crc32), MP_ROM_PTR(&fota_slot_crc32_obj) },
    { MP_ROM_QSTR(MP_QSTR_erase_slot_sector0), MP_ROM_PTR(&fota_erase_slot_sector0_obj) },
    { MP_ROM_QSTR(MP_QSTR_write_slot_sector), MP_ROM_PTR(&fota_write_slot_sector_obj) },
    { MP_ROM_QSTR(MP_QSTR_explicit_buy), MP_ROM_PTR(&fota_explicit_buy_obj) },
    { MP_ROM_QSTR(MP_QSTR_reboot_flash_update), MP_ROM_PTR(&fota_reboot_flash_update_obj) },
    { MP_ROM_QSTR(MP_QSTR_reboot_normal), MP_ROM_PTR(&fota_reboot_normal_obj) },
};
static MP_DEFINE_CONST_DICT(fota_module_globals, fota_module_globals_table);

const mp_obj_module_t mp_module_feeder_ota = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&fota_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR__feeder_ota, mp_module_feeder_ota);
