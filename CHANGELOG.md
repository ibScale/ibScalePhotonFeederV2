# Changelog

Firmware versions follow [Semantic Versioning](https://semver.org/). Hardware revisions are noted where they matter.

## 2.0.0 - Untested

**This version has not been tested on real hardware yet.** It has only passed the host tests and a full build.

First public release, for `Feeder_RP2350` hardware Rev `2.0.0` with an RP2354A A4.

- 5 kHz motion control on Core 1, with current-limited drive and constant-tension peel.
- Photon protocol over RS-485, plus optional GluonPNP extension commands.
- Slot addressing from the rail's DS28E07 EEPROM.
- Unloaded calibration and loaded-tape tuning from the USB console.
- A/B firmware updates over USB or RS-485, with trial boot, automatic revert, and rollback. Updates are not signed.
- Stored part number (`app.part_number`) that external software can read and set over RS-485.
- Optional MT6701 output-shaft encoder.
