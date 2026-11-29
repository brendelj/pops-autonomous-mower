# BU04 UART navigation integration — development candidate

**Not approved for powered testing.** This revision preserves original `main` and does not represent validated operational firmware.

## Changes
- Replace the incorrect SPI-only navigation scaffold with 37-byte BU04 UART packet ingestion and checksum/resynchronization.
- Apply surveyed anchor coordinates to a horizontal X/Y solver. Require four fresh configured anchors (250 ms) and ignore Base 0 ranges when more than four configured bases report valid fresh ranges; Base 0 may still communicate.
- Send checksummed `DRV,<throttle>,<steering>*HH` at 10 Hz over the navigation/cart UART, with cart `STATUS` feedback.
- Add a cart-side `ALL_STOP` software latch, disable motor enable, report sensor status, and block steering/pivots while a sonar direction is obstructed or faulty.
- Preserve original Rev10 mixer, calibration values, RC mode switch, wheel compensation, ramping, timeout, watchdog and sonar events.

## S3 candidate wiring
BU04 UART TX (PA2 / UART2 TX) -> S3 RX GPIO16, optional S3 TX GPIO17 -> BU04 RX. Cart RX GPIO18, TX GPIO21 (proposed, **not verified**). Both UARTs 115200 8N1 with shared signal ground. Enable USB CDC on boot to use USB `Serial`.

## USB line commands
`ANCHOR id x y z bias scale`, `SEG ax ay bx by speed`, `HEADING radians yawRadiansPerSecond`, `ARM`, `STOP`, `ALL_STOP`. All coordinates/distances meters; heading is CCW from +X. Anchor calibration and segments are volatile.

## Safety and remaining work
- The heading sensor model and real driver remain unspecified. `HEADING` is a **temporary serial adapter**, not an autonomous heading solution. If fresh heading samples stop, navigation latches ALL STOP when armed.
- No web path upload, path sequence management, polygon/perimeter enforcement, obstacle detour or skipped-pass recording. A `SEG` is only a single line.
- The software ALL STOP persists only until controller power cycle; there is no approved manual reset or independent hardware motor-power cutoff. Do not treat reboot as a safe reset.
- Ground speed from successive UWB fixes is subject to jitter; slip/runaway thresholds and progress confirmation remain provisional.
- Tag height defaults to zero and the 200 m maximum UART range is provisional. Site survey coordinates and compensation require verification.
- These changes were source-reviewed and portable navigation/safety unit tests passed. **No Arduino/ESP32 build or hardware test was performed.** No claim of production readiness.
