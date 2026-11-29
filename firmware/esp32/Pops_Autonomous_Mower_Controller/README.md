# ESP32-S3 autonomous navigation firmware
Revision: cart Rev13 range telemetry / discovery-hold candidate (2026-11-29). **Unvalidated; motor power must remain disconnected during bench evaluation.**

## Responsibility and data flow
The navigation controller receives BU04 ranges, estimates X/Y, compares actual position and heading with a requested line segment, and sends normalized throttle and steering. It does not directly drive motors or read the RC receiver.

```mermaid
flowchart TD
 A[BU04 Base 0 UART] --> B[Frame parser and checksum]
 B --> C[Fresh surveyed ranges]
 C --> D[X/Y solver]
 H[Temporary heading input] --> E[Path tracking]
 D --> E
 P[USB segment command] --> E
 E --> F[Safety supervisor]
 S[Cart STATUS and RANGE feedback] --> F
 U[Independent front/rear sonar] --> F
 F --> Q[Discovery pending hold]
 F --> G[DRV or ALL_STOP]
 G --> S
```

## Functional pinout (physical header order not verified)

```text
==========================================================================================
 POPS' AUTONOMOUS MOWER - ESP32-S3 AUTONOMOUS NAVIGATION CONTROLLER
==========================================================================================
 BOARD / HARDWARE
 -----------------------------------------------------------------------------------------
 ESP32-S3 development board; exact physical header order not verified.
 Functional wiring below is NOT a physical header layout. Do not infer pin positions.
 All GPIO numbers match the current sketch. Proposed assignments require board verification.

                         .------------------------.
 FRONT JSN TRIG     <----| GPIO4                  |
 FRONT JSN ECHO     ---->| GPIO5                  |
 REAR JSN TRIG      <----| GPIO6                  |
 REAR JSN ECHO      ---->| GPIO7      ESP32-S3    |
 BU04 PA2 TX        ---->| GPIO16 RX1             |
 BU04 optional RX   <----| GPIO17 TX1             |
 CART GPIO17 TX     ---->| GPIO18 RX2             |
 CART GPIO16 RX     <----| GPIO21 TX2             |
 COMMON GROUND      -----| GND                    |
                         | Native USB / CDC       |
                         '------------------------'

 GPIO ASSIGNMENTS - CURRENT SOURCE
 -----------------------------------------------------------------------------------------
 GPIO4   OUTPUT   FRONT JSN TRIG
 GPIO5   INPUT    FRONT JSN ECHO (5V -> 3.3V level conversion)
 GPIO6   OUTPUT   REAR JSN TRIG
 GPIO7   INPUT    REAR JSN ECHO (5V -> 3.3V level conversion)
 GPIO16  INPUT    BU04 UART RX1 <- PA2 TX
 GPIO17  OUTPUT   BU04 UART TX1 -> optional BU04 RX
 GPIO18  INPUT    CART UART RX2 <- cart GPIO17 TX
 GPIO21  OUTPUT   CART UART TX2 -> cart GPIO16 RX
 GND              COMMON SIGNAL GROUND
 USB              NATIVE USB CDC CONSOLE

 Both UARTs: 115200 baud, 8N1, compatible 3.3V logic.
 Both JSN sensors: regulated +5V supply, common ground.
 Compass, accelerometer and SD card: NOT ASSIGNED in this sketch.
 Other physical header pins: not documented until exact board is verified.
==========================================================================================
```

## Connections
| Interface | S3 GPIO | Remote connection |
|---|---|---|
| UART1 RX | 16 | BU04 PA2 UART2 TX |
| UART1 TX | 17 | Optional BU04 RX |
| UART2 RX | 18 | Cart GPIO17 TX |
| UART2 TX | 21 | Cart GPIO16 RX |
| Front sonar TRIG / ECHO | 4 / 5 | Independent front sensor |
| Rear sonar TRIG / ECHO | 6 / 7 | Independent rear sensor |
| USB CDC | Native USB | Console |
Both UARTs 115200 8N1; common signal ground and compatible 3.3 V logic. Cart-link S3 pins are proposed, not hardware verified. Enable USB CDC on boot. Heading hardware and its pin assignments are not established.

## BU04 binary protocol
37 bytes: AA 25 01 header; offsets 3–34 eight unsigned little-endian 32-bit ranges in millimeters (IDs 0–7); byte 35 sum of bytes 0–34 modulo 256; byte 36 = 55 hex. Parser resynchronizes after invalid header/checksum and discards partial frames after a 100 ms interbyte gap. Accepts 100–200000 mm; invalid fields do not refresh stored timestamps.

## Positioning and calibration
Survey anchors in a consistent Cartesian coordinate system, meters, including elevation. Configure each anchor's bias and scale. Current tag height is hardcoded zero; actual height needs calibration. Only configured ranges aged at most 250 ms qualify. When more than four configured fresh bases exist, exclude ID 0 from positioning, not communications. Require a valid solution using at least four ranges. A new accepted range frame triggers solving; velocity is estimated from successive fixes. This is not independent wheel odometry. No persistence of survey or path settings.

## USB console interface
Newline-delimited commands, 115200:
| Command | Purpose |
|---|---|
| ANCHOR id x y z bias scale | Configure anchor 0–7 while disarmed; scale positive |
| SEG ax ay bx by speed | One line segment, speed positive and at most 0.5 |
| HEADING radians yawRadiansPerSecond | Temporary live heading adapter, CCW from +X |
| ARM | Request motion only with valid segment, fresh pose and heading, fresh AUTO cart status, both navigation sonars clear, cart sensors clear, no pending discovery or latch |
| STOP | Disarm and send neutral |
| CLEAR_DISCOVERY | While disarmed, clear pending discovery and invalidate segment; new segment required |
| ALL_STOP | Latch navigation stop and request cart disable |
No production heading driver or web API exists. Do not substitute fabricated heading for live sensor data.

## Tracking and safety
Control tick nominally 100 ms. Pose and heading freshness 250 ms; cart status freshness 300 ms. Lookahead 0.5 m, endpoint tolerance 0.10 m, slow above 0.15 m cross-track error, invalid above 0.40 m. Heading error above 0.5 rad commands zero throttle and steering correction. Safety supervisor checks feedback loss, invalid tracking, cart fault/latch, motion contradicting command and lack of progress. Obstacle hold commands neutral. Navigation sonar scales throttle and steering by clamp((distance - 0.40)/1.60, 0, 1); invalid, blocked or stale readings yield zero. Cart RANGE telemetry can further reduce the factor. A close/unknown reading or cart obstacle while armed sets discoveryPending and emits DISCOVERY_PENDING with pose, heading and original endpoint. Pending discovery holds neutral until explicitly cleared while disarmed. Automatic physical backoff/turn/probe is not implemented. Contradiction confirmation 250 ms; slip after 1 s without progress; recovery timeout 3 s without progress or 6 s total, nominal 2 s attempt intervals. Attempts are timing windows, not fully implemented distinct recovery maneuvers. ALL_STOP is volatile and has no exposed reset procedure. No automatic detour or perimeter enforcement. No validated stationary heading or stopped-motion verification.

## Cart protocol and diagnostics
See [cart manual](../../../mower-cart-controller/README.md). Transmits DRV with XOR checksum and receives STATUS and RANGE (front validity, meters, rear validity, meters). Cart range messages older than 300 ms are ignored for supplementary speed scaling. USB emits POSE,x,y,fresh,armed,state. State enum: 0 Inhibited, 1 Tracking, 2 ObstacleHold, 3 Slip, 4 AllStop. No web path sequence, skipped-pass recording or persistent mission state.

## Independent sonar and discovery
See [ultrasonic wiring and behavior](ultrasonic.md) and [discovery design](../../../docs/obstacle-discovery.md). USB NAV_SONAR reports side, valid, blocked and meters. The web simulator is offline and not connected to the firmware.

## Bench verification plan
With propulsion power disconnected: compile for actual S3 board; replay recorded BU04 frames including bad checksum and missing ranges; verify survey geometry and exclusion of Base 0; verify stale heading/range/status stops; verify cart mode change disarms; verify ALL_STOP in both modes and document reset limitations. Host test source is in tests/test_navigation.cpp; this does not validate Arduino integration or physical safety. Do not proceed to powered operation until independent cutoff, heading, boundary enforcement, reset and motion validation are complete.

## Revision history
- Discovery candidate: independent sonar inputs, warning speed scaling, pending discovery hold and cart RANGE feedback; no physical detour or SD persistence.
- Previous development scaffold: SPI placeholder, no active drive integration.
- 2026-11-29 candidate: UART ingestion, solver/tracking integration, serial cart feedback and provisional safety logic.
