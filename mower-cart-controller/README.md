# Motor controller — Revision 10

## Purpose
This ESP32 is the physical propulsion interface. It accepts independent RC pulse inputs, a physical mode-selection input and autonomous serial commands. It selects the active source in software; signals do not pass through the switch.

Reviewed source: [pops_esp32_4wd_mower_drive_controller.ino](pops_esp32_4wd_mower_drive_controller.ino), blob 11c7b6a9ab7f88343b9ca677279b606e6193fe8a.

```mermaid
flowchart TD
 RC[RC receiver] --> SEL[Software input selection]
 SW[GPIO23 mode selector] --> SEL
 UART[Serial2 autonomous commands] --> SEL
 SEL --> R[Ramp and obstacle interlock]
 SON[Front and rear sonar] --> R
 R --> MIX[Rev 10 drive mixer]
 MIX --> COMP[Wheel compensation and normalization]
 COMP --> PWM[Four motor PWM outputs]
 SON --> FB[Serial obstacle events]
```

## Wiring defined by source
| Signal | GPIO |
|---|---|
| RC steering / throttle | 34 / 35 |
| AUTO selector, active low | 23 |
| Serial2 RX / TX | 16 / 17 |
| Front left RPWM / LPWM | 25 / 26 |
| Front right RPWM / LPWM | 27 / 14 |
| Rear left RPWM / LPWM | 32 / 33 |
| Rear right RPWM / LPWM | 18 / 19 |
| Motor enable | 13 |
| Front sonar trigger / echo | 21 / 22 |
| Rear sonar trigger / echo | 4 / 5 |

GPIO22 also selects bench mode at startup. Follow existing wiring documentation: disconnect front echo and divider before grounding it. Bench mode disables sonar and AUTO.

## Execution flow
setup configures PWM, RC interrupts, sonar, serial and watchdog. loop reads serial and sonar, debounces the selector, applies a 300 ms neutral transition and chooses RC or AUTO. RC requires fresh pulses and 300 ms neutral arming. AUTO requires fresh commands. Both sources use driveWithRamp and the same mixer.

```mermaid
flowchart TD
 A[Read inputs] --> B{Mode changed?}
 B -->|Yes| C[Halt and invalidate old command]
 B -->|No| D{Selected mode}
 C --> D
 D -->|RC| E{Fresh pulses and neutral armed?}
 D -->|AUTO| F{Sonar enabled and fresh DRV?}
 E -->|Yes| G[Shared drive ramp]
 F -->|Yes| G
 E -->|No| H[Halt]
 F -->|No| H
 G --> I[Obstacle interlock]
 I --> J[Drive mixer and PWM]
```

## Drive processing
RC interrupt handlers capture pulses between 800 and 2200 microseconds. convertCenteredRc maps calibrated pulse widths to -1 through +1 with deadbands. calculateDriveCommands uses differential steering, stationary pivot below 0.06 throttle, and blends to moving steering by 0.22 throttle. Pivot power is limited to 0.65. Steering reduction varies from 1.10 at low speed to 0.65 at high speed. driveMower scales front wheels by 12.25/11.50 (approximately 1.0652), applies individual trims and normalizes all outputs together. Right motors are reversed in software. PWM is 16 kHz, 10-bit; ESP32 Arduino core 2 and 3 APIs are supported. Ramping uses 2 normalized units/s acceleration and 6 units/s deceleration for same-direction slowing.

## Serial protocol
115200 baud, newline-delimited. DRV,500,250 means normalized throttle 0.5 and steering 0.25. Values must be integers from -1000 to 1000. Optional *HH XOR checksum; not mandatory in current configuration. STOP sets neutral targets, not a latched emergency stop. Serial2 sends OBS,<sensor>,<distance-mm>, CLEAR,<sensor>, SENSOR_FAULT,<sensor>. Status diagnostics are printed to USB Serial, not periodic Serial2 status frames. No position message is implemented.

## Obstacle protection
Front/rear sonar samples alternate at a nominal 70 ms interval. Stop threshold 30.48 cm, clear threshold 38.10 cm. Three invalid observations mark a fault; no echo after arming is treated as clear. A 32-entry ring stores obstacle observations. applyObstacleInterlock suppresses throttle toward a blocked sensor for both RC and AUTO.

```mermaid
flowchart LR
 S[Sonar sample] --> V{Valid or armed no echo?}
 V -->|Yes| H[Threshold and hysteresis]
 V -->|No| F[Count invalid samples]
 F --> B[Fault after three]
 H --> O[Blocked or clear]
 B --> O
 O --> I[Directional throttle interlock]
 O --> E[Serial event feedback]
```

Important defect: steering remains active after throttle is suppressed, so a pivot can still occur. Sonar coverage is not sufficient to guarantee swept-body clearance. Existing STOP uses ramping and watchdog halt does not independently verify physical stopping.

## Safety and limitations
RC timeout 150 ms; AUTO timeout 300 ms; switch debounce 50 ms; task watchdog 1 second. haltAll clears PWM and ramp state. There is no latched ALL STOP, no physical stop verification, no position freshness gate and no independent power cutoff implemented by this sketch. PWM is a command, not measured wheel speed. Do not treat this source review as safety certification.

## Proposed additive Revision 11
Preserve pin assignments, mode selection, mixer, wheel trims, bench mode and RC behavior. Add periodic status and obstacle state feedback, fresh position reception, latched ALL STOP with explicit rearming, and safe directional/pivot interlocks. Position is calculated only by the autonomous controller. No direct wheel commands from that controller.

## Validation checklist (not executed)
Compile for installed ESP32 Arduino core; test RC neutral and mode transitions; verify mixer and wheel trims against Rev 10; test front/rear/both blocked including pivot; test serial timeout and malformed commands; verify shutdown and stopping distance with cutting assembly absent. Hardware power isolation and independent emergency stop require separate verification.
