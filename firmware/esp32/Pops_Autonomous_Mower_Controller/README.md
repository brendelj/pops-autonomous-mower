# Autonomous drive and positioning controller v0.2

## Scope and status
The navigation ESP32 no longer processes RC pulses, selects RC/AUTO mode, drives PWM, enables motor drivers or mixes wheel outputs. Those responsibilities remain solely with the unchanged [motor controller](../../../mower-cart-controller/README.md). This revision is an integration scaffold, not operational autonomous mowing firmware. Source: [sketch](Pops_Autonomous_Mower_Controller.ino), commit 67482afbf1f0c9da8ebe65280d0a782c7266f3cf.

## Current processing architecture
```mermaid
flowchart TD
 USB[USB bench commands] --> REQ[Normalized command request]
 SPI[BU04 SPI initialization] --> RANGE[Range acquisition placeholder]
 RANGE --> INHIBIT[Motion inhibited]
 REQ --> TIME[500 ms request expiry]
 TIME --> INHIBIT
 INHIBIT --> UART[Neutral command every 100 ms if link enabled]
 UART --> CART[Motor controller]
 CART --> RX[Bounded serial feedback reader]
 RX --> LOG[USB diagnostic output]
 RC[RC receiver] --> CART
 SWITCH[Physical mode selector] --> CART
 CART --> MOTORS[Four wheel outputs]
```

## Startup and loop
setup initializes USB serial and the existing UWB SPI pins. The optional cart UART is disabled by default. Each loop calls updateUWBRanges, readCartFeedback, processSerialCommands and processAutonomousDrive, then delays 5 ms. The ranging hook always returns false. The command sender deliberately emits only neutral DRV,0,0 when the link is enabled; no bench request can authorize nonzero movement.

```mermaid
flowchart TD
 A[Startup] --> B[Initialize USB and UWB]
 B --> C[Poll ranging placeholder]
 C --> D[Read cart messages]
 D --> E[Read USB commands]
 E --> F[Expire old requests]
 F --> G{100 ms elapsed?}
 G -->|Yes and UART enabled| H[Send neutral]
 G -->|No| C
 H --> C
```

## Function reference
| Function | Responsibility |
|---|---|
| setupUWB | Configure existing SPI, reset, wake and IRQ pins |
| updateUWBRanges | Placeholder; returns false |
| setAutonomousDrive | Reject nonfinite inputs and clamp requested throttle/turn to -1..1 |
| clearAutonomousDrive | Invalidate request and clear values |
| processAutonomousDrive | Expire request after 500 ms; schedule neutral frame at 100 ms |
| readCartFeedback | Read up to 128 bytes per iteration, discard oversized lines, log complete messages |
| processSerialCommands | Read bounded USB lines; A records bench request, X clears request, C directs RC calibration to cart |
| setup / loop | Initialize and schedule the above components |

## Wiring and interface
UWB GPIO assignments unchanged: SCK 22, MOSI 21, MISO 34, CS 15, IRQ 35, reset 2, wake 0. Proposed navigation UART RX16/TX17 uses pins freed by legacy motor output removal. Confirm physical wiring before enabling CART_LINK_ENABLED. No motor controller wiring or mode selector changes. UART 115200 8N1; cross TX to RX with common ground and compatible logic levels. See [ESP32 UART reference](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/serial.html).

Existing cart protocol: DRV,throttle,steering with integer values -1000..1000; STOP requests neutral. Current navigation firmware only sends neutral or STOP, and logs cart OBS, CLEAR and SENSOR_FAULT lines without interpreting them. STOP on Rev 10 is not a latched emergency stop.

## Positioning
The existing [four-anchor numerical solver and calibration library](../PopsUwbPositioning.h) is unchanged and is not yet invoked by the sketch. It uses surveyed anchors and calibrated ranges to estimate horizontal position. Real BU04 acquisition, eight-base support and exclusion of Base 0 when more than four valid bases exist remain pending.

## Target closed loop (not implemented)
```mermaid
flowchart TD
 WEB[Web job inputs] --> PATH[Geometric cut path]
 PATH --> EXEC[Instruction executor]
 UWB[Fresh UWB position] --> CTRL[Steering and ground speed correction]
 HEAD[Heading measurements] --> CTRL
 EXEC --> CTRL
 CTRL --> SAFE[SLIP and RUNAWAY supervisor]
 SAFE --> DRV[RC-equivalent throttle and steering]
 DRV --> CART[Motor controller]
 CART --> MOVE[Physical mower motion]
 MOVE --> UWB
 CART --> OBS[Obstacle and status feedback]
 OBS --> SAFE
 OBS --> EXEC
```
Cut path instructions are analogous to CNC G-code: advance only after physical completion. Obstacle holds must be distinguished from slip. SLIP is insufficient but correctly directed response; bounded recovery is permitted. RUNAWAY is contradictory motion or failure to stop and requires immediate latched ALL STOP. Physical stop verification, independent power isolation and explicit reset remain requirements, not features of this revision.

## Validation
Static source review confirmed absence of legacy RC input and direct motor output identifiers and preservation of UWB initialization. No ESP32 compilation or hardware testing has been performed. Validate board pin mapping, UART communication, ranging, heading, obstacle feedback, position freshness, path execution and independent shutdown before enabling autonomous motion. Do not deploy this integration scaffold as functioning autonomous mower firmware.
