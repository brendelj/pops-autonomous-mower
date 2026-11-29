# Autonomous drive and direction controller — current source review

Reviewed source: [Pops_Autonomous_Mower_Controller.ino](Pops_Autonomous_Mower_Controller.ino), blob 663fe4bf41d9f98cefc803b525f83f276e233611. Related [PopsUwbPositioning.h](../PopsUwbPositioning.h), blob a8e25bd061af6081f4fcb9eadb9bb62b6c53ba26.

## Current implementation versus intended role
The current sketch is an older combined RC and motor-driving controller. It is not yet the dedicated navigation controller. It initializes a BU04 SPI interface, but updateUWBRanges returns false and no live ranging or closed-loop path execution is connected. The separate positioning header is not evidence of a working navigation loop.

```mermaid
flowchart TD
 RC[RC pulse inputs] --> MODE[Local mode selection]
 USB[USB A or X bench commands] --> CMD[Timed auto command]
 CMD --> MODE
 MODE --> MIX[Local drive mixer]
 MIX --> PWM[Direct motor outputs]
 SPI[BU04 SPI initialization] --> TODO[Ranging placeholder]
 TODO -. missing integration .-> POS[Position solver]
```

## Current GPIO assignments
These are legacy sketch definitions, not a proposed wiring change.
| Signal | GPIO |
|---|---|
| RC throttle / steering / mode | 32 / 33 / 25 |
| Front left RPWM / LPWM / enable | 13 / 14 / 27 |
| Front right RPWM / LPWM / enable | 26 / 12 / 4 |
| Rear left RPWM / LPWM / enable | 18 / 19 / 23 |
| Rear right RPWM / LPWM / enable | 5 / 17 / 16 |
| BU04 SCK / MOSI / MISO | 22 / 21 / 34 |
| BU04 CS / IRQ / reset / wake | 15 / 35 / 2 / 0 |

GPIO16 and 17 are occupied by legacy motor outputs; do not assume the cart UART pin assignments can be copied to this board without resolving conflicts.

## Function groups
- readRC, processRCDrive: acquire and map RC controls; RC timeout 300 ms.
- driveMotor, driveMixer, enableAllMotors, disableAllMotors: legacy direct motor control; front scale 1.08, rear scale 1.00.
- setAutonomousDrive, clearAutonomousDrive, processAutonomousDrive: store normalized throttle/turn and expire commands after 500 ms; currently drive local mixer rather than cart serial.
- setupUWB: initialize SPI, reset and wake pins.
- updateUWBRanges: placeholder, returns false.
- changeMode: disables motors and waits 100 ms before changing mode.
- processSerialCommands: USB bench input A <forward> <turn>, X stop.
- calibrationOutput: USB RC pulse diagnostics toggled with C.
- setup and loop: initialize hardware, gather inputs, select mode, execute one source.

## Positioning library
PopsUwbPositioning.h defines four anchors, timestamped ranges, a calibration model and a position fix with x/y, RMS residual, used count and validity. calibrate estimates scale and offset from reference measurements; solve estimates horizontal position from ranges and known anchor coordinates and tag height. It is a separate numerical component, not a complete BU04 driver. Eight-base support and conditional exclusion of base 0 are not implemented in the reviewed header.

## Target architecture (planned, not implemented)
The web app supplies mowing job inputs. The autonomous controller generates and executes geometric cut-path instructions, calculates actual position, and issues only RC-equivalent throttle and steering to the motor controller. The physical mode switch remains a separate motor-controller input.

```mermaid
flowchart TD
 WEB[Web app job inputs] --> PATH[Cut path generator]
 PATH --> EXEC[Geometric instruction executor]
 UWB[BU04 ranges] --> FIX[Position and quality]
 FIX --> EXEC
 HEAD[Heading feedback] --> EXEC
 EXEC --> CTRL[Closed-loop steering and speed]
 CTRL --> SAFE[Safety supervisor]
 SAFE --> DRV[Serial DRV throttle and steering]
 DRV --> CART[Motor controller]
 CART --> MOVE[Physical mower motion]
 MOVE --> UWB
 CART --> FB[Obstacle and drive status]
 FB --> SAFE
 FB --> EXEC
 FIX --> SAFE
```

## Cut path execution
Treat the mowing path like a CNC program: ordered geometric instructions, target positions and feed rates, not timed motor outputs. Confirm physical completion within tolerance before advancing. Retain current instruction during obstruction holds; plan a safe detour, return to the path and record skipped areas. No such executor is present in current source.

## Feedback and safety requirements
Use fresh position, reliable heading and estimated ground velocity to compare actual movement with commanded movement. Preserve Base 0 communication while excluding its ranges when more than four valid bases are detected (up to eight total). Obstacle feedback from the cart must distinguish intentional interlock stops from SLIP.

```mermaid
stateDiagram-v2
 [*] --> Inhibited
 Inhibited --> Tracking: Valid feedback and explicit arm
 Tracking --> ObstacleHold: Obstacle
 ObstacleHold --> Tracking: Safe resume
 Tracking --> Slip: Correct response too slow
 Slip --> Tracking: Recovery
 Slip --> AllStop: Recovery limit
 Tracking --> AllStop: Runaway or invalid feedback
 ObstacleHold --> AllStop: Critical fault
 AllStop --> Inhibited: Explicit reset
```

SLIP means response is in the expected direction but insufficient; RUNAWAY means motion contradicts the command or fails to stop. Provisional recovery targets: 1 second to show progress, 2 seconds per attempt, at most 3 attempts and 6 seconds total, with earlier stop for no progress or unsafe deviation. These are unvalidated targets, not operational safety limits. ALL STOP must override commands, be latched, and require physical stop verification and explicit reset. Independent propulsion power isolation is required for motor-controller failure.

## Integration gaps
No live BU04 ranging, heading source, web job interface, cut-path executor, serial cart command sender, obstacle feedback consumer, eight-base solver or SLIP/RUNAWAY state machine is implemented in the reviewed sketch. Preserve legacy functionality as reference; direct motor output must not be active in the deployed navigation role. Resolve UART wiring and actual BU04 protocol before enabling motion.

## Validation checklist (not executed)
Compile for target board; validate surveyed anchor geometry and range calibration; test four through eight bases and Base 0 exclusion; test stale/invalid fixes, heading and speed estimation; verify serial compatibility and obstacle holds; simulate path following, slip, runaway and communications loss; verify independent stop and manual reset on a blade-free cart. Do not deploy autonomous motion based solely on this documentation.
