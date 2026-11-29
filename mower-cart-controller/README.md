# ESP32 four-wheel cart motor controller — Revision 13 candidate
**Unvalidated development firmware. Do not use for powered operation.** The original Rev10 mixer and RC wiring are retained; the startup banner identifies Revision 13, while the historical source header still describes Rev10.

## Responsibility
The cart selects RC or autonomous commands using its physical mode switch, applies the four-wheel mixer, compensation, ramping and sonar interlocks, and reports status. Position calculation and path tracking belong to the S3 navigation controller.

```mermaid
flowchart TD
 R[RC receiver] --> M[Physical RC/AUTO mode selection]
 A[S3 serial commands] --> M
 M --> N[Arming and timeouts]
 N --> P[Ramp and obstacle interlock]
 P --> W[Four-wheel mixer and PWM]
 U[Front and rear sonar] --> P
 B[Front/rear bumpers] --> E
 E[ALL_STOP latch] --> D[Motor enable LOW]
 P --> S[STATUS and RANGE to S3]
```

## Physical header pinout

```text
 Viewed from ABOVE, component side up, Type-C connector at the BOTTOM.
 EVERY physical header pin is shown.

                                  ANTENNA
                            .-----------------.
                            |   ESP-WROOM-32  |
                            |                 |
 UNUSED                EN  | o             o | D23 / GPIO23  <--- RC/AUTO SWITCH
 FRONT BUMPER  VP / GPIO36 | o             o | D22 / GPIO22  <--- FRONT JSN ECHO *
 REAR BUMPER   VN / GPIO39 | o             o | TX0 / GPIO1        USB SERIAL TX
 FlySky CH1 STEERING --->34| o             o | RX0 / GPIO3        USB SERIAL RX
 FlySky CH2 THROTTLE --->35| o             o | D21 / GPIO21  ---> FRONT JSN TRIG
 REAR LEFT RPWM       <---32| o             o | D19 / GPIO19  ---> REAR RIGHT LPWM
 REAR LEFT LPWM       <---33| o             o | D18 / GPIO18  ---> REAR RIGHT RPWM
 FRONT LEFT RPWM      <---25| o             o | D5  / GPIO5   <--- REAR JSN ECHO *
 FRONT LEFT LPWM      <---26| o             o | D17 / GPIO17  ---> AUTO ESP32 RX (TX2)
 FRONT RIGHT RPWM     <---27| o             o | D16 / GPIO16  <--- AUTO ESP32 TX (RX2)
 FRONT RIGHT LPWM     <---14| o             o | D4  / GPIO4   ---> REAR JSN TRIG
 UNUSED / STRAP          12| o             o | D2  / GPIO2        UNUSED / STRAP
 BTS7960 ENABLE       <---13| o             o | D15 / GPIO15       UNUSED / STRAP
 COMMON GROUND          GND| o             o | GND                COMMON GROUND
 +5V BUCK ------------> VIN| o             o | 3V3                UNUSED
                            |                 |
                            |     TYPE-C      |
                            '-------| |-------'

 * JSN-SR04T ECHO is 5V. DO NOT connect ECHO directly to ESP32.
   Use a 5V -> 3.3V divider/level shifter on GPIO22 and GPIO5.

 PHYSICAL HEADER ORDER (TOP -> BOTTOM)
 -----------------------------------------------------------------------------------------
 LEFT SIDE                               RIGHT SIDE
 EN        UNUSED                        GPIO23   RC/AUTO SWITCH
 GPIO36    FRONT BUMPER NO                GPIO22   FRONT JSN-SR04T ECHO *
 GPIO39    REAR BUMPER NO                 GPIO1    USB SERIAL TX
 GPIO34    FLYSKY CH1 STEERING           GPIO3    USB SERIAL RX
 GPIO35    FLYSKY CH2 THROTTLE           GPIO21   FRONT JSN-SR04T TRIG
 GPIO32    REAR LEFT RPWM                GPIO19   REAR RIGHT LPWM
 GPIO33    REAR LEFT LPWM                GPIO18   REAR RIGHT RPWM
 GPIO25    FRONT LEFT RPWM               GPIO5    REAR JSN-SR04T ECHO *
 GPIO26    FRONT LEFT LPWM               GPIO17   AUTO ESP32 RX
 GPIO27    FRONT RIGHT RPWM              GPIO16   AUTO ESP32 TX
 GPIO14    FRONT RIGHT LPWM              GPIO4    REAR JSN-SR04T TRIG
 GPIO12    UNUSED / STRAP                GPIO2    UNUSED / STRAP
 GPIO13    ALL BTS7960 ENABLES           GPIO15   UNUSED / STRAP
 GND       COMMON GROUND                 GND      COMMON GROUND
 VIN       +5V FROM BUCK                 3V3      UNUSED
```

## GPIO wiring
| Function | GPIO |
|---|---|
| RC steering / throttle | 34 / 35 |
| RC/AUTO switch (LOW=AUTO) | 23 |
| Serial2 RX / TX | 16 / 17 |
| Front-left RPWM / LPWM | 25 / 26 |
| Front-right RPWM / LPWM | 27 / 14 |
| Rear-left RPWM / LPWM | 32 / 33 |
| Rear-right RPWM / LPWM | 18 / 19 |
| Motor enable | 13 |
| Front bumper (active LOW) | 36 |
| Rear bumper (active LOW) | 39 |
| Front sonar trigger / echo | 21 / 22 |
| Rear sonar trigger / echo | 4 / 5 |
Use compatible 3.3 V logic and shared signal ground. Verify sonar echo level shifting. GPIO22 LOW at boot selects legacy bench mode; it bypasses sonar protection, so motor power must be disconnected. GPIO23 is an input, not a physical RC signal router.

Normally open bumper switches connect GPIO36/39 to ground when pressed, each with an external 10 kΩ pull-up to 3.3 V. See [bumper wiring](bumper-switches.md). Both RC and AUTO latch ALL_STOP on contact, disable GPIO13 and report BUMPER,FRONT or BUMPER,REAR. Release does not clear the latch.

## Motor control and calibration
PWM 16 kHz, 10 bits. Front wheel diameter 11.50, rear 12.25 (ratio 1.0652). Existing per-wheel direction and calibration constants remain in source. Throttle/steering normalized -1 to +1. Ramp acceleration 2 units/s, deceleration 6 units/s. Pivot power limit 0.65; pivot transition begins at absolute throttle 0.06 and ends at 0.22. Steering reduction blends with speed. RC deadbands 20 us steering and 10 us throttle. Preserve calibrated endpoints and verify each wheel direction with propulsion disconnected.

## Mode selection and timing
Switch debounce 50 ms; mode transition neutral hold 300 ms. RC requires fresh pulses (150 ms timeout) and neutral arming for 300 ms. AUTO requires fresh commands within 300 ms. Task watchdog 1 s. Normal neutral command in AUTO halts rather than ramping. The watchdog and software stop are not independent hardware safety systems.

## Serial2 interface
115200 8N1, newline-delimited.
| Input | Meaning |
|---|---|
| DRV,t,s | Signed integer throttle and steering, each -1000 to 1000 |
| DRV,t,s*HH | Optional two-digit hexadecimal XOR of characters before asterisk; S3 sends this form |
| STOP | Neutral autonomous command, not global emergency stop |
| ALL_STOP | Latch stop and drive motor enable LOW regardless of mode |
Checksum requirement is currently false for legacy compatibility. No remote reset command is implemented.

Cart output nominally every 100 ms: STATUS,autoMode,frontBlocked,rearBlocked,fault,latched,rampThrottle,rampSteering. Boolean fields 0/1. Unarmed sonar contributes to blocked status; fault includes bench mode. Ramp values are internal command values, not measured wheel velocity; status is emitted before the current loop's drive update. Additional RANGE,frontValid,frontMeters,rearValid,rearMeters is sent on the same nominal 100 ms schedule. Valid flags mean armed and not faulted; negative distance denotes unavailable measurement and is ignored by navigation. Bumper state contributes to STATUS blocked fields. Serial receive is bounded to 256 bytes per loop with bumper checks between bytes. USB diagnostic output nominally once per second. Sonar events: OBS,FRONT/REAR,millimeters; CLEAR,FRONT/REAR,millimeters; SENSOR_FAULT,FRONT/REAR.

## Sonar and obstacle behavior
Stop threshold 30.48 cm, clear threshold 38.10 cm. Valid measurement interval 20–600 cm; nominal sampling interval 70 ms; echo timeout 30 ms; fault limit 3. Legacy no-echo-is-clear policy remains enabled. Outside bench mode, forward motion into blocked/faulted/unarmed front sonar or reverse into rear sonar sets throttle and steering to zero. If either end is blocked, steering is suppressed; straight movement away is allowed only if that direction is clear. Sonars do not provide full side coverage.

## ALL STOP limitations
Bumper interrupt records contact; motor disable occurs in foreground checks, not directly in the ISR. Sonar pulse wait and scheduling can delay cutoff. Normally open switches cannot detect broken wires. Independent hardware cutoff is still required.

Software latch survives mode changes but not power cycle. Startup enables the motor driver after 500 ms; independent hardware cutoff and persistent/manual reset have not been implemented. Do not interpret reboot as an approved reset. The navigation controller's physical-stop verification is not complete.

## Bench validation plan
Disconnect propulsion power. Compile for actual ESP32 core version (source has core v2/v3 branches). Verify RC pulse capture, neutral arming, mode switching, command timeout, checksum rejection, status format, sonar fault and blocked-direction behavior, pivot suppression, ALL_STOP in both modes and no unintended output after mode change. Verify PWM and enable signals using instrumentation. Do not proceed to powered testing until safety deficiencies are resolved.

## Revision history
- Rev13: range telemetry and bounded serial receive with bumper checks.
- Rev12: independent front/rear bumper latch in RC and AUTO.
- Rev10: smooth pivot transition and responsive moving steering.
- Rev11 candidate (2026-11-29): cart status feedback, conservative obstacle steering interlock, immediate AUTO neutral, volatile ALL_STOP latch.
