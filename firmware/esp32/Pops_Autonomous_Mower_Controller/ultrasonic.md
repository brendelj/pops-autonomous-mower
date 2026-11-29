# Independent navigation ultrasonic inputs

| Sensor | TRIG | ECHO |
|---|---:|---:|
| Front | GPIO4 | GPIO5 |
| Rear | GPIO6 | GPIO7 |

Provisional ESP32-S3 assignments; confirm board headers. BU04 UART 16/17 and cart UART 18/21 unchanged. For 5 V JSN-SR04T ECHO use level conversion to 3.3 V and common ground.

Alternate sensors every 75 ms, maximum echo wait 30 ms. Block below 0.40 m, clear at 0.50 m or above. Unknown/no echo, stuck echo or stale sample (>500 ms) inhibits arming or yields zero speed factor. For valid clear samples the factor is clamp((meters - 0.40)/1.60, 0, 1). Forward/reverse selects the corresponding sensor; steering above 0.2 also considers rear range. Fresh cart range may further reduce speed. These are provisional thresholds, not validated stopping distances.

A close/unknown range or cart obstacle while armed sets discoveryPending, commands neutral and emits DISCOVERY_PENDING. The current implementation holds rather than automatically resuming; STOP then CLEAR_DISCOVERY invalidates the segment and requires a new segment and ARM. This is an interim limitation, not the intended final warning/probing behavior.

USB NAV_SONAR reports direction, validity, blocked and meters. Four sensors may interfere acoustically; synchronization and outdoor no-echo handling remain unvalidated. No lateral clearance measurement, geometric obstacle mapping or automatic physical bypass is implemented. No ESP32 compile or physical validation performed. Not approved for powered operation.
