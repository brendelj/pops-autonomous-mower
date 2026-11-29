# Pops autonomous mower — UART integration development candidate

**Not approved for powered operation.** This branch is a development candidate; original main remains unchanged.

## Firmware manuals
- [ESP32-S3 autonomous navigation](firmware/esp32/Pops_Autonomous_Mower_Controller/README.md)
- [ESP32 four-wheel cart controller Rev13](mower-cart-controller/README.md)
- [Integration review and limitations](docs/uart-integration-review.md)

- [Web bench simulator and route export](SD_CARD/README.md)
- [Independent navigation sonar](firmware/esp32/Pops_Autonomous_Mower_Controller/ultrasonic.md)
- [Obstacle discovery design and status](docs/obstacle-discovery.md)
- [Cart bumper wiring](mower-cart-controller/bumper-switches.md)

## Existing reference material
[Hardware](docs/hardware.md) · [Wiring](docs/wiring.md) · [Calibration](docs/calibration.md) · [UWB positioning](docs/uwb-positioning.md) · [UWB calibration procedure](docs/uwb-calibration-procedure.md). These legacy references may describe earlier revisions; the firmware-specific manuals describe this candidate.

The manuals distinguish implemented behavior from pending heading hardware, web mission integration, perimeter enforcement, detours and emergency-stop reset. No Arduino build or physical test has been established for this candidate.
