# Changelog

The release tag identifies a distribution. FW numbers are the values
reported by the individual products at control-table address 6.

## v1.0.1

### General

- List only new or updated products in the changelog. Use `General` for
  release-wide changes, including releases with no product FW changes.
- Keep every supported board in the download table and release manifest.
- Check product FW versions against the latest published release in CI
  and report which apps and bootloaders use changed shared libraries.
- Use the firmware version embedded in the application image when calling
  `BootloaderClient.flash()` without an explicit version.

### K1 HAT C5 (FW2)

- On REV05 and REV07, the chest LEDs alternate between bright and dim at
  2 Hz for E-stop (red), C5 DYNAMIXEL communication faults (purple),
  battery faults (yellow) and loss of the Remote 1 signal (magenta).
- The LEDs blink on and off at 0.5 Hz for BMS communication loss (yellow)
  and while waiting for the first Remote 1 signal (magenta).
- A white sweep indicates that the controller is disconnected or has yet
  to connect. A blue pulse indicates maintenance mode.

## v1.0.0

### K1 HAT H5 (FW1)

- Bridge Ethernet and USB traffic to six UART channels.
- Support application updates over USB and Ethernet.

### K1 HAT C5 (FW1)

- Manage actuator power, battery status and remote inputs.
- Support application updates through the HAT H5.

### CYCLO IMU H5 (FW1)

- Publish orientation, angular velocity and acceleration at 1 kHz.
- Retain sensor calibration and mounting alignment during application updates.
