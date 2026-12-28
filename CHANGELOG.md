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
