# Third-party components

[Apache-2.0](LICENSE) covers Cyclo's own code unless indicated otherwise.
Keep each component's license, copyright and distribution notices, and
modification records with the source.

The K1 HAT H5 uses the **ST USB Device Library under
[SLA0044](products/k1_hat_h5/common/USB/LICENSE.stm32-mw-usb-device.md)**.
Sections 4 and 5 restrict use to ST microcontrollers or microprocessors
and prohibit applying open-source license terms to this middleware.
Keep its license separate when redistributing the firmware.
The [USB inventory](products/k1_hat_h5/common/USB/README.md) distinguishes
the v2.11.4 import from the template-based board files.

## STM32 dependencies

The table identifies the upstream revisions used to compare the bundled
subsets. The differences are listed below.

| Local selection | Upstream reference | Local terms |
| --- | --- | --- |
| C5 CMSIS Core | [cmsis-core](https://github.com/STMicroelectronics/cmsis-core/tree/2327f7224ff212b2436e5a4cadda3288143fd041) | [Apache-2.0](third_party/stm32c5/arch/cmsis/LICENSE.md) |
| C5 device files | [stm32c5xx-dfp](https://github.com/STMicroelectronics/stm32c5xx-dfp/tree/6d0940882511d9430f83af9bd3da6bcb77f79239) | [BSD-3-Clause](third_party/stm32c5/stm32c5xx_dfp/LICENSE.md) |
| C5 drivers | [stm32c5xx-drivers](https://github.com/STMicroelectronics/stm32c5xx-drivers/tree/79b901285a7efeaf87c4c25db81d24cb5d8c9465) | [BSD-3-Clause](third_party/stm32c5/stm32c5xx_drivers/LICENSE.md) |
| H5 CMSIS Core | [STM32CubeH5 v1.5.0](https://github.com/STMicroelectronics/STM32CubeH5/tree/047a3e84bc870a5609d2f9f38c74caf20d033403/Drivers/CMSIS) | [Apache-2.0](third_party/stm32h5/CMSIS/LICENSE.txt) |
| H5 device files and [startup](platform/stm32h5/Core/) | [cmsis-device-h5 v1.4.0](https://github.com/STMicroelectronics/cmsis-device-h5/tree/5273b8f134ba65f5b8174c4141b711b5c0d295b2) | [Apache-2.0](third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/LICENSE.md) · [package note](third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/LICENSE.txt) |
| H5 HAL and LL | [stm32h5xx-hal-driver v1.5.0](https://github.com/STMicroelectronics/stm32h5xx-hal-driver/tree/8c41bbe0b445f5036163d2ac637b50962d8b2f21) | [BSD-3-Clause](third_party/stm32h5/STM32H5xx_HAL_Driver/LICENSE.md) · [package note](third_party/stm32h5/STM32H5xx_HAL_Driver/LICENSE.txt) · [IMU files and hashes](products/cyclo_imu_h5/platform/vendor/README.md) |

- The C5 references come from [STM32CubeC5 2.0.0](https://github.com/STMicroelectronics/STM32CubeC5/tree/bfb39f1c987ed1c6e49de19655d2c299a4aee462).
  The CMSIS license differs in formatting.
- The H5 [device selector](third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/Include/stm32h5xx.h)
  has additional H5F5, H5F4, H5E5 and H5E4 branches.
  [System initialization](platform/stm32h5/Core/Src/system_stm32h5xx.c)
  makes the vector table offset configurable. The renamed
  [startup file](platform/stm32h5/Core/Startup/startup_stm32h562agix.s)
  matches ST's GCC template for STM32H562xx.

## STM32 generated code

The C5 peripheral and GPIO files refer to
`mx_stm32c5xx_hal_drivers_license.md` in their own directory. The
[ST generated HAL notice](https://github.com/STMicroelectronics/STM32CubeC5/blob/bfb39f1c987ed1c6e49de19655d2c299a4aee462/examples/hal/gpio/exti/NUCLEO-C542RC/generated/hal/mx_stm32c5xx_hal_drivers_license.md)
is included with the [peripherals](products/k1_hat_c5/app/generated/hal/mx_stm32c5xx_hal_drivers_license.md),
[REV05 GPIO](products/k1_hat_c5/boards/rev05/mx_stm32c5xx_hal_drivers_license.md)
and [REV07 GPIO](products/k1_hat_c5/boards/rev07/mx_stm32c5xx_hal_drivers_license.md).

ST headers also appear in the H5 products' startup, peripheral, linker
and system support files. Retain these headers. The
[STM32CubeH5 package table](https://github.com/STMicroelectronics/STM32CubeH5/blob/047a3e84bc870a5609d2f9f38c74caf20d033403/LICENSE.md)
lists different terms for different components. This tree does not record
the exact CubeMX generator and package combination for each board file.
Verify those terms when redistributing generated sources.

## Ethernet, sensor fusion and host tools

- The K1 HAT H5 [Ethernet directory](products/k1_hat_h5/app/Ethernet/)
  includes WIZnet ioLibrary code. The
  [upstream MIT notice](products/k1_hat_h5/app/Ethernet/LICENSE.ioLibrary_Driver.txt)
  accompanies the file-specific redistribution conditions in
  [W5300](products/k1_hat_h5/app/Ethernet/W5300/w5300.c) (2015),
  [socket](products/k1_hat_h5/app/Ethernet/socket.c),
  [wizchip_conf](products/k1_hat_h5/app/Ethernet/wizchip_conf.c) and
  [DHCP](products/k1_hat_h5/app/Ethernet/Internet/DHCP/dhcp.c) (2013),
  including the matching headers. Keep both sets of notices.
  Compared with [ioLibrary at 75cfd8a](https://github.com/Wiznet/ioLibrary_Driver/tree/75cfd8ac4c0c3dfa01f878d1594da64f9a3227dd),
  the port adapts W5300 access, socket handling and chip configuration.
  The original import commit is unconfirmed.
- The IMU uses a six-axis C adaptation of VQF v2.1.2. See the
  [MIT license](libs/imu_vqf/LICENSE) and [modifications](libs/imu_vqf/NOTICE.md).
- The optional Node SDK installs its [locked dependencies](tools/sdk/package-lock.json)
  separately. They run on the host and are outside the firmware images.

## Optional external modules

The Git submodules in `external/` are separate repositories with their own
licenses. The HAT and IMU firmware images do not contain them.
[Source pins](docs/radio-sources.md#source-pins) lists the exact commits.

| Module | License |
| --- | --- |
| [edgetx-k1-custom](https://github.com/ROBOTIS-GIT/edgetx) | GPL-2.0-only |
| [radiomaster_sdcard](https://github.com/ROBOTIS-GIT/radiomaster_sdcard) | Apache-2.0. The firmware image in `sdcard/FIRMWARE` is GPL-2.0-only. |
| [ExpressLRS](https://github.com/ROBOTIS-GIT/ExpressLRS) | GPL-3.0 |
| [Targets](https://github.com/ROBOTIS-GIT/Targets) | GPL-3.0 |

If you distribute a transmitter firmware from
[build_radiomaster.sh](scripts/robots/k1/build_radiomaster.sh), follow
GPL-2.0 and provide the source code of that exact build. Keep the notices in
the `NOTICE.md` of EdgeTX with it.

## Firmware distribution

Run `python3 tools/collect_notices.py` with the build's Arm GNU Toolchain
on `PATH`. Review `out/THIRD_PARTY_NOTICES.txt` and ship it with the images.
The file covers the full board matrix, including the source-level WIZnet
notices and the toolchain's license file for runtime libraries such as
Newlib. Some entries apply only to particular products or build tools.
Check the link maps and any additional dependencies for custom builds.
