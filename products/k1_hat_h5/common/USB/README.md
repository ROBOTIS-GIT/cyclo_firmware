# H5 USB source inventory

Both K1 HAT H5 PCB profiles use
[ST's STM32 USB Device Library v2.11.4](https://github.com/STMicroelectronics/stm32-mw-usb-device/tree/2a0a3521ac4d84e6e494d37bed615e2d36c373f5).
The [license file](LICENSE.stm32-mw-usb-device.md) matches that revision.

ST SLA0044 Rev 5 applies to this middleware, including its modifications.
Retain the source notices, conditions and disclaimers (section 1). Section 2
describes binary distribution and its exception for embedded ST devices
and their updates. Sections 4 and 5 restrict use to ST microcontrollers
or microprocessors and prohibit imposing open-source terms on this code.
The repository's Apache-2.0 license does not cover the ST middleware.

## Imported middleware

The import record identifies v2.11.4 for all eleven files. Seven still
match that release byte for byte. The other four have local changes.

| Location | Files | Changes from v2.11.4 |
| --- | --- | --- |
| Class/CDC | usbd_cdc.c, usbd_cdc.h | Per-class receive operations, optional notification endpoints and control request handling |
| Class/CompositeBuilder | usbd_composite_builder.c | Per-function and per-interface descriptor strings |
| Class/CompositeBuilder | usbd_composite_builder.h | Unchanged |
| Core | usbd_core.c | Allow the CDC class to complete a deferred control transfer and propagate errors |
| Core | usbd_core.h, usbd_ctlreq.c, usbd_ctlreq.h, usbd_def.h, usbd_ioreq.c, usbd_ioreq.h | Unchanged |

## Board integration

These six files retain ST's 2015 copyright and the original template names
in their headers. Each differs from its v2.11.4 reference. Keep the ST
copyright and SLA0044 notice with the template-derived portions.
The links identify comparison
sources, not the version of a code generator.

| Local files | Reference templates | Board-specific work |
| --- | --- | --- |
| [usbd_conf.c](Core/Src/usbd_conf.c), [header](Core/Inc/usbd_conf.h) | [C](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Core/Src/usbd_conf_template.c), [header](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Core/Inc/usbd_conf_template.h) | USB peripheral configuration and callbacks |
| [usbd_desc.c](Core/Src/usbd_desc.c), [header](Core/Inc/usbd_desc.h) | [C](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Core/Src/usbd_desc_template.c), [header](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Core/Inc/usbd_desc_template.h) | Device and string descriptors |
| [app usbd_cdc_if.c](../../app/Core/Src/usbd_cdc_if.c), [header](../../app/Core/Inc/usbd_cdc_if.h) | [C](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Class/CDC/Src/usbd_cdc_if_template.c), [header](https://github.com/STMicroelectronics/stm32-mw-usb-device/blob/2a0a3521ac4d84e6e494d37bed615e2d36c373f5/Class/CDC/Inc/usbd_cdc_if_template.h) | Application CDC functions and UART bridge |

The bootloader has a [separate CDC implementation](../../bootloader/App/bootloader/usbd_cdc_if.c).
The [peripheral initialization](../Core/Src/usb.c) is outside the middleware
import. See [STM32 generated code](../../../../THIRD_PARTY.md#stm32-generated-code)
for the scope of the package comparison.
