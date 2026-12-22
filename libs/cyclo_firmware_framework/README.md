# Cyclo firmware framework

The framework connects the [DYNAMIXEL slave](../dxl_slave/README.md) to
each [board](../../docs/architecture.md). Boards supply the transport,
control table, buffers and callbacks. The framework uses static storage.

## Request handling

1. [Runtime](include/cyclo_runtime.h) schedules packet processing and sensor
   work. The [timing profile](include/cyclo_dxl_timing_profile.h) sets the
   receive budget and dispatch order.
2. [Device](include/cyclo_dxl_device.h) binds the parser to the control
   table and tracks ID, [baud rate](include/cyclo_dxl_baud.h), return delay
   and status return level.
3. For reads, [snapshots](include/cyclo_ct_snapshot.h) keep published data
   stable during capture. Release the read view once after capture. Use
   separate scratch buffers for foreground reads and background capture.
4. For writes, [deferred notifications](include/cyclo_deferred_notify.h)
   coalesce changed ranges. The foreground loop handles slow work such as
   [persistence](include/cyclo_persist_runtime.h) outside the response path.
   [Boot policy](include/cyclo_boot_policy.h) guards reset and loader entry.

## Board integration

| Task | Headers |
| --- | --- |
| Read control-table data | [Memory views](include/cyclo_ct_memory.h), [dynamic ranges](include/cyclo_dynamic_ct.h), [indirect windows](include/cyclo_dxl_indirect.h) |
| Track incoming data | [DMA ring](include/cyclo_dma_ring.h), [interrupt events](include/cyclo_service_event.h) |
| Inspect runtime state | [UART diagnostics](include/cyclo_diag.h), [profiling ring](include/cyclo_profile_ring.h), [status LED](include/cyclo_status_led.h) |
| Identify a build | [Project descriptor](include/cyclo_project.h), [image identity](include/cyclo_image_identity.h) |

Run the host tests from the repository root with
`make -C libs/cyclo_firmware_framework test`.
