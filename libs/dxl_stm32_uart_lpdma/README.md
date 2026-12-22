# STM32 UART LPDMA DXL Transport

The HAT C5 uses a full-duplex UART. The IMU H5 uses half-duplex RS-485.
Both use the same DMA transport.

- circular RX DMA ring with USART IDLE/error top-half handling
- DMA TX start/complete handling for half-duplex status packets
- RX mute/unmute policy around TX
- staged TX buffer support for copied, view-backed, and streaming status paths
- DWT-cycle diagnostics/profile hooks when enabled
- recovery for stalled TX and muted RX state

Keep pending bytes intact in `rx_pending()` and `begin_process_budget()`.
If an overload requires discarding a receive window, reset the board parser
at the same time.

Board projects own the hardware binding through
`dxl_stm32_uart_lpdma_config_t`:

- USART instance, TX/RX LPDMA channels, request IDs, IRQ numbers
- optional RX linked-list register storage
- static RX/TX packet buffers
- USART clock and oversampling used for baudrate programming
- small transport policy knobs such as RX mute and TX stall timeout

Pass the board configuration to `dxl_stm32_uart_lpdma_setup_with_config()`.

## Full-duplex block tracking

K1 HAT C5 builds with `DXL_STM32_UART_LPDMA_RX_WRAP_IRQ=1`. This path needs
a self-linked RX block, a continuously enabled receiver, the common
[DMA observer](../cyclo_firmware_framework/include/cyclo_dma_ring.h) and
an RX-channel vector wired to `dxl_stm32_uart_lpdma_rx_dma_irq_handler`.
Set its NVIC priority before setup. The default half-duplex binding keeps
its existing DMA interrupt policy.

The first block and each following node generate a block-complete event
([STM32C5 RM0522, LPDMA events](https://www.st.com/resource/en/reference_manual/rm0522-stm32c5-series-armbased-32bit-mcus-stmicroelectronics.pdf#page=421)).
Either the IRQ or a foreground sample acknowledges a pending flag once.
A single flag cannot count coalesced wraps. Service TC within one block
(2,048 bytes at 6 Mbps, 8N1, takes about 3.41 ms). The foreground is
the sole consumer. It validates the span again when committing a read.

The same status read also checks data transfer, link update and settings
faults. They can occur independently of USART errors. The foreground
rejects that span and records the DMA cause before rearming the channel.

Overrun, framing and noise errors also break the packet stream, even when
DMA keeps running. The service drops unread bytes through the observed
error boundary and abandons incomplete requests. If the boundary can be
located in the unread span, later bytes remain queued for the next pass.

A reload in progress is neither readable nor idle. Poll again on a later
service pass. If the cursor stays ambiguous, recovery rearms DMA and records
a transport error without guessing a byte count. A confirmed unread count
at least as large as the ring quarantines that window. Only the board calls
`dxl_stm32_uart_lpdma_recover_rx_gap()` to release it, reset any partial
packet and cancel pending predecessor waits. A raw passthrough session
stops on loss. Already accepted side effects are not replayed.

Use `make test` here for the register model. The tests do not measure
hardware interrupt latency.
