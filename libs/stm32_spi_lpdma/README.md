# STM32 SPI DMA

The SPI driver supports these transfer modes and resources.

- board-supplied static TX/RX buffers
- board-supplied SPI instance, LPDMA channels, DMA requests, and IRQ numbers
- register-read transfers with a configurable read-command mask
- raw full-duplex transfers for packetized sensors
- optional CS hold after a successful raw transfer, so packet sensors can read
  a small header, keep CS asserted, then DMA-read the remaining body
- foreground `ready`/`complete` polling after tiny DMA IRQ handlers
- timeout, abort, DMA-error, SPI-register, and EOT-recovery profiling

DMA interrupts record completion or errors. The foreground service completes
or aborts the transfer before the sensor driver starts another one.
