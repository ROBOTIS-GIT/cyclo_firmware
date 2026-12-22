# K1 HAT C5 bootloader

REV05 and REV07 use the same v1 image, board name `k1_hat_c5` and USART2
transport. H5 forwards channel 6 over UART7. The application still
depends on board wiring. Choose it by the physical PCB revision.

```sh
make -j8 BOARD=k1_hat_c5-rev05 bootloader
make -j8 BOARD=k1_hat_c5-rev07 bootloader
make images
```

The last command checks that both bootloader binaries match.
See [entry, recovery and all CT rates](../../../docs/updating.md) and the
[wire protocol](../../../libs/bootloader/README.md#baud-negotiation).
