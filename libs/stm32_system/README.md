# STM32 system helpers

Each board configures its clocks. These helpers validate the clock tree,
configure interrupts and transfer control between images.

- `stm32_system_clear_flash_empty_flag()`: clears `FLASH_ACR.EMPTY` after
  programming/debug flows so reset can enter user flash.
- `stm32_system_mask_flash_ecc_nmi()`: masks Flash double-ECC NMI while
  bootloaders probe erased or partially programmed metadata rows.
- `stm32_system_jump_to_image()`: validates an image vector, runs an
  optional board-owned pre-jump cleanup callback, deinitializes HAL, clears
  SysTick/NVIC state, relocates `VTOR`, restores main-stack execution state,
  and jumps to the target reset handler.
- `stm32_system_clock_capture()` and `stm32_system_clock_validate()`:
  compare the clocks configured by CubeMX with the board settings.
- `stm32_system_clock_expect_all_equal()`: use when SYSCLK, HCLK and PCLK
  run at the same frequency. Supply the clock source and required ready flags.
- `stm32_system_configure_systick_1ms()` and `stm32_system_systick_1ms_ready()`:
  configure and check the C5 tick after clock setup. CubeMX2/HAL2
  `LL_Init1msTick()` leaves `TICKINT` disabled. Enable it for `HAL_GetTick()`.
- `stm32_system_configure_irq_priorities()`: applies a caller-owned IRQ
  priority table using the MCU's active NVIC priority grouping.
- `stm32_system_configure_gpio_exti_irq()`: prepares a GPIO EXTI line,
  source, trigger, pending flags, and NVIC IRQ using caller-supplied board
  constants.
- `stm32_system_stop_exti_irq()`: disables a GPIO EXTI line and clears its
  pending EXTI/NVIC state.
- `stm32_system_pclk2_timer_clock_hz()`: returns the effective APB2 timer
  clock, including the timer-clock doubling rule when the APB prescaler is not
  1.
- `stm32_system_configure_update_irq_timer()`: configures a basic update
  interrupt cadence on a caller-selected timer/IRQ with bounded 16-bit period
  math.
- `stm32_system_stop_update_irq_timer()`: disables a caller-selected update
  IRQ timer and clears its pending IRQ.

See [STM32 timebase](../cyclo_stm32_timebase/) for timing helpers.
