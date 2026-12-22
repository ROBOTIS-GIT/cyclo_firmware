# K1 IMU REV07 Pin Map

STM32H562AGI6. Verify PA8 to sensor pin 9 against the PCB netlist before
using CLKIN. The MCU schematic marks PA8 as unconnected.

| Signal | MCU Pin | Configuration |
|---|---|---|
| ICM CS | PI0 | GPIO output, idle high |
| SPI2 SCK | PI1 | AF5 |
| SPI2 MISO | PI2 | AF5 |
| SPI2 MOSI | PI3 | AF5 |
| UART5 TX | PB13 | AF14 |
| UART5 RX | PB12 | AF14 |
| RS-485 DE | PC8 | UART5 DE AF8, active high |
| ICM INT1 | PB2 | EXTI2, rising edge, no pull |
| Status LED | PB1 | GPIO output, active low |
| Board voltage | PA1 | Analog ADC input |
| HSE | PH0/PH1 | 16 MHz crystal |
| SWD | PA13/PA14 | SWDIO/SWCLK |
| Sensor pin 9 / CLK_OUT | PA8 | TIM1_CH1 AF1; 32000 Hz, 50% duty after sensor mux verification |

No native USB update path or INT2 interrupt is configured.
The application uses MCU-generated CLKIN, RTC_MODE=1, nominal 1000 Hz.
PA8 is high impedance during bootloader/startup and becomes an output only
after the driver verifies sensor pin 9 as CLKIN. TIM1 uses 240 MHz / 7500.
Waveform and electrical qualification remain pending; there is no fallback.
The board header rejects other revisions and duplicate functional GPIOs.
