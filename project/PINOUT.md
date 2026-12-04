# Lab 11 pinout (STM32F303VCT6, STM32F3 Discovery, LQFP100)

Documentation only. Nothing in the code uses the PLANNED rows yet.
"IN USE" rows were read from `Lab_11.ioc`, `Core/Src/main.c` and `stm32f3xx_hal_msp.c`.
ADC channel names of the PLANNED rows were checked against the CubeMX database
(`STM32F303V(B-C)Tx.xml`). Header availability and 5 V tolerance could NOT be checked offline,
see the notes below the table.

| Pin | Function | Used for | Status |
|---|---|---|---|
| PA5 | SPI1_SCK | gyroscope clock | IN USE |
| PA6 | SPI1_MISO | gyroscope data out | IN USE |
| PA7 | SPI1_MOSI | gyroscope data in | IN USE |
| PE3 | GPIO output | gyroscope chip select (CS), idle high | IN USE |
| PB6 | I2C1_SCL | accelerometer clock | IN USE |
| PB7 | I2C1_SDA | accelerometer data | IN USE |
| PC4 | USART1_TX | serial to PC (115200 baud, tuner.py) | IN USE |
| PC5 | USART1_RX | serial from PC (commands) | IN USE |
| PC6 | TIM3_CH1 PWM | right motor speed (shield D10) | IN USE |
| PC7 | TIM3_CH2 PWM | left motor speed (shield D9) | IN USE |
| PC0 | GPIO output | right motor direction A (shield D8) | IN USE |
| PC1 | GPIO output | right motor direction B (shield D12) | IN USE |
| PC2 | GPIO output | left motor direction A (shield D7) | IN USE |
| PC3 | GPIO output | left motor direction B (shield D6) | IN USE |
| PA11 | USB_DM | USB (configured by CubeMX, not used by the code) | IN USE |
| PA12 | USB_DP | USB (configured by CubeMX, not used by the code) | IN USE |
| PA13 | SWDIO | programming / debug | IN USE |
| PA14 | SWCLK | programming / debug | IN USE |
| PB3 | SWO | trace output | IN USE |
| PA0 | GPIO input | blue user button B1 | IN USE (board) |
| PE8 | GPIO output | LD4 blue LED | IN USE (board, not driven by the code) |
| PE9 | GPIO output | LD3 red LED | IN USE (board) |
| PE10 | GPIO output | LD5 orange LED | IN USE (board) |
| PE11 | GPIO output | LD7 green LED | IN USE (board) |
| PE12 | GPIO output | LD9 blue LED | IN USE (board) |
| PE13 | GPIO output | LD10 red LED | IN USE (board) |
| PE14 | GPIO output | LD8 orange LED | IN USE (board) |
| PE15 | GPIO output | LD6 green LED | IN USE (board) |
| PE0 | GPXTI0 (event, rising) | MEMS_INT1 (gyro), not used | IN USE (CubeMX) - see EXTI note |
| PE1 | GPXTI1 (event, rising) | MEMS_INT2 / DRDY (gyro), not used | IN USE (CubeMX) - see EXTI note |
| PE2 | GPXTI2 (event, rising) | DRDY accelerometer, not used | IN USE (CubeMX) |
| PE4 | GPXTI4 (event, rising) | MEMS_INT3 accelerometer, not used | IN USE (CubeMX) |
| PE5 | GPXTI5 (event, rising) | MEMS_INT4 accelerometer, not used | IN USE (CubeMX) |
| PF0 / PF1 | RCC_OSC_IN / OSC_OUT | 8 MHz clock from the ST-LINK (HSE bypass) | IN USE (board) |
| PC14 / PC15 | RCC_OSC32 | 32 kHz crystal | IN USE (board) |
| PD0 | GPIO + EXTI0 (rising) | RIGHT encoder (shield D4), single channel | PLANNED |
| PD1 | GPIO + EXTI1 (rising) | LEFT encoder (shield D5), single channel | PLANNED |
| PB12 | ADC4_IN3 | QTR-8A OUT1 | PLANNED |
| PB14 | ADC4_IN4 | QTR-8A OUT2 | PLANNED |
| PB15 | ADC4_IN5 | QTR-8A OUT3 | PLANNED |
| PD8 | ADC4_IN12 | QTR-8A OUT4 | PLANNED |
| PD9 | ADC4_IN13 | QTR-8A OUT5 | PLANNED |
| PD10 | ADC3_IN7 / ADC4_IN7 | QTR-8A OUT6 | PLANNED |
| PD11 | ADC3_IN8 / ADC4_IN8 | QTR-8A OUT7 | PLANNED |
| PD12 | ADC3_IN9 / ADC4_IN9 | QTR-8A OUT8 | PLANNED |

## Planned encoders (later)

- One signal each (single channel). The direction comes from the sign of the motor command.
- Right encoder = shield D4 -> PD0 (EXTI rising). Left encoder = shield D5 -> PD1 (EXTI rising).
- Power the encoder modules from the SHIELD 5 V pin. Do NOT connect the shield 5 V to the STM 5 V pin
  when the STM is powered from USB or a power bank (two supplies would be tied together).
- Check the encoder HIGH level with a multimeter. If it is about 5 V, first check in the STM32F303VC
  datasheet (pin definitions table, "I/O structure" column) that PD0 and PD1 are 5 V tolerant (FT).
  I could not confirm this offline. If they are not FT, use a resistor divider (for example 10 k / 15 k).

**EXTI conflict to fix before using the encoders:** an EXTI line number can only come from ONE port at a time.
PD0 needs EXTI line 0 and PD1 needs EXTI line 1, but CubeMX currently sets PE0 and PE1 as
`GPIO_MODE_EVT_RISING` (MEMS_INT1 / MEMS_INT2 of the on-board gyro, not used by this robot). In CubeMX set
PE0 and PE1 to "Reset_State" (or plain input without EXTI) when the encoders are added. PA0 (the user button)
is a plain input without EXTI now, so it is fine as long as it stays that way.

## Planned QTR-8A line sensor (later)

- All 8 outputs are on ADC4 (PD10, PD11, PD12 also exist on ADC3). CubeMX channel names:
  OUT1 PB12 = ADC4_IN3, OUT2 PB14 = ADC4_IN4, OUT3 PB15 = ADC4_IN5, OUT4 PD8 = ADC4_IN12,
  OUT5 PD9 = ADC4_IN13, OUT6 PD10 = ADC4_IN7, OUT7 PD11 = ADC4_IN8, OUT8 PD12 = ADC4_IN9.
  (Your proposed list "ADC34_IN7/8/9" is right: the same pins work on ADC3 and ADC4.)
- Power the QTR-8A from the STM **3.3 V** pin, NOT 5 V. The analog outputs swing up to the supply
  voltage and ADC pins are not 5 V tolerant. GND common. LEDON left unconnected or tied to 3.3 V.
- No conflicts with the Discovery board LEDs (PE8..PE15) or the user button (PA0). PD8 / PD9 also have
  USART3 and PD0 / PD1 have CAN as alternate functions, which are not used. PB14 / PB15 have TIM15 / TIM1 as
  alternate functions, not used.
- ADC4 is a different ADC than anything used now (nothing uses ADC at the moment), so no conflict there.
  With a single ADC4 sequence of 8 channels the whole line is read in one scan.

## Which planned pins are broken out on the STM32F3 Discovery headers?

I could not verify this: the Discovery user manual (UM1570) is not available offline here, and the CubeMX
database only describes the chip, not the board. Please check the P1 / P2 pin tables in UM1570 for
PD0, PD1, PB12, PB14, PB15, PD8, PD9, PD10, PD11, PD12. From memory, most free GPIOs of this chip are on the
two 2x25 headers, but do not wire anything before checking each of these ten pins in the table.
The shield names D4 / D5 (encoders) are your own shield mapping and were not checked either.
