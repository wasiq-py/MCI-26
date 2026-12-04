# Self-Balancing Robot (STM32F3 Discovery)

Final project, EE/CE 376L Microcontrollers and Interfacing Lab, Habib University.
Group: Wasiq Adnan (10577), Samee Saqib (10258).

A two-wheeled robot that balances itself. It reads the tilt from the on-board gyroscope and accelerometer, fuses them with a complementary filter, and drives the wheels with a PD controller that runs in a 200 Hz timer interrupt.

Result: the robot balanced for up to 27.9 min in one run (angle within 1 deg of the set-point 94 % of the time, std 0.61 deg) and recovered from pushes of about 18 deg.

## Hardware

| Part | Use |
|---|---|
| STM32F3 Discovery (STM32F303VC) | controller, on-board gyroscope (SPI1) and accelerometer (I2C1) |
| Motor shield + 2 DC motors | wheels, shield `Vin` fed by the battery only (about 10 V), never wired to an STM32 pin |
| USB-TTL adapter (3.3 V) | serial link to the PC on USART1 (the ST-LINK on our board has no virtual COM port) |

Not used: Bluetooth module, line sensor, wheel encoders.

## Pins

| Pin | Function | Used for |
|---|---|---|
| PA5 / PA6 / PA7 | SPI1 SCK / MISO / MOSI | gyroscope |
| PE3 | GPIO out | gyroscope chip select |
| PB6 / PB7 | I2C1 SCL / SDA | accelerometer |
| PC6 | TIM3 CH1 (PWM) | right motor speed (shield D10) |
| PC7 | TIM3 CH2 (PWM) | left motor speed (shield D9) |
| PC0 / PC1 | GPIO out | right motor direction (shield D8 / D12) |
| PC2 / PC3 | GPIO out | left motor direction (shield D7 / D6) |
| PC4 | USART1 TX | to adapter RXD |
| PC5 | USART1 RX | from adapter TXD |
| PA13 / PA14 | SWDIO / SWCLK | programming and debug |

Adapter wiring: PC4 to RXD, PC5 to TXD, GND to GND. Leave the adapter VCC open (the board is powered over the ST-LINK USB cable). The full table is in `PINOUT.md`.

## CubeMX settings

- Clock: HSE 8 MHz (from the ST-LINK), PLL x6, SYSCLK 48 MHz, APB1 24 MHz (timers 48 MHz), APB2 48 MHz
- TIM6: prescaler 47, period 4999, 200 Hz update interrupt (control loop)
- TIM3: prescaler 47, period 999, 1 kHz PWM on CH1 and CH2
- SPI1: master, 8 bit, prescaler 16 (3 Mbit/s), CPOL high, CPHA 2nd edge, software CS
- I2C1: 100 kHz
- USART1: 115200 8N1, RX interrupt
- Interrupt priorities: SysTick 0, USART1 1, TIM6 2

## Code layout (`Core/Src`)

| File | Job |
|---|---|
| `main.c` | start-up, calibration, main loop (printing, commands) |
| `sensors.c` | gyroscope (SPI) and accelerometer (I2C) drivers, calibration |
| `control.c` | TIM6 interrupt: angle estimate, safety checks, PD update, motor output |
| `pid_controller.c` | PD controller |
| `motors.c` | PWM and direction pins of the two motors |
| `comms.c` | serial output (data lines) |
| `settings.c` | live settings and the serial command parser |
| `Inc/config.h` | all tunable constants (gains, set-point, dead band, limits) |

Final parameters: `KP 100`, `KD 2.0`, `SETPOINT -4.0`, `ANGLE_DEADBAND 0.3`, `MIN_PWM 20`, `FILTER_ALPHA 0.995`, `OUTPUT_LIMIT 1000`.

## Build and flash

1. Open the folder in VS Code (STM32Cube extension, CMake + GNU Arm toolchain).
2. Build with the CMake `Debug` preset.
3. Connect the Discovery by its ST-LINK USB cable and flash/debug from VS Code.
4. Connect the USB-TTL adapter (see Pins). It shows up as a new COM port.
5. Press RESET. The robot waits 7 s, calibrates the gyroscope (hold it still), then balances.

If the robot falls, the motors stay off until the next RESET.

## Serial protocol (115200 8N1)

The robot sends one data line every 20 ms (50 Hz):

```
D,ms,angle,acc_angle,gyro_rate,error,p,i,d,output
```

Start-up lines: `BOOT`, `IDS`, `RUN_START`, `CAL`, `INIT`, `CFG`, `DATA_START`.

Commands (end with newline, reply `OK` or `ERR`): `kp=`, `ki=`, `kd=`, `sp=`, `mode=`, `db=`, `minpwm=`, `alpha=`, and `get` to read the settings back.

## PC tools (`tools/`)

Needs `pip install pyserial matplotlib numpy`. Only one program can use the COM port at a time.

- `python tools\dash\server.py` : dashboard with live plots, live tuning and an automatic CSV recorder for every run (`--sim` runs without a robot)
- `python tools\telemetry.py` : live telemetry window (last 10 s: angle, gyro, P/I/D, output, wheel PWM); reads the dashboard stream, or `--port COMx` directly
- `python tools\tuner.py` : live tuning and run summary
- `python tools\test_parser.py` : tests for the recorder

## Documentation

- `PINOUT.md` : full pin table
- `LAB11_NOTES.md` : notes on the firmware and the serial protocol
- Final report (LaTeX/PDF) : architecture, block diagrams, results
