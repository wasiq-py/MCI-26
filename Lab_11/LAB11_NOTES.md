# Lab 11 Notes (Wasiq + Samee Saqib, EE/CE 376L)

## 1. Status
- Task 1 (angle estimation): VERIFIED on the board.
- Task 2 (PD/PI/PID + motors): code written, builds with 0 warnings (also with TEST_MOTORS 1, CONTROLLER_MODE 3, CHECK_IDS 1). NOT flashed, motors NOT wired yet. Default: CONTROLLER_MODE 2 (PD), TEST_MOTORS 0.
- PIDController struct and Init/Update signatures now match the instructor's pid.h exactly (see Decisions). Sensor reads are now burst reads (1 I2C + 1 SPI transfer per tick). Still not flashed.

## 2. Settings in main.c
| Setting | Value | Note |
|---|---|---|
| ACC_AXIS / ACC_SIGN | 0 (X) / 1.0f | verified in Task 1 |
| GYRO_AXIS / GYRO_SIGN | 1 (Y) / -1.0f | verified in Task 1 |
| DT | 0.005f s | 200 Hz, ONE macro used by the filter and the PID |
| CHECK_IDS | 0 | 1 prints sensor IDs once at start |
| CONTROLLER_MODE | 2 | 1 = PI, 2 = PD, 3 = PID. P only is not allowed |
| KP / KI / KD | 100 / 1 / 7 | tuned on the robot. KI is NOT used in mode 2 (PD) |
| SETPOINT | 0 deg | upright |
| INTEGRAL_LIMIT | 300 | anti-windup: the I term (already times Ki) is clamped to +/- this, in output units |
| OUTPUT_LIMIT | 1000 | PID output clamp (output counts) |
| ANGLE_DEADBAND | 0.5 deg | inside +/- this around SETPOINT the motors are off and the integral is frozen |
| RAMP_STEP | 200 | motor output may change at most 200 per tick (5 ms) |
| MOTOR_SIGN_RIGHT / LEFT | -1 / -1 | both reversed (forward tilt made the wheels go backwards with +1) |
| MIN_PWM | 80 | dead zone compensation, only added when the output is not 0 |
| MAX_PWM | 999 | timer period |
| TEST_MOTORS / TEST_PWM | 0 / 500 | 1 = motor wiring test only (no PID, no timer) |
| FALL_ANGLE / RESUME_ANGLE | 45 / 20 deg | safety stop / restart |
| PRINT_MODE | 2 | 1 = `acc_angle,gyro_rate,angle` (Task 1, %.2f,%.2f,%.2f), 2 = `angle,motor_output,error` (Task 2) |
| DISPLAY_TICKS | 20 | 200 Hz / 20 = 10 Hz print |
| TIMING_TEST | 0 | 1 = measure ISR time with the DWT cycle counter, print `ISR max us = N` once per second instead of the normal line |
| Gyro CTRL_REG1 | 0x4F | was 0x0F (100 Hz). 0x4F = 200 Hz output |

Printed line (10 Hz, CSV, no labels): `angle,motor_output,error`, e.g. `3.25,-65,-3.25`.
Plot signal names: "Angle", "Motor output", "Error". (sensorplot_lab11.py has y-limit +/-200 and the old names; for this line use names above and y-limit about +/-1000.)

Functions in main.c: gyro_read, gyro_write, gyro_init, gyro_read_all (SPI burst), LSM_Init, LSM_read_all (I2C burst), read_sensors, calibrate, update_angle, print_data, PIDController_Init, PIDController_Update, set_motor_right, set_motor_left, set_motors, test_motors (all in USER CODE 0), HAL_TIM_PeriodElapsedCallback (USER CODE 4).

ISR flow (TIM6, 200 Hz): read_sensors -> update_angle -> safety check (fallen flag, 45/20 deg) -> pid_error = SETPOINT - angle -> if fallen: integral = 0, motors 0; else PIDController_Update, motor_output = -pid_output, set_motors -> tick_count++, every 20 ticks display_flag = 1. main() prints when display_flag is 1 and clears it.

## 3. Pins and peripherals
- SPI1 master (CPOL high, CPHA 2nd edge, prescaler 16): I3G4250D gyro. CS = PE3, set high at start.
- I2C1 100 kHz: LSM303AGR accelerometer (write 0x32, read 0x33).
- USART1 115200 8N1 -> ST-LINK COM7. Terminal: `python -m serial.tools.miniterm COM7 115200`
- Clock: HSE bypass, PLL x6, SYSCLK 48 MHz, APB1 24 MHz, APB2 48 MHz.
- TIM6: prescaler 47, period 4999 = 200 Hz, update interrupt, preemption priority 1. SysTick priority 0 (higher), so blocking HAL I2C/SPI reads inside the TIM6 interrupt do not hang.
- TIM3 PWM, prescaler 47, period 999 = 1 kHz, CCR 0..999.

| Motor | PWM | Direction pins | Forward | Backward |
|---|---|---|---|---|
| Right | TIM3 CH1 = PC6 (D10) | PC0 (D8), PC1 (D12) | D8 high, D12 low | D8 low, D12 high |
| Left | TIM3 CH2 = PC7 (D9) | PC2 (D7), PC3 (D6) | D7 high, D6 low | D7 low, D6 high |
Stop = both direction pins low and PWM 0.
- Board is mounted upside down on the robot, long edge along driving direction, tips about the axle. Z about -1 g upright.

## 4. Test log
- 2026-11-27: Build check only. Debug build, 0 warnings, FLASH 37864 B (14.4%), RAM 3480 B (8.5%). No board test yet.
- 2026-11-27: Axis test. With GYRO_AXIS 0 the gyro barely reacts (acc_angle ~15-20 deg, summed gyro only ~3 deg), so X is probably the wrong gyro axis. Added temporary AXIS_TEST switch (1 = print gx,gy,gz, 2 = print ax,ay,az, 0 = normal). Set to 1. Rebuilt with AXIS_TEST 1, 0 warnings. Gyro axis test IN PROGRESS: tilt forward/back and see which of gx,gy,gz moves most.

- 2026-11-27: Gyro axis test (AXIS_TEST 1) done. Y (gy) is the tilt axis, and a forward tilt gives a NEGATIVE gy. Integration check by summing gy*0.1: front 90 deg about -70 deg, front to back about +150 deg, back to straight about -90 deg. Sizes are roughly right (hand motion and 100 ms sampling make it inexact), so Y is the correct axis. Settings changed to GYRO_AXIS 1, GYRO_SIGN -1.0f, AXIS_TEST 0. Rebuilt, 0 warnings, FLASH 37880 B.
- 2026-11-27: Sideways-tilt test with ACC_AXIS 1 (Y): acc_angle reacts to sideways tilt but barely to forward/back tilt (only about -10 deg at a 90 deg forward tilt). So accel Y is the roll axis and accel X is the pitch axis. Settings changed to ACC_AXIS 0, ACC_SIGN 1.0f, GYRO_AXIS 1, GYRO_SIGN -1.0f, AXIS_TEST 0. Rebuilt, 0 warnings.
- 2026-11-27: Task 1 VERIFIED on the board. Forward tilt gives positive acc_angle and positive gyro_rate. angle follows acc_angle within about 1 degree when held at +74 and -80 deg. Final settings: ACC_AXIS 0, ACC_SIGN 1.0f, GYRO_AXIS 1, GYRO_SIGN -1.0f. Set CHECK_IDS 0 and AXIS_TEST 0 so only the three comma-separated numbers print. Added a comment block (axis and sign reasons) at the top of USER CODE PD. Rebuilt, 0 warnings, FLASH 37752 B.
- 2026-11-27: Before changing CubeMX settings: checked that all our code in main.c is inside USER CODE blocks (31 BEGIN / 31 END, nothing of ours outside). Backup of main.c, CMakeLists.txt, LAB11_NOTES.md and Lab_11.ioc saved in D:\MCI-26\Lab_11_backup_20261127_2332\ (Task 1 verified version). `-u _printf_float` lives in the root CMakeLists.txt, which CubeMX does not overwrite.

- 2026-11-27: Task 2 code written and built. Checked the CubeMX-generated code: htim3 (PSC 47, ARR 999, CH1 and CH2 PWM, PC6/PC7 AF2), htim6 (PSC 47, ARR 4999, NVIC priority 1, 0), GPIOC PC0-PC3 push-pull output default low, SysTick priority 0, priority grouping 4. All match the plan. Builds with 0 warnings: FLASH 43768 B (16.7%). Also built with TEST_MOTORS 1 + CONTROLLER_MODE 3 + CHECK_IDS 1: 0 warnings. Backup of the Task 1 final main.c: D:\MCI-26\Lab_11_backup_20261127_2332\main_task1_final.c. Nothing flashed, motors not wired.

- 2026-11-28: pid.h found in the project folder. Matched PIDController to it and made sensor reads burst reads. Builds with 0 warnings in 3 combinations: default (FLASH 43760 B), TIMING_TEST 1 (43848 B), CONTROLLER_MODE 3 + TEST_MOTORS 1 + CHECK_IDS 1 (43816 B). Not flashed, ISR time NOT measured yet (estimate only, see section 7). Backup of the version before this change: D:\MCI-26\Lab_11_backup_20261127_2332\main_task2_v1.c.

- 2026-11-28: First run with motors wired: on a forward tilt the wheels moved backwards. Fix: MOTOR_SIGN_RIGHT and MOTOR_SIGN_LEFT set to -1 (both wheels reversed). Not re-tested yet.

- 2026-11-28: Robot jittered and drew too much current when nearly upright. Cause: angle noise of about 0.1 deg flipped the sign of the output, and MIN_PWM made every flip a big jump. Fix: dead band (ANGLE_DEADBAND 1.0 deg), ramp (RAMP_STEP 50), OUTPUT_LIMIT 600. Builds with 0 warnings, FLASH 43968 B. Not flashed. Backup of the version before: D:\MCI-26\Lab_11_backup_20261127_2332\main_task2_v2.c.

- 2026-11-28: Pre-submission clean-up. Added PRINT_MODE (default 2). Every macro now has a comment with its unit. TIMING_TEST and TEST_MOTORS commented. TIMING_TEST variables moved next to the DWT start (no behaviour change). No gain values or logic changed. Builds with 0 warnings in 3 combinations: default (FLASH 43880 B), PRINT_MODE 1 + TIMING_TEST 1 (43968 B), TEST_MOTORS 1 + CHECK_IDS 1 + CONTROLLER_MODE 3 (43944 B). Not flashed. Backup of the version before: D:\MCI-26\Lab_11_backup_20261127_2332\main_task2_v3.c.

## 5. Decisions and reasons
- Offsets (calibrate): gyro has a zero-rate offset, without removing it the angle drifts several degrees. Accel offsets removed too.
- Z keeps 1 g in calibrate (sign aware) because gravity must stay on Z for the angle formula. Upside down means Z is negative.
- acc_angle = atan2(ACC_SIGN*acc[ACC_AXIS], fabsf(acc[2])): fabsf on Z so the angle works upside down.
- DT = 0.1 s because the loop delay is 100 ms. Task 2 will move this to a 200 Hz timer ISR (DT = 0.005).
- ACC_AXIS = 0 (X): with Y the angle barely changed for forward/back tilt (-10 deg at 90 deg) but reacted to sideways tilt, so Y is roll. X is the pitch axis. The accelerometer and gyro are separate chips, so their axis letters need not match (acc X pitch, gyro Y pitch).
- GYRO_AXIS = 1 (Y): the axis test showed gy is the one that moves when the robot tips about the axle; X barely reacted (summed only ~3 deg).
- GYRO_SIGN = -1: forward tilt gave a negative gy, but we want forward tilt to be a positive angle (same direction as acc_angle). Multiplying by -1 makes the gyro rate positive for forward tilt, so gyro and accelerometer agree in the filter.
- 0.98 / 0.02 filter weights are given by the manual.
- Float literals use `f` suffix and atan2f/fabsf so the build has no double-precision warnings.
- DT 0.005 (200 Hz): the manual wants 100 to 200 Hz in a timer interrupt. The same DT macro is used by the complementary filter and the PID sampling_time.
- Gyro rate set to 200 Hz (CTRL_REG1 0x4F, DR bits = 01) so there is a new gyro value at every 200 Hz tick. The accelerometer was already 200 Hz.
- Derivative term uses -gyro_rate (not the difference of errors): d(error)/dt = -d(angle)/dt = -gyro_rate when the setpoint is constant. The gyro is less noisy than subtracting two errors, and it has no spike when the setpoint changes. PIDController_Update(controller, setpoint, imu_reading) only gets the angle, so gyro_rate is read from the global.
- Error = setpoint - angle. A forward tilt gives a negative error, so pid_output is negative. The ISR sends motor_output = -pid_output, so a forward tilt drives both wheels forward (clockwise).
- Default mode is PD (2) because KI starts at 0. PI or PID with KI = 0 would behave like P only, which is not allowed.
- Safety: |angle| > 45 deg stops the motors and clears the integral. It restarts below 20 deg.
- PIDController, motors and the callback are plain functions inside main.c, no extra files.
- Motor PWM is only started after calibration. TIM6 is started last, after calibration and PWM start.

- pid.h match: struct fields are sampling_time, kp, ki, kd, proportional, integral, derivative, prev_error, motor_output. Init(controller) takes only the pointer, so it fills the gains from the KP/KI/KD/DT macros and zeros the rest. Update(controller, setpoint, imu_reading) returns void, the result is in controller->motor_output. pid.h has no limit fields, so the limits are the macros INTEGRAL_LIMIT and OUTPUT_LIMIT. Because pid.h has `derivative` and `prev_error`, the D term could be an error difference; we still use -gyro_rate (smoother) and only store prev_error.
- I term: `integral` holds the I term itself (ki * sum of error * dt), clamped to +/- INTEGRAL_LIMIT. P and D terms are stored in `proportional` and `derivative`, so motor_output = proportional + integral + derivative.
- Burst reads: accelerometer register 0x28 | 0x80 (I2C auto-increment, bit 7). Gyro command = 0x28 | 0x80 | 0x40 = 0xE8: bit 7 = read, bit 6 = address auto-increment. (0x28 | 0x40 alone would be a WRITE, the read bit 0x80 is also needed.) CS stays low for the whole SPI transfer. calibrate() uses the same two burst functions, so Task 1 values stay the same as before.

- Dead band: in the ISR, if |angle - SETPOINT| < ANGLE_DEADBAND the motors get 0 and PIDController_Update is NOT called, so the integral cannot wind up there. The filter keeps running every tick and the printed error is still the real error.
- Ramp: the wanted output (-pid.motor_output) is followed with a step limit of RAMP_STEP per tick, so the output cannot jump from 0 to a large value. A sign change goes through 0, where both direction pins are low. MIN_PWM is only added in set_motor_right/left when the output is not 0. MIN_PWM itself is still a one-step jump from 0 (motors need it to start), keep it small.
- OUTPUT_LIMIT is a tuning macro, 600 for now.

## 6. Problems and fixes
- `-u _printf_float` was missing, so sprintf with %f would print nothing. Added it to the root CMakeLists.txt (user-editable file, not overwritten by CubeMX) instead of cmake/stm32cubemx/CMakeLists.txt, which CubeMX regenerates.
- 2026-11-27: after adding AXIS_TEST, the build failed with "missing terminating \" character" because my edit script put a real line break inside the sprintf format strings instead of `

`. Fixed in print_data(). Build is clean again (0 warnings, FLASH 37864 B).
- With CHECK_IDS 0 the variable `msg` in main() was unused (warning). Moved `char msg[64];` inside the `#if CHECK_IDS` block. No logic change.

## Final submitted values
| Macro | Value | Unit / meaning |
|---|---|---|
| CONTROLLER_MODE | 2 | PD (KI is not used in this mode) |
| KP | 100 | output counts per degree |
| KI | 1 | output counts per degree per second (only used in PI/PID) |
| KD | 7 | output counts per degree per second |
| MIN_PWM | 80 | PWM counts (0 to 999) |
| RAMP_STEP | 200 | output counts per 5 ms tick |
| OUTPUT_LIMIT | 1000 | output counts (PWM is clamped to 999) |
| ANGLE_DEADBAND | 0.5 | degrees |
| INTEGRAL_LIMIT | 300 | output counts |
| DT | 0.005 | seconds (200 Hz) |
| SETPOINT | 0 | degrees |
| FALL_ANGLE / RESUME_ANGLE | 45 / 20 | degrees |
| MOTOR_SIGN_RIGHT / LEFT | -1 / -1 | direction flip |
| PRINT_MODE | 2 | Task 2 line |
| Supply voltage | 7 to 11 V | robot battery supply range |

## 7. Open questions and next step
- ISR time: NOT measured yet. Estimate only: I2C at 100 kHz, one burst is about 80 bits = about 0.8 to 0.9 ms (before: 6 single-byte reads of about 36 bits each = about 2.4 ms). SPI at 3 MHz, 7 bytes = about 20 us plus HAL overhead. Float math (atan2f) is small on the FPU. Expected total about 1 ms of the 5 ms period. To measure: set TIMING_TEST 1, flash, read `ISR max us = N` each second. If N > 3000, options (do not change 200 Hz without asking): (a) raise I2C to 400 kHz (CubeMX timing change), (b) read the accelerometer every 2nd tick (100 Hz) while the gyro stays at 200 Hz, (c) lower the loop to 100 Hz.
- NEXT ACTION: flash with TIMING_TEST 1 and report the max ISR time. Then check Task 1 behaviour (still values near 0 and angle tracks the accelerometer), then TEST_MOTORS 1 with the motors wired (wheels off the ground, motor supply off at first).

## 8. Black box recorder (LOG_MODE)
- Macros: LOG_MODE (1 = on, default) and LOG_SIZE = 400 (last 2 s at 200 Hz). Everything is inside `#if LOG_MODE` in main.c; gains, filter, ramp and dead band are unchanged.
- At the END of every TIM6 tick the ISR saves angle, gyro_rate and motor_output into the circular arrays log_angle[], log_gyro[], log_motor[] (index wraps around, log_count stops at LOG_SIZE). No printing in the ISR.
- When fallen goes 0 -> 1, that tick is still saved, then log_running = 0 (recording stops) and dump_ready = 1.
- With LOG_MODE 1 the "resume" branch is compiled out, so fallen stays 1 and the motors stay off until RESET.
- main(): when dump_ready == 1 it prints `LOG_START`, then one line per sample, oldest first, `index,angle,gyro_rate,motor_output` (for example `0,1.25,-3.4,120`), then `LOG_END`. Then dump_ready = 0. After the dump the normal 10 Hz print is also off (display_flag is cleared), the robot does nothing until RESET.
- If the robot falls in the first 2 s, fewer than 400 lines are printed (log_count lines).
- RAM added: 3 arrays x 400 x 4 B = 4800 B, plus log_index, log_count, log_running, dump_ready = 16 B, so about 4816 B. Measured .bss: 3244 B -> 8056 B (+4812 B, the linker rounds small items). Total RAM used 8528 B of 40 KB (20.8 %). FLASH 44412 B. Build: 0 warnings. Not flashed.
- Not tested on the robot yet. The dump of 400 lines at 115200 baud takes about 1 s with the motors already off.

## 9. Extra safety rules (SAT_OUTPUT, SAT_TICKS, MAX_RUN_SECONDS)
- Both rules are in the TIM6 interrupt, after the normal FALL_ANGLE check. They only set `fallen = 1`, so everything after that is the same as a normal fall (motors off, black box dump when LOG_MODE is 1).
- Rule 2 (stuck at full output): if |motor_output| >= SAT_OUTPUT (800) for SAT_TICKS (100 ticks = 0.5 s) in a row, and |angle| is bigger than it was when that run started, then fallen = 1. If |angle| did not grow, a new 0.5 s window starts. If the output drops below 800 at any tick, the count goes back to 0. It uses the output from the previous tick (the ramped value that was actually sent to the motors).
- Rule 3 (test timer): MAX_RUN_SECONDS, default 0 = off. When above 0, a tick counter runs from the start of the interrupt (200 ticks per second) and sets fallen = 1 every tick after the time is over, so with LOG_MODE 0 the robot cannot resume either. The start is when TIM6 starts, after the 7 s delay and the calibration.
- Needed `#include <stdlib.h>` for abs().
- RAM added: about 12 B (sat_count, sat_start_angle, run_ticks only if MAX_RUN_SECONDS > 0). Total RAM 8536 B, FLASH 44516 B. Build: 0 warnings (also checked with MAX_RUN_SECONDS 10 and LOG_MODE 0 and 1). Not flashed, not tested on the robot.

## 10. Sensor read error checking
- gyro_read_all(): the status of HAL_SPI_Transmit and HAL_SPI_Receive is checked. CS is always set high again first. If either one is not HAL_OK, gyro_raw is NOT changed (the old values stay), `gyro_errors` goes up by 1, and the function returns.
- LSM_read_all(): the status of HAL_I2C_Mem_Read is checked. If it is not HAL_OK, acc_raw is NOT changed, `acc_errors` goes up by 1, and the function returns.
- In both functions `data[6]` now starts as all zeros.
- calibrate() uses the same two functions, so a failed read during calibration repeats the last values (and is counted).
- The counters (volatile int, never reset) are printed in the LOG dump as a header line `ERRORS,<gyro>,<acc>` just before `LOG_START`. A non-zero number means that many 5 ms ticks used old sensor data.
- RAM added: 8 B (two counters). Build: 0 warnings. Not flashed, not tested on the robot.

## 11. Live tuning over serial and automatic run recording (tools/tuner.py)

### Firmware (main.c)
- New run-time variables (volatile, start from the macros): controller_mode, kp, ki, kd, setpoint, angle_deadband, min_pwm, filter_alpha (new macro FILTER_ALPHA = 0.995). The ISR, PIDController_Update, set_motor_* and update_angle use the variables. The macros are only the defaults. Current defaults are the macros as they are in main.c now: mode 3, KP 100, KI 10, KD 3, SETPOINT 0, deadband 0.3, MIN_PWM 200, alpha 0.995.
- UART command receiver: HAL_UART_Receive_IT, byte callback HAL_UART_RxCpltCallback fills rx_line[48], '
' sets cmd_ready. USART1 interrupt priority 2 (TIM6 = 1, SysTick = 0), enabled in code; USART1_IRQHandler is defined in main.c (USER CODE 4), there is no other one. The line is parsed in the main loop (handle_command), never in the interrupt.
- Damaged lines: a UART error (overrun while the TIM6 interrupt runs) or a too long line marks the line bad; it is thrown away and main() sends `ERR rx`. Numbers must be read completely (strtod, `kp=90x` is rejected), so a line with a lost character cannot set a wrong value silently, except when the lost character is a digit at the END of a number that still parses ("kp=100" -> "kp=10"). The UART overrun flag catches this case. tuner.py also compares the OK reply with what it sent.
- Commands (lowercase, one per line): kp= ki= kd= sp= mode= db= minpwm= alpha= get kill ping. Ranges: kp 0..300, ki 0..100, kd 0..10, sp -5..5, mode 1..3, db 0..2, minpwm 0..400, alpha 0.9..0.9999. Replies: `OK name=value`, `ERR range name`, `ERR value name`, `ERR cmd unknown`, `PONG`, `get` -> CFG line. After a good setting command pid.integral = 0 and an `EV,<ms>,name=value` line is sent. The OK value has 3 decimals for gains (`OK kp=90.000`), 4 for alpha, integers for mode/minpwm.
- kill: killed = 1 and set_fallen(3). The motors are off in the next tick (<= 5 ms) and stay off until RESET.
- Fall reason: set_fallen(reason) stores the first reason, angle, gyro_rate, motor_output and time. 1 = angle above FALL_ANGLE, 2 = saturation rule, 3 = kill, 4 = MAX_RUN_SECONDS timer (new). Direction F/B = sign of the angle.
- PRINT_MODE 3 is now the default (PRINT_MODE 1 and 2 still work). DISPLAY_TICKS is 4 (50 Hz) in mode 3, 20 otherwise. The interrupt copies the values once per print into snap_* variables (so one D line is one moment) and the main loop prints them. pid_updated = 0 when the motors are off in the dead band or fallen, then p, i, d are printed as 0.
- INIT: one extra read_sensors + update_angle after calibration is printed, then `angle` is put back to 0, so the filter starts as before (behaviour unchanged).
- The 7 s start delay: BOOT is sent before it. Commands sent during the delay / calibration are thrown away (rx buffer cleared before TIM6 starts). Send commands after DATA_START.
- With LOG_MODE 0 the FALL line and the dump are not printed (the recorder needs LOG_MODE 1).
- ISR time: not measured. The additions are one HAL_GetTick + 9 variable copies every 4th tick and a function call only on a fall, so the estimate is a few microseconds on top of the 943 us measured before. Use TIMING_TEST 1 to measure.
- Build: 0 warnings (also checked with PRINT_MODE 1/2/3, LOG_MODE 0/1, MAX_RUN_SECONDS 10, TIMING_TEST 1). FLASH 57496 B, RAM 8712 B. Not flashed. No CubeMX step needed.

### Serial protocol (all lines end with 

)
```
BOOT,1                                 right after reset, before the 7 s delay
RUN_START,<HAL_GetTick ms>
CAL,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z
INIT,acc_angle,angle,gyro_rate
CFG,mode,kp,ki,kd,sp,db,minpwm,alpha,dt,ramp_step,output_limit,integral_limit,fall_angle,resume_angle,sat_output,sat_ticks,motor_sign_right,motor_sign_left
DATA_START
D,<ms>,<angle>,<acc_angle>,<gyro_rate>,<error>,<p>,<i>,<d>,<output>     50 Hz, ms since RUN_START
EV,<ms>,<name>=<value>                 after every accepted setting
FALL,<ms>,<reason>,<angle>,<gyro_rate>,<output>,<F|B>
ERRORS,<gyro_errors>,<acc_errors>
LOG_START
<i>,<angle>,<gyro_rate>,<motor_output>   400 lines, oldest first, 200 Hz
LOG_END
```

### PC program
- Install: `pip install pyserial matplotlib numpy` (tkinter is part of Python).
- Run: `python tools\tuner.py` (PORT = COM7, SAVE_DIR = D:\Balancing_bot_CSV, both at the top of the file). Close miniterm / other serial programs first, only one program can use COM7.
- Every BOOT closes the open run (end_reason RESET) and starts a new one. Files per run: `run_NNN_<date>_<time>.csv` (header comments with calibration, settings, voltage, note; data rows with the current settings in every row; EV comment lines; footer), `run_NNN_blackbox.csv` (only after a fall), one row in `summary.csv`, `latest_run.txt` ("RUNNING run_..." while a run is in progress), `COLUMNS.txt` (explains every column and sign). Read a run with `pandas.read_csv(file, comment='#')`.
- The GUI has the live plot (10 s), entry boxes that follow what the robot really uses (CFG / EV lines), Send / Send all / Get, a red KILL button, supply voltage and note boxes (the note of the last finished run can be edited after RESET with "Save note"), the last-run summary with rule-based suggestions (thresholds in the THRESH dict, nothing is changed automatically), and an Open folder button. A command with no answer within 0.4 s is sent again (twice at most).
- Offline test: `python tools\test_parser.py` (fake run with a fall and a live kp change, fake run ended by RESET, note edit). All checks pass.
- Manual test with miniterm (close tuner.py first): `python -m serial.tools.miniterm COM7 115200`, press RESET, wait for the D lines, type `kp=90` + Enter. Expect `OK kp=90.000` and `EV,<ms>,kp=90.000`. `ping` -> `PONG`, `get` -> a CFG line, `kp=999` -> `ERR range kp`, `kill` -> `OK kill` then the FALL line, ERRORS and the LOG block.

### Pins
- See PINOUT.md. Found: PE0 / PE1 are configured as EXTI event pins by CubeMX and would collide with PD0 / PD1 (EXTI lines 0 / 1) when the encoders are added.

## 12. Manual drive + dashboard V1 (tools/dash)

### Firmware changes
- Macro defaults now: CONTROLLER_MODE 2, KP 100, KI 10, KD 1.5, SETPOINT 0, ANGLE_DEADBAND 0.5, MIN_PWM 120.
- Interrupt priorities are set in code (USER CODE 2, after the CubeMX init): SysTick 0, USART1 1, TIM6 2. Reason: the UART has no receive FIFO, so it must be able to interrupt the 0.9 ms TIM6 interrupt. The old "USART1 below TIM6" rule of section 11 is replaced by this. The UART callback is short and does not block.
- `control_mode` 0 = BALANCE (default after reset, unchanged behaviour), 1 = MANUAL. `manual_output`, `manual_ticks`. Macros MANUAL_MAX_PCT 60, MANUAL_TIMEOUT_TICKS 60 (300 ms).
- New commands (reply from the main loop): `manual` -> `OK ctl=manual`; `balance` -> `OK ctl=balance` (resets the integral and the output); `fwd N` / `back N` (0..60 %, only in MANUAL, else `ERR not manual`) -> `OK fwd N` / `OK back N`; `stop` (any mode) -> `OK stop`; unknown -> `ERR unknown` (was `ERR cmd unknown`). `manual`, `balance`, `fwd` and `back` answer `ERR killed` after `kill` (my choice: kill means "motors off until RESET"). `ping` still answers `PONG`. kp ki kd sp mode db minpwm alpha get kill unchanged. CFG field order unchanged (control_mode is not in CFG, it is in HB).
- `manual_output = N * (MAX_PWM - min_pwm) / 100`; set_motor_* adds min_pwm itself. A fwd/back command expires after 300 ms, so releasing the button or unplugging the cable stops the wheels.
- Heartbeat once per second (PRINT_MODE 3 only): `HB,<ms>,<control_mode>,<fallen>`.
- ISR: in MANUAL it still reads the sensors and updates the angle, but skips the fall / saturation safety, the PID and the black box dump; D lines continue. In MANUAL, `fallen` is not evaluated, so the robot can lie on its side and still be driven. Switching to `balance` re-enables the safety: if the angle is already above FALL_ANGLE the robot falls at once (motors off, black box dump, RESET needed). The BALANCE code was moved inside `else { }` of the new `if (control_mode == 1)`, otherwise unchanged.
- Timing test: build with TIMING_TEST 1, flash, read the lines `ISR max us = N` (once per second, in miniterm or the dashboard console; D lines are replaced by it in that build). Not measured yet. Final state: TIMING_TEST 0.
- Build: 0 warnings, FLASH 58392 B, RAM 8720 B. Also compile-checked PRINT_MODE 1/2/3, LOG_MODE 0/1, TIMING_TEST 0/1. Not flashed.

### Dashboard
- Run: `pip install pyserial`, then `python tools\dash\server.py` (opens http://127.0.0.1:8765/). `--sim` = fake robot without hardware, `--no-browser`, `--port`, `--serial-port`. VS Code tasks "Dashboard" and "Dashboard (sim)" (Terminal > Run Task). The page also opens inside VS Code with the command "Simple Browser: Show" and the URL.
- **Only ONE program can use COM7 at a time**: tools/tuner.py, the dashboard, miniterm and the debugger's serial view exclude each other. If Connect fails with "access denied" / "busy", close the others (and unplug / replug if a crashed program still holds it).
- Files: `tools/dash/server.py` (SerialLink class = the only owner of the port, `line_callbacks` / `status_callbacks` lists for a later recorder, simulator, HTTP + SSE), `tools/dash/index.html` (one file, no CDN), `tools/dash/test_server.py`. No `reference/lfr_tuner.html` existed in the project, so the look is my own (CSS variables, light/dark, pills, cards, console, `makeParamRow` + `PARAMS` table for V2).
- Security: 127.0.0.1 only; Host must be 127.0.0.1:PORT or localhost:PORT; Origin (if sent) the same; a random token is injected into the page and required as `X-Token` on every POST and /ports, and as `?token=` on /events (403 otherwise); max 20 fwd/back per second; speed capped at 60 (MAX_MANUAL_PCT, same as the firmware); `stop` x3 when the /events stream closes, `stop` before a disconnect, `stop` on a serial error (best effort).
- Robot state (pill): BOOT -> booting (the robot is in its 7 s start delay and throws commands away), RUN_START -> calibrating, DATA_START or HB -> ready, no line for 2 s while ready -> stale. The server refuses commands (HTTP 409) until ready; only `stop` is always allowed.
- Retry: a command that gets no OK / PONG / CFG / ERR reply within 0.4 s (for example after `ERR rx`) is sent again, at most 2 times. Not retried: fwd, back, stop, ping.
- SSE messages: `status` {connected, port, baud, robot}, `line` {dir, text, ms}, `stats` {rx_per_s, data_per_s, age_ms, rtt_ms}. D lines are counted, not forwarded.
- Page: Connection card (port list, baud, Ping, Auto-ping every 2 s when ready), Manual drive card (enable checkbox, speed 10..60 %, hold-to-drive FORWARD / BACKWARD with W / S / arrows, big STOP = Space / Esc / X, stop on release, leave, cancel, blur, tab hidden), Console (raw command box, e.g. `kp=100`, `get`; HB and auto-ping lines hidden unless "show HB / auto-ping" is ticked; repeated fwd/back lines shown once per press).
- Tests: `python tools\dash\test_server.py` (all pass with the simulator).
- First hardware test (wheels OFF the ground, supply on): flash, close miniterm / tuner.py, start the dashboard, pick COM7, Connect. Press RESET: the Robot pill goes booting (7 s) -> calibrating -> ready. Ping shows an RTT. Tick "Enable manual drive" (Ctl pill = Manual). Hold Forward: wheels turn forward; release: they stop within 0.3 s. Same for Backward. STOP works with the mouse and with Space. Hold Forward and unplug USB: wheels stop within 0.3 s. Plug in, Connect again (the robot keeps running; you see HB and D lines, state becomes ready). Untick manual: the robot goes back to BALANCE.
- Git: `.gitignore` of the repo is a whitelist, so the new files are ignored. To commit them: `git add -f Lab_11/tools/dash/server.py Lab_11/tools/dash/index.html Lab_11/tools/dash/test_server.py Lab_11/PINOUT.md Lab_11/LAB11_NOTES.md Lab_11/tools/tuner.py Lab_11/tools/test_parser.py` (`.vscode/tasks.json` is ignored too). Nothing was committed.


## 13. Dashboard V2 (settings, KILL, live plot, automatic run recorder)

Firmware: not changed for V2 (no re-flash needed if section 12 firmware is already on the board).

### Files
- `tools/dash/recorder.py` (new): the recorder moved out of `tools/tuner.py` (class Recorder, stats, suggestion rules, constants, SAVE_DIR = D:\Balancing_bot_CSV). Output format unchanged. `tools/tuner.py` now imports it; `tools/test_parser.py` passes unchanged. tuner.py is no longer needed but must not run at the same time as the dashboard (one program per COM7).
- `tools/dash/server.py`: feeds every line from the SerialLink to the recorder (`App.on_line`), plus every sent command (`feed_tx`), batches the D samples, new endpoints below.
- `tools/dash/index.html`: settings panel (PARAMS table + `makeParamRow`), KILL, live plot (canvas), run panel, last run, recent runs.
- `tools/dash/test_server.py`: V1 tests + V2 tests (sim run with a fall, RESET during a run, live changes, note edit, data batching, /open-folder, endpoint security).

### Recorder rules (what is new compared with tuner.py)
- Same state machine: BOOT closes the open run (end_reason RESET); RUN_START .. DATA_START opens the file; FALL + ERRORS + LOG block write the black box and end the run (KILL if reason 3); a serial disconnect ends it with DISCONNECT. HB lines are not recorded.
- Manual drive marks inside the run file (comment lines, same `# EV t_ms=.. name=value` style): `ctl=manual`, `ctl=balance` (from the robot's OK reply) and `cmd=fwd_30`, `cmd=stop` for every fwd / back / stop command sent (t_ms = time of the last D sample, so about 20 ms resolution). fwd repeats every 100 ms, so a long manual drive adds many lines; they are comments, `pandas.read_csv(..., comment='#')` skips them.
- Supply voltage and note: stored in the run header at RUN_START; the note of the last finished run can be edited afterwards (footer `# note_final=`, summary.csv row and latest_run.txt are updated).

### New endpoints (all need Host / Origin check and the token, like the old ones)
- `POST /note {"run":N|null,"note":".."}`: run null = note for the next run header; run N = edit the last finished run (404 if N is not that run). Printable ascii, max 200 characters.
- `POST /volts {"value":"10.8"}`: digits and a dot only.
- `GET /runs`: last 20 rows of summary.csv as JSON, newest first.
- `POST /open-folder`: opens the fixed run folder in Explorer, nothing from the client is used.
- `kill` is now accepted by `/cmd` even before the robot is `ready`.

### New /events messages (the old status / line / stats stay)
- `{"t":"cfg","mode":..,"kp":..,"ki":..,"kd":..,"sp":..,"db":..,"minpwm":..,"alpha":..}` from the CFG and EV lines (what the robot really uses). Also sent when a page connects.
- `{"t":"run","state":"idle|calibrating|recording|ended","n":..,"file":..,"elapsed_s":..}` on every state change and once per second.
- `{"t":"data","rows":[[t_ms,angle,acc_angle,gyro_rate,error,p,i,d,out],..]}` one batch every 100 ms (about 5 rows). D lines are still never sent as console lines.
- `{"t":"fall","reason":"ANGLE|SAT|KILL|TIMER","angle":..,"direction":"F|B","t_ms":..}`
- `{"t":"summary", ..summary row.., "suggestions":[".."]}` when a run ends.

### Page
- Settings rows (kp 0..300, ki 0..100, kd 0..10, sp -5..5, mode 1..3, db 0..2, minpwm 0..400, alpha 0.9..0.9999): applied when the slider is released, on number-box change, or with the +/- buttons. A row is orange ("dirty") until the robot confirms that value (OK / EV / CFG); `ERR range` flashes it red and puts the value back. Rows are enabled when the robot is ready and not killed (they work in balance and in manual mode). Get, Send all, and a hint that the robot reloads its macro defaults after every RESET.
- KILL (always enabled) sends `kill` three times 20 ms apart. Banner "KILLED, press RESET on the robot"; manual / drive / settings stay disabled until a BOOT line is seen again.
- Live plot: last 10 s, angle + acc_angle + dashed setpoint, gyro, output (fixed -1000..1000 with dashed +-800), latest numbers at the right, Pause / Resume, red line at a fall and the plot freezes for 3 s after a fall (it also stops drawing when new data stops). A new run clears it.
- Run card: supply voltage, note (sent to the server 0.4 s after typing, written to the next run header), Save note (edits the last finished run), Open folder, Copy latest path. Header pill and a yellow banner "Hold the robot still, then let go when the wheels start" while calibrating.
- Last run card (summary numbers + suggestion lines) and Recent runs table (GET /runs, refreshed when a run ends and when the page opens).

### Simulator (--sim)
- After RUN_START it sends CAL, INIT, CFG, DATA_START, D lines at 50 Hz (a decaying sine that depends on kp / kd: good values decay, bad values grow) and HB. Settings commands answer like the firmware (OK + EV, `ERR range`, `ERR value`), `get` answers CFG, `kill` and a fall send FALL + ERRORS + a 400-sample black box, the fall comes after a random 5 to 20 s (or the angle exceeds 25 deg). The console command `sim reset` (not a firmware command) sends BOOT and starts over with default settings.
- The sim never writes into D:\Balancing_bot_CSV: it uses a temp folder (printed at start) or `--save-dir X`.

### How to run
- `cd /d D:\MCI-26\Lab_11` then `python tools\dash\server.py` (real robot) or `python tools\dash\server.py --sim`. Tests: `python tools\dash\test_server.py`, `python tools\test_parser.py`.
- First hardware test: close tuner.py, miniterm and the debugger serial view. Run the server, Connect COM7, press RESET, wait for Robot = ready (7 s boot + calibration, hold the robot still). Change KP to 90 (Enter in the box or the +/- buttons): the row turns orange, then clean when the robot confirms; the console shows `OK kp=90.000`. Type a note and the supply voltage, hold the robot at the balance point and let go when the wheels start: the Run pill shows Recording and the plot moves. Let it fall or press RESET: check that `run_NNN_...csv` (+ `run_NNN_blackbox.csv` after a fall), `summary.csv`, `latest_run.txt`, `COLUMNS.txt` appear in D:\Balancing_bot_CSV and that the Last run card and Recent runs table fill in. Check KILL during a run: the motors stop, the red banner appears, the run ends with end_reason KILL; RESET clears it.
- Git: the repo `.gitignore` is a whitelist, so these files are ignored. To commit: `git add -f Lab_11/tools/dash/server.py Lab_11/tools/dash/recorder.py Lab_11/tools/dash/index.html Lab_11/tools/dash/test_server.py Lab_11/tools/tuner.py Lab_11/tools/test_parser.py Lab_11/PINOUT.md Lab_11/LAB11_NOTES.md` (`.vscode/tasks.json` is ignored too). Nothing was committed.

## 14. Prep for tuning: new calibration, raw PWM, Test ID (firmware + dashboard)

### Firmware (main.c; flash it, then check it in the dashboard)
- **CAL_MODE** (macro, 2 = new default, 1 = old way for comparison).
  - Mode 2: gyro offset = mean of CAL_SAMPLES 400 readings with HAL_Delay(CAL_DELAY_MS 5) between them (about 6.5 ms per reading incl. the sensor reads, so about 2.6 s, not exactly 2 s), plus the standard deviation of each axis. If the std of the tilt axis (GYRO_AXIS, Y) is above CAL_STD_LIMIT 1.0 dps the robot moved: repeat, at most CAL_MAX_TRIES 3, printing `CAL_RETRY,<try>` (PRINT_MODE 3) before each repeat. After 3 tries the last result is used.
  - Accelerometer offsets are all 0 in mode 2, so acc_angle is the absolute tilt of the sensor and SETPOINT means the real balance angle in this frame (valid across resets).
  - The filter starts at the measured tilt: `angle = start_acc_angle` (mean acc_angle during the calibration), not 0. In mode 1 it starts at 0 as before.
  - The CAL line is longer: the old six fields first, then `gyro_std_x,gyro_std_y,gyro_std_z,start_acc_angle,cal_mode`. (A pre-existing detail: the calibration runs after the 7 s start delay and before RUN_START, so the dashboard Robot pill stays "booting" for about 10 s (7 s + 0.2 s + about 2.6 s), up to about 18 s if CAL_RETRY happens. The Run pill and the "Hold the robot STILL" banner follow BOOT, so they are on during the whole time.)
- Fall, resume and saturation checks now use |angle - setpoint| (the dead band already did). The FALL line direction F/B is the sign of (angle - setpoint). Firmware sp limit is -8..8.
- **`pwm L R`** (MANUAL mode only, else `ERR not manual`; `ERR killed`; `ERR value pwm`; `ERR range pwm` if |L| or |R| > MANUAL_MAX_RAW_PWM 600): raw PWM per wheel straight to the timer, NO MIN_PWM, MOTOR_SIGN kept (positive = forward). Same 300 ms timeout and `stop` as fwd/back. Reply `OK pwm L R`. The telemetry output column shows (L + R) / 2 during a pwm command. FLASH grew by about 3.5 KB (sscanf).
- Build: 0 warnings (also compile-checked with CAL_MODE 1 and 2, PRINT_MODE 1/2/3, LOG_MODE 0/1, TIMING_TEST 0/1). Not flashed.

### Recorder / server
- CAL lines with 7 (old) or 12 (new) fields are accepted. Run header gets `# cal_gyro_std=`, `# cal_start_acc_angle=`, `# cal_mode=` for new files; old files still parse. COLUMNS.txt documents them (it is rewritten when its text changed).
- **Test ID**: `POST /test {"id":".."}` (letters digits `_ . : -` and space, max 40) writes `# EV t_ms=<t> test=<id>` into the run file (and `# EV t_ms=0 test=<id>` at the start of the next run). Nothing is sent to the robot. summary.csv has a new last column `test_id` (an old summary.csv is upgraded in place, old rows padded). The Recent runs table shows it.
- Dashboard setting rows (applied on slider release, Enter / leaving the box, or +/-, never while dragging): alpha 0.98..0.9999, sp -6..6, kp 0..200, kd 0..5, minpwm 0..250, db 0..1 (the firmware clamps are wider: sp -8..8, kp 0..300, kd 0..10, minpwm 0..400, db 0..2).
- Server fix found while testing: a command's retry entry was created after the send, so a very fast reply (the simulator) never cleared it and the command was sent again. Now the entry is created before the send.

## 15. Tabbed test bench (dashboard)

### Layout
- **Always visible**: the top bar has the status strip (Connection, Robot, Ctl, Run N + elapsed, Test ID, Ping, Data), STOP and KILL (same place on every tab; Space / Esc / X = STOP everywhere) and the angle box (top right, 210 x 122 px, never covers STOP / KILL; on screens narrower than 760 px it becomes a bar under the status strip). Angle box: live angle from the newest sample (10 updates/s), sp, error (angle - sp), gyro, output, 3 s sparkline, green < 2 deg from sp, amber 2..8, red > 8, grey "NO DATA" after 1 s without samples. The yellow "Hold the robot STILL" banner and the red "KILLED" banner show on every tab.
- Tabs: Setup | T1 Dead zone | T2 Calibration | T3 Balance point | T4 MIN_PWM | T5 Deadband | T6 KD | T7 Push recovery | T8 Alpha | T9 Endurance | Runs | Console. Switching tabs sends NOTHING; it only changes the view (plots and the recorder keep running). Leaving the Setup or T1 tab while manual drive is on (or a sweep / hold is active) sends `stop`. The open tab is remembered in memory only.
- Every test tab: header (name, goal, pass criterion), "Settings for this test" (only the relevant param rows + the preset values shown next to "Load test settings"), Steps (step runner), a plot with only the relevant signals, Results (manual fields, Save result, the saved rows of that test from tests_log.csv) and a short procedure list. The goal / pass / procedure wording is mine (your test set was not in the project): edit the `TESTS` table at the bottom of index.html.
- Setup: Connection, Run info (supply, Test ID, note, Save note) and the old Manual drive card (W / S / arrows work on this tab only). Runs: Last run, Recent runs, Open folder, Copy latest path. Console: the raw console.

### Step runner (shared)
- Steps = label + commands. Start step: sets Test ID `<T#>.<n>_<label>` (EV line), sends the commands and waits for the robot's `OK name=` for each, then a visible countdown (default 10 s, editable), beep (WebAudio) and the Next button is highlighted. Buttons: Start step, Next, Previous, Repeat. Disabled until Robot = ready (and not killed). A RESET (BOOT) pauses the runner and keeps the table.
- Each finished step adds a row with quick numbers computed in the browser from that step's samples: p2p angle (95th - 5th percentile), mean(angle - sp), oscillation Hz (zero crossings), output sign flips per s, % saturated (|out| >= 800), mean(angle - acc_angle) (T8). Each row has a "Save result" button.

### Per tab
- T1: manual checkbox, left / right raw PWM boxes, Hold PWM, Auto sweep (choose wheel + direction, start N, +10 every 1.5 s, "Moving!" stores N in the table cell). 8 result cells (L / R, fwd / back, air / floor); suggested minpwm = largest floor value; warnings: |fwd - back| > 20 "one-side bias", |L - R| > 20 "will turn". Plot: output. Stores F for T4.
- T2: every BOOT -> CAL is listed (offsets, std, start_acc_angle, retries); mean and spread of gyro_off_y and start_acc_angle; PASS = spread of gyro_off_y <= 0.2 dps, max gyro std y < 1.0 and at least 5 resets (my reading: the start_acc_angle spread is shown, not judged). "Use mean start angle as sp for T3". Save result stores `pass=Y|N`.
- T3: rows sp kp kd db minpwm alpha; preset kp 100, kd 1.5, db 0.5, minpwm 120, alpha 0.995, sp from T2 (or 0). Nudge buttons -0.5 -0.3 -0.1 +0.1 +0.3 +0.5 (send `sp=`), steps try1..try3 (20 s) for the timer and the numbers, results: creep direction / distance cm / seconds with the hint ("crept forward -> lower sp"). Plot: angle with sp line, and mean(angle - sp) over 5 s.
- T4: row minpwm; steps from the T1 result F: F-20, F, F+20, F+40, 120 (editable list + Apply). T5: row db, steps 0.5 0.3 0.1. T6: row kd, steps 0.8 1.2 1.5 2.0 2.5, plot angle + gyro + output.
- T7: row kp, steps 80 100 120 140 (60 s each). Six tap buttons (light1-3, firm1-3): each posts `/mark` (writes `# EV t_ms=.. tap=light1`, the simulator gets a kick), draws a mark on the plot, then Recovered / Fell. Fell ends the step. Per step: light n/3, firm n/3, PASS = all light and at least 2 firm.
- T8: locked (message, rows and Start disabled) until a saved T2 result has `pass=Y`; row alpha, steps 0.995 0.997 0.998, extra number mean(angle - acc_angle) (pass within 1 deg is for you to read in the table). T9: one 60 s step with phases HANDS OFF 0-30 s and TAPS 30-60 s (beep at the change), fields battery V, floor surface, fell hands-off, fell in taps, sudden lurch.
- Presets of T4..T9 are my choice (the other gains at the T3 values); change them in the `TESTS` table.

### New endpoints (token + Host / Origin checks like all others)
- `POST /test-result {"test":"T3","step":"..","fields":{..},"numbers":{ptp,mean_err,osc,flips,sat,accdiff}}` appends a row to `tests_log.csv` in the run folder (header created once) and writes `# RESULT test=.. step=.. key=value ..` into the open run file. test must be T0..T9; at most 20 fields, keys `[A-Za-z0-9_]`, values printable ascii (spaces become `_`).
- `GET /test-results?test=T3` -> that test's rows (last 50).
- `POST /mark {"name":"tap","value":"light1"}` -> `# EV t_ms=.. tap=light1` (the simulator is disturbed).
- tests_log.csv columns: `time,run,test,step,test_id,kp,ki,kd,sp,db,minpwm,alpha,mode,ptp_angle,mean_err,osc_hz,flips_per_s,sat_pct,mean_acc_diff,fields,note` (fields = `key=value` tokens separated by spaces; kp..mode are what the robot reported at that moment).

### Simulator additions
- CAL lines with small random offsets, `pwm L R`, taps (`/mark`) kick the angle (a firm tap with kp < 90 makes it fall), `sim reset` console command.

### Tests and screenshots
- `python tools\dash\test_server.py` now also: runs the REAL page in headless Chrome / Edge (through `tools/dash/cdp.py`, a tiny DevTools client; skipped if no Chrome is found) and checks that switching all tabs sends nothing, that leaving a manual tab sends `stop`, that the step runner writes the Test ID EV line and sends its command, and that the angle box shows a live value and does not overlap STOP; plus /test-result, /test-results, /mark (auth, CSV rows, header once, `# RESULT` / `# EV tap=` in the run file).
- `python tools\dash\shots.py` saves a screenshot of every tab against the simulator in `tools/dash/screens/` (T2 after three simulated resets, T5 with a running step, T7 after a tap, plus a 480 px wide screen).
- Layout notes from the screenshots: the angle box is visible and updating on every tab; on a 480 px screen the status pills wrap onto two lines and the tab bar scrolls sideways (a light scrollbar shows under it). No overlap found.
- Git: `git add -f` also needs `Lab_11/tools/dash/cdp.py`, `Lab_11/tools/dash/shots.py` and the screens if you want them. Nothing was committed.

## 16. Tuned defaults (from the test runs of 2026-12-03 / 04) and result snapshots

### What the data said (D:\Balancing_bot_CSV, runs 1-28, tests_log.csv)
- sp -4: mean angle -3.95 in 32 quiet windows of run 22 with mean output about 0. The balance point moves between sessions (about -3.2 to -4.8), so expect to nudge sp by +-0.5 after a RESET. KI is not used in mode 2 (PD).
- minpwm: 30 and above gives 7-8.7 Hz hunting and 14-17 output flips/s (run 11 T4); 5-25 does not. With kp 100 and db 0.3 the PID output at the edge of the dead band is about 30, so wheels get about 50 PWM = the T1 floor.
- db 0.3: smallest wobble with few flips (run 11: p2p 0.82 deg, 1.9 flips/s; db 0.1: 3.3 flips/s; db 0.5: wanders). kd 1.5-2.0: best damping (run 11 kd 2.0: 0.44 Hz, 0.8 flips/s); kd 2.5 more jitter and worse in run 11. kp 80-100 recover all 12 taps (run 22, kd 2.5); kp 120 fell.
- The robot starts every run with the macro defaults, so the tuned values must be in main.c (run 28 came up with sp 0 / minpwm 120 / db 0.5 and fell).

### Changes
- main.c macros: KP 100, KI 10 (unused), KD 2.0, SETPOINT -4.0, ANGLE_DEADBAND 0.3, MIN_PWM 20, FILTER_ALPHA 0.995, CONTROLLER_MODE 2. Build: 0 warnings, FLASH 61892 B. Re-flash needed. Hold the robot near -4 deg at start-up (the filter starts at the measured tilt and the fall check is |angle - sp| > 25).
- Dashboard (`TUNED` in index.html): all test presets keep these values and only the tested one changes (T3 sp from T2 if you used that button, else -4). T8 steps are now alpha 0.985, 0.99, 0.995 (the data showed mean(angle - acc) already -0.3 to -0.6 deg at 0.995 and bias grows with alpha). The simulator defaults match.
- Results keep the settings of the STEP: Save now sends the settings the robot reported and the Test ID of that step, and the server writes them into tests_log.csv (kp..mode and test_id columns). Before, those columns held the settings of the moment you clicked Save. Old rows in tests_log.csv are unchanged (trust the step name and the run files for those). Results saved from the manual forms (T1, T2, T3, T7, T9) still use the settings at the click.
- Sim: the fall check uses |angle - sp| like the firmware.
- Tests: `test_server.py` has a new check for the stored step settings; all pass. The `project/` folder in the repo still holds the older copy until it is refreshed and pushed.

## 17. Modular firmware (main.c split into modules with header files)

The robot code was one 1900-line `main.c`. It is now split by job. The function bodies were copied unchanged; only headers, includes and a few call sites are new. Build: 0 warnings, RAM 8752 B (same), FLASH 61988 B (+96 B). Also compile-checked with PRINT_MODE 1/2/3, LOG_MODE 0/1, CAL_MODE 1/2, MAX_RUN_SECONDS 10, TIMING_TEST 1, TEST_MOTORS 1. Behaviour is meant to be identical; flash and run the dashboard tests as before.

| Module (Core/Src + Core/Inc) | What it owns |
|---|---|
| `config.h` | every tunable number (macros only): pins/axes/signs, gains (start values), safety limits, manual limits, CAL_MODE, PRINT_MODE, LOG_MODE, TIMING_TEST |
| `settings.c/.h` | the live settings (`kp ki kd setpoint angle_deadband min_pwm filter_alpha controller_mode`), start from the config.h macros at every reset |
| `sensors.c/.h` | gyro (SPI) + accelerometer (I2C) reads with error counting, `read_sensors`, `calibrate` (CAL_MODE 1/2), `update_angle` (complementary filter); `angle`, `acc_angle`, `gyro_rate`, offsets |
| `pid_controller.c/.h` | `PIDController` struct, `PIDController_Init/Update` (PI / PD / PID) |
| `motors.c/.h` | `set_motor_right/left`, `set_motors`, the raw `..._raw` versions (no MIN_PWM), `test_motors` |
| `control.c/.h` | run state (`fallen`, `killed`, `control_mode`, manual variables, `fall_*`, `snap_*`), `set_fallen`, and the 200 Hz TIM6 interrupt `HAL_TIM_PeriodElapsedCallback` (BALANCE: safety, dead band, PID, ramp; MANUAL: fwd/back/pwm) |
| `blackbox.c/.h` | the 2 s recorder: `blackbox_record()` (end of every tick) and `blackbox_service()` (prints it once after a fall); empty when LOG_MODE 0 |
| `comms.c/.h` | USART1: `send_text`, `print_data`, `print_cfg`, the command receiver and `handle_command`, heartbeat, `comms_send_run_header`, `USART1_IRQHandler` |
| `main.c` | CubeMX init code plus the start-up sequence (USER CODE 2) and the main loop (USER CODE 3): `comms_service(); blackbox_service();` and the data print |

Rules of thumb
- To change a number: `config.h` (start values) or the live row in the dashboard. To add a serial command: `handle_command` in `comms.c`. To change the control law: `control.c` (loop) and `pid_controller.c`. Sensor filtering/calibration: `sensors.c`.
- Dependencies go one way: `config` and `settings` at the bottom, then `sensors`, `pid_controller`, `motors`, then `control`, `blackbox`, `comms`, then `main`. (`sensors.c` only uses `comms.h` for `send_text` in the calibration retry message.)
- CubeMX: the new files are listed in the root `CMakeLists.txt` (`target_sources`, a user part CubeMX does not regenerate). The peripheral handles (`hi2c1 hspi1 htim3 htim6 huart1`) are declared `extern` in `main.h` between `USER CODE BEGIN/END EFP`, so a regenerate keeps them. The TIM6 / USART1 priorities and the `USART1_IRQHandler` are still set in code, not in CubeMX.
- Naming kept from the old code (`LSM_Init`, `gyro_read_all`, ...) so the notes in sections 1-16 still apply. `sat_count` is the only module-internal variable that is shared (`balance` command resets it); the other counters in `control.c` are `static`.
- The `project/` folder in the repo is an older copy of the project and was not updated.
