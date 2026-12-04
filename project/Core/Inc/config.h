/**
  * config.h - all tunable numbers of the balancing robot (macros only, no code).
  *
  * The values of KP, KI, KD, SETPOINT, ANGLE_DEADBAND, MIN_PWM, FILTER_ALPHA and CONTROLLER_MODE are
  * only the START values: the robot copies them into the live settings (settings.c) at every reset,
  * and the dashboard can change them while it runs.
  */
#ifndef CONFIG_H
#define CONFIG_H

// ---------- Axis and sign choices (tested on the real robot) ----------
// The board is upside down on the robot. The robot tips about the wheel axle.
// - Gyroscope: the Y axis is the one that rotates with the tilt (X barely moved).
//   Tilting forward gave a NEGATIVE gy, so GYRO_SIGN = -1 to make forward positive.
// - Accelerometer: the X axis is the pitch axis. Y only reacted to sideways tilt.
//   Tilting forward gave a positive angle, so ACC_SIGN = +1.
// - The gyro and the accelerometer are different chips, so their axis letters
//   do not have to match (gyro Y, accelerometer X).
// - Result: tilting forward is a POSITIVE angle for both sensors.
// ---------- Accelerometer (LSM303AGR, I2C) ----------
#define LSM_WRITE_ADDR   0x32      // I2C write address of the accelerometer
#define LSM_READ_ADDR    0x33      // I2C read address of the accelerometer
#define LSM_WHO_AM_I     0x0F      // register that holds the sensor ID (0x33)
#define LSM_CTRL_REG1    0x20      // control register 1 (rate and axes on)
#define LSM_CTRL_REG4    0x23      // control register 4 (range)
#define LSM_OUT_X_L      0x28      // first data register (X low byte). Y is 0x2A, Z is 0x2C
#define ACC_SCALE        3.9f      // mg per count (+/-2 g range, 10 bit)
#define RAD_TO_DEG       57.2958f  // degrees per radian

// ---------- Gyroscope (I3G4250D, SPI) ----------
#define GYRO_WHO_AM_I    0x0F      // register that holds the sensor ID (0xD3)
#define GYRO_CTRL_REG1   0x20      // control register 1 (rate, power and axes)
#define GYRO_OUT_X_L     0x28      // first data register (X low byte). Y is 0x2A, Z is 0x2C
#define GYRO_SCALE       0.00875f  // dps per count (+/-245 dps range)

// ---------- Filter settings ----------
#define DT               0.005f    // seconds. 200 Hz control loop (TIM6). Used by the filter AND the PID
#define CALIB_SAMPLES    20        // number of readings averaged in calibrate_old() (CAL_MODE 1)
#define CAL_MODE         2         // 2 = new calibration (gyro offset from 400 samples with a movement check, NO accelerometer offsets, filter starts at the measured tilt). 1 = old way (20 samples, accelerometer offsets removed, filter starts at 0)
#define CAL_SAMPLES      400       // CAL_MODE 2: readings averaged (400 x about 6.5 ms = about 2.6 s)
#define CAL_DELAY_MS     5         // CAL_MODE 2: wait between two readings
#define CAL_STD_LIMIT    1.0f      // CAL_MODE 2: gyro std (dps) of the tilt axis above this = the robot moved, redo
#define CAL_MAX_TRIES    3         // CAL_MODE 2: how many times the calibration is tried
#define FILTER_ALPHA     0.995f    // complementary filter: weight of the gyro (the accelerometer gets 1 - this). Default of the variable filter_alpha

// ---------- Which axis tilts the robot? (tested, see the comment block above) ----------
// 0 = X, 1 = Y, 2 = Z
#define ACC_AXIS         0         // accelerometer axis along the tilt direction (0 = X)
#define GYRO_AXIS        1         // gyro axis that rotates with the tilt (1 = Y)
#define ACC_SIGN         1.0f      // +1 or -1: turns the accelerometer angle around
#define GYRO_SIGN        -1.0f     // +1 or -1: turns the gyro rate around

// ---------- Output on the serial port ----------
#define PRINT_MODE       3         // 1 = acc_angle,gyro_rate,angle (Task 1)   2 = angle,motor_output,error (Task 2)   3 = tuner.py protocol (D lines, 50 Hz)
#define CHECK_IDS        0         // 1 = print the sensor IDs once at start (for checking), 0 = only numbers (for the plot)
#if PRINT_MODE == 3
#define DISPLAY_TICKS    4         // ticks between prints. 200 Hz / 4 = 50 Hz
#else
#define DISPLAY_TICKS    20        // ticks between prints. 200 Hz / 20 = 10 Hz
#endif

// ---------- Controller settings (tuned on the robot) ----------
#define CONTROLLER_MODE  2         // (default of the variable controller_mode) 1 = PI, 2 = PD, 3 = PID  (P only is NOT allowed). KI is only used in mode 1 and 3
#define KP               100.0f    // proportional gain (output counts per degree)
#define KI               10.0f      // integral gain (output counts per degree per second)
#define KD               2.0f      // derivative gain (output counts per degree per second)
#define SETPOINT         -4.0f      // wanted angle in degrees (the real balance point, tuned: -4)
#define INTEGRAL_LIMIT   300.0f    // anti-windup: the I term is kept between +/- this value (output counts)
#define OUTPUT_LIMIT     1000.0f   // the PID output is kept between +/- this value (output counts, PWM goes 0 to 999)
#define ANGLE_DEADBAND   0.3f      // degrees around the setpoint where the motors stay off
#define RAMP_STEP        1000       // the motor output can change at most this much per tick (output counts per 5 ms)

// ---------- Motor settings ----------
#define MOTOR_SIGN_RIGHT -1        // +1 or -1: turns the right wheel direction around
#define MOTOR_SIGN_LEFT  -1        // +1 or -1: turns the left wheel direction around
#define MIN_PWM          20        // dead zone: smallest PWM (0 to 999) that makes the motor move
#define MAX_PWM          999       // largest PWM = timer period (CCR goes 0 to 999)
#define TEST_MOTORS      0         // 1 = only test the motors (no PID, no timer). Wheels OFF the ground! 0 = normal
#define TEST_PWM         500       // PWM (0 to 999) used by the motor test

// ---------- Safety ----------
#define FALL_ANGLE       25.0f     // degrees. Above this angle the motors stop
#define RESUME_ANGLE     20.0f     // degrees. Below this angle the controller starts again
#define SAT_OUTPUT       800       // output (either direction) at or above this counts as "pushing hard"
#define SAT_TICKS        100       // ticks in a row (100 ticks = 0.5 s) of pushing hard while |angle| grows = fallen
#define MAX_RUN_SECONDS  0         // 0 = off. Above 0: fallen = 1 after this many seconds from the start (test runs always end)

// ---------- Manual drive (dashboard) ----------
#define MANUAL_MAX_PCT        60   // largest speed (percent) of the fwd / back commands
#define MANUAL_TIMEOUT_TICKS  60   // a fwd / back command expires after this many ticks (60 ticks = 300 ms)
#define MANUAL_MAX_RAW_PWM    600  // largest raw PWM of the "pwm L R" command

// ---------- Timing test ----------
#define TIMING_TEST      0         // 1 = measure the interrupt time and print the longest one (microseconds) every second. 0 = normal
// ---------- Black box recorder ----------
#define LOG_MODE         1         // 1 = record the last 2 s and print them after a fall (motors stay off until RESET). 0 = normal
#define LOG_SIZE         400       // number of samples kept (400 samples at 200 Hz = 2 seconds)

#endif /* CONFIG_H */
