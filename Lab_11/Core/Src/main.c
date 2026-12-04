/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// PID controller struct (copied from the instructor's pid.h)
typedef struct
{
  // User-defined
  float sampling_time;   // time between updates in seconds
  float kp;
  float ki;
  float kd;

  float proportional;    // P term of the last update
  float integral;        // I term (kept between +/- INTEGRAL_LIMIT)
  float derivative;      // D term of the last update
  float prev_error;      // error of the last update
  float motor_output;    // final controller output (P + I + D, clamped)
} PIDController;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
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
#define KD               1.5f      // derivative gain (output counts per degree per second)
#define SETPOINT         0.0f      // wanted angle in degrees (0 = upright)
#define INTEGRAL_LIMIT   300.0f    // anti-windup: the I term is kept between +/- this value (output counts)
#define OUTPUT_LIMIT     1000.0f   // the PID output is kept between +/- this value (output counts, PWM goes 0 to 999)
#define ANGLE_DEADBAND   0.5f      // degrees around the setpoint where the motors stay off
#define RAMP_STEP        1000       // the motor output can change at most this much per tick (output counts per 5 ms)

// ---------- Motor settings ----------
#define MOTOR_SIGN_RIGHT -1        // +1 or -1: turns the right wheel direction around
#define MOTOR_SIGN_LEFT  -1        // +1 or -1: turns the left wheel direction around
#define MIN_PWM          120        // dead zone: smallest PWM (0 to 999) that makes the motor move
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
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */
float acc[3];            // accelerometer in g (X, Y, Z), offset removed
float acc_offset[3];     // accelerometer offsets from calibration
float gyro[3];           // gyroscope in degrees per second, offset removed
float gyro_offset[3];    // gyroscope offsets from calibration
float gyro_std[3];       // standard deviation of the gyro during calibration (CAL_MODE 2), dps
float start_acc_angle = 0;   // mean tilt from the accelerometer during calibration (CAL_MODE 2): the filter starts here

float acc_angle = 0;     // tilt angle from the accelerometer (degrees)
float gyro_rate = 0;     // angular rate from the gyroscope (degrees/second)
volatile float angle = 0;  // final filtered angle (degrees), shared with the interrupt

// Settings that can be changed live over the serial port (commands kp=..., see handle_command).
// They start with the macro values. main() writes them, the interrupt only reads them.
volatile int controller_mode = CONTROLLER_MODE;    // 1 = PI, 2 = PD, 3 = PID
volatile float kp = KP;                            // proportional gain
volatile float ki = KI;                            // integral gain
volatile float kd = KD;                            // derivative gain
volatile float setpoint = SETPOINT;                // wanted angle (degrees)
volatile float angle_deadband = ANGLE_DEADBAND;    // dead band (degrees)
volatile int min_pwm = MIN_PWM;                    // smallest PWM that moves the motors
volatile float filter_alpha = FILTER_ALPHA;        // complementary filter weight of the gyro

PIDController pid;               // the controller
volatile int motor_output = 0;   // value sent to the motors (positive = forward)
volatile float pid_error = 0;    // error = setpoint - angle
int fallen = 0;                  // 1 = robot fell over, motors are off
volatile int control_mode = 0;   // 0 = BALANCE (default), 1 = MANUAL (fwd / back commands)
volatile int manual_output = 0;  // output counts in MANUAL mode (positive = forward)
volatile int manual_ticks = 0;   // ticks left before the manual command expires
volatile int manual_raw = 0;     // 1 = the "pwm L R" command is active (raw PWM per wheel, no MIN_PWM)
volatile int manual_pwm_left = 0;    // raw PWM of the left wheel (positive = forward)
volatile int manual_pwm_right = 0;   // raw PWM of the right wheel
volatile int killed = 0;         // 1 = "kill" command received, never resume
volatile int fall_reason = 0;    // 1 = angle above FALL_ANGLE, 2 = saturation rule, 3 = kill command, 4 = MAX_RUN_SECONDS timer
volatile float fall_angle_value = 0;   // angle at the moment fallen became 1
volatile float fall_gyro = 0;          // gyro_rate at that moment
volatile int fall_motor_output = 0;    // motor_output at that moment
volatile uint32_t fall_ms = 0;         // time of the fall in ms since RUN_START
uint32_t run_start_ms = 0;             // HAL_GetTick() when the run started
volatile int pid_updated = 0;    // 1 = the PID ran in the last tick (0 = fallen or dead band)

// One consistent copy of the values for the 50 Hz print (made in the interrupt, printed in main)
volatile uint32_t snap_ms = 0;
volatile float snap_angle = 0;
volatile float snap_acc_angle = 0;
volatile float snap_gyro = 0;
volatile float snap_error = 0;
volatile float snap_p = 0;
volatile float snap_i = 0;
volatile float snap_d = 0;
volatile int snap_output = 0;

// Serial command receiver (filled by the UART interrupt, parsed in main)
uint8_t rx_byte = 0;                 // the byte that is being received
char rx_line[48];                    // the line that is being built
volatile int rx_len = 0;             // number of characters in rx_line
volatile int cmd_ready = 0;          // 1 = a complete line is waiting for main() to parse it
volatile int rx_bad = 0;             // 1 = the line being built is damaged (too long or UART error): throw it away
volatile int rx_bad_report = 0;      // 1 = main() must send "ERR rx"
int tick_count = 0;              // counts the 200 Hz interrupts
int sat_count = 0;               // ticks in a row with |motor_output| >= SAT_OUTPUT
float sat_start_angle = 0;       // |angle| when the current run of strong output started
#if MAX_RUN_SECONDS > 0
int run_ticks = 0;               // ticks since the start (for MAX_RUN_SECONDS)
#endif
volatile int display_flag = 0;   // set to 1 by the interrupt every 100 ms

#if LOG_MODE
float log_angle[LOG_SIZE];       // circular buffer: angle (degrees)
float log_gyro[LOG_SIZE];        // circular buffer: gyro_rate (degrees/second)
int log_motor[LOG_SIZE];         // circular buffer: motor_output sent to the motors
int log_index = 0;               // where the next sample is written (wraps around)
int log_count = 0;               // number of valid samples (stops at LOG_SIZE)
volatile int log_running = 1;    // 1 = recording, 0 = stopped after a fall
volatile int dump_ready = 0;     // 1 = main() must print the buffer once
#endif

float acc_raw[3];                // accelerometer in g, offset NOT removed
float gyro_raw[3];               // gyroscope in degrees per second, offset NOT removed
volatile int gyro_errors = 0;    // number of failed gyro reads (old values were kept)
volatile int acc_errors = 0;     // number of failed accelerometer reads (old values were kept)

volatile uint32_t isr_max_cycles = 0;   // longest interrupt time so far (CPU cycles)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */
void send_text(const char *text);       // defined further down, also used by calibrate_new()

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ================= GYROSCOPE (SPI, same as Lab 8) =================

// Read one register from the gyroscope
uint8_t gyro_read(uint8_t address)
{
  uint8_t command = address | 0x80;   // bit 7 = 1 means read
  uint8_t value = 0;

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);   // CS low
  HAL_SPI_Transmit(&hspi1, &command, 1, 1000);            // send register address
  HAL_SPI_Receive(&hspi1, &value, 1, 1000);               // read the value
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);     // CS high

  return value;
}

// Write one register on the gyroscope
void gyro_write(uint8_t address, uint8_t value)
{
  uint8_t data[2];
  data[0] = address;   // bit 7 = 0 means write
  data[1] = value;

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);   // CS low
  HAL_SPI_Transmit(&hspi1, data, 2, 1000);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);     // CS high
}

// Power on the gyroscope and enable X, Y, Z
// 0x4F = output rate 200 Hz (bits 7-6 = 01), power on, X Y Z enabled
void gyro_init(void)
{
  gyro_write(GYRO_CTRL_REG1, 0x4F);
}

// Read all 3 gyro axes in ONE SPI transfer (6 bytes), result in degrees per second.
// Command byte: bit 7 = 1 (read), bit 6 = 1 (address goes up by itself), address 0x28.
// Chip select stays low for the whole transfer.
void gyro_read_all(void)
{
  uint8_t command = GYRO_OUT_X_L | 0x80 | 0x40;
  uint8_t data[6] = {0, 0, 0, 0, 0, 0};
  HAL_StatusTypeDef status_tx;           // result of the SPI send
  HAL_StatusTypeDef status_rx;           // result of the SPI receive

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);   // CS low
  status_tx = HAL_SPI_Transmit(&hspi1, &command, 1, 1000);   // send start address
  status_rx = HAL_SPI_Receive(&hspi1, data, 6, 1000);        // read XL XH YL YH ZL ZH
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);     // CS high (always, also after an error)

  // If a transfer failed, do not use the data: keep the old gyro_raw and count the error
  if (status_tx != HAL_OK || status_rx != HAL_OK)
  {
    gyro_errors = gyro_errors + 1;
    return;
  }

  // Join low and high bytes into signed numbers, then convert to dps
  gyro_raw[0] = (int16_t)((data[1] << 8) | data[0]) * GYRO_SCALE;   // X
  gyro_raw[1] = (int16_t)((data[3] << 8) | data[2]) * GYRO_SCALE;   // Y
  gyro_raw[2] = (int16_t)((data[5] << 8) | data[4]) * GYRO_SCALE;   // Z
}

// ================= ACCELEROMETER (I2C, same as Lab 9) =================

// Wake up the accelerometer: 200 Hz, X/Y/Z on, normal mode, +/-2 g
void LSM_Init(void)
{
  uint8_t value;

  value = 0x67;
  HAL_I2C_Mem_Write(&hi2c1, LSM_WRITE_ADDR, LSM_CTRL_REG1, 1, &value, 1, 100);

  value = 0x00;
  HAL_I2C_Mem_Write(&hi2c1, LSM_WRITE_ADDR, LSM_CTRL_REG4, 1, &value, 1, 100);
}

// Read all 3 accelerometer axes in ONE I2C transfer (6 bytes), result in g.
// Register 0x28 with bit 7 set (0x80) makes the address go up by itself.
// (10-bit data sits in the top of the 16 bits, so shift right by 6)
void LSM_read_all(void)
{
  uint8_t data[6] = {0, 0, 0, 0, 0, 0};
  int16_t raw_x, raw_y, raw_z;

  // If the read failed, do not use the data: keep the old acc_raw and count the error
  if (HAL_I2C_Mem_Read(&hi2c1, LSM_READ_ADDR, LSM_OUT_X_L | 0x80, 1, data, 6, 100) != HAL_OK)
  {
    acc_errors = acc_errors + 1;
    return;
  }

  raw_x = (int16_t)((data[1] << 8) | data[0]);
  raw_y = (int16_t)((data[3] << 8) | data[2]);
  raw_z = (int16_t)((data[5] << 8) | data[4]);

  acc_raw[0] = (raw_x >> 6) * ACC_SCALE / 1000.0f;
  acc_raw[1] = (raw_y >> 6) * ACC_SCALE / 1000.0f;
  acc_raw[2] = (raw_z >> 6) * ACC_SCALE / 1000.0f;
}

// ================= SENSOR READING =================

// Read all 3 axes of both sensors and remove their offsets
void read_sensors(void)
{
  LSM_read_all();                        // fills acc_raw
  gyro_read_all();                       // fills gyro_raw

  // Accelerometer: X, Y, Z in g
  acc[0] = acc_raw[0] - acc_offset[0];
  acc[1] = acc_raw[1] - acc_offset[1];
  acc[2] = acc_raw[2] - acc_offset[2];

  // Gyroscope: X, Y, Z in degrees per second
  gyro[0] = gyro_raw[0] - gyro_offset[0];
  gyro[1] = gyro_raw[1] - gyro_offset[1];
  gyro[2] = gyro_raw[2] - gyro_offset[2];
}

// CAL_MODE 1 (old way): called ONCE before the while loop with the robot held upright and still.
// Averages 20 readings of each sensor. These averages are the "zero" values.
void calibrate_old(void)
{
  float acc_sum_x = 0;
  float acc_sum_y = 0;
  float acc_sum_z = 0;
  float gyro_sum_x = 0;
  float gyro_sum_y = 0;
  float gyro_sum_z = 0;
  int n;

  // Add up 20 readings
  for (n = 0; n < CALIB_SAMPLES; n++)
  {
    LSM_read_all();                      // fills acc_raw
    gyro_read_all();                     // fills gyro_raw

    acc_sum_x += acc_raw[0];
    acc_sum_y += acc_raw[1];
    acc_sum_z += acc_raw[2];

    gyro_sum_x += gyro_raw[0];
    gyro_sum_y += gyro_raw[1];
    gyro_sum_z += gyro_raw[2];

    HAL_Delay(10);
  }

  // Divide by 20 to get the average
  acc_offset[0] = acc_sum_x / CALIB_SAMPLES;
  acc_offset[1] = acc_sum_y / CALIB_SAMPLES;
  acc_offset[2] = acc_sum_z / CALIB_SAMPLES;

  gyro_offset[0] = gyro_sum_x / CALIB_SAMPLES;
  gyro_offset[1] = gyro_sum_y / CALIB_SAMPLES;
  gyro_offset[2] = gyro_sum_z / CALIB_SAMPLES;

  // Z must keep gravity (1 g), so take it out of the offset.
  // If Z is negative (board upside down) we add 1 g back instead.
  if (acc_offset[2] > 0)
  {
    acc_offset[2] = acc_offset[2] - 1.0f;
  }
  else
  {
    acc_offset[2] = acc_offset[2] + 1.0f;
  }
}

// CAL_MODE 2: gyro offset = mean of 400 readings over about 2.6 s, with the standard deviation of each axis.
// If the tilt axis moved (std above CAL_STD_LIMIT) it is repeated, at most CAL_MAX_TRIES times.
// The accelerometer gets NO offsets, so acc_angle is the absolute tilt of the sensor.
// start_acc_angle = mean tilt during the calibration (the filter starts there).
void calibrate_new(void)
{
  float gyro_sum[3];
  float gyro_sum_sq[3];
  float angle_sum;
  float mean;
  float variance;
  int try_number;
  int n;
  int axis;

  for (try_number = 1; try_number <= CAL_MAX_TRIES; try_number++)
  {
    for (axis = 0; axis < 3; axis++)
    {
      gyro_sum[axis] = 0;
      gyro_sum_sq[axis] = 0;
    }
    angle_sum = 0;

    for (n = 0; n < CAL_SAMPLES; n++)
    {
      LSM_read_all();                    // fills acc_raw
      gyro_read_all();                   // fills gyro_raw

      for (axis = 0; axis < 3; axis++)
      {
        gyro_sum[axis] += gyro_raw[axis];
        gyro_sum_sq[axis] += gyro_raw[axis] * gyro_raw[axis];
      }
      // same formula as update_angle(), without offsets
      angle_sum += atan2f(ACC_SIGN * acc_raw[ACC_AXIS], fabsf(acc_raw[2])) * RAD_TO_DEG;

      HAL_Delay(CAL_DELAY_MS);
    }

    for (axis = 0; axis < 3; axis++)
    {
      mean = gyro_sum[axis] / CAL_SAMPLES;
      variance = gyro_sum_sq[axis] / CAL_SAMPLES - mean * mean;
      if (variance < 0)
      {
        variance = 0;                    // tiny rounding error
      }
      gyro_offset[axis] = mean;
      gyro_std[axis] = sqrtf(variance);
    }
    start_acc_angle = angle_sum / CAL_SAMPLES;

    if (gyro_std[GYRO_AXIS] <= CAL_STD_LIMIT)
    {
      break;                             // the robot was still: done
    }
    if (try_number < CAL_MAX_TRIES)
    {
#if PRINT_MODE == 3
      char msg[24];

      sprintf(msg, "CAL_RETRY,%d\r\n", try_number);
      send_text(msg);
#endif
    }
  }

  acc_offset[0] = 0;                     // no accelerometer offsets
  acc_offset[1] = 0;
  acc_offset[2] = 0;
}

// Called ONCE before the while loop with the robot held still.
void calibrate(void)
{
#if CAL_MODE == 2
  calibrate_new();
#else
  calibrate_old();
#endif
}

// Make the angle from the accelerometer, the gyro rate, and the filtered angle
void update_angle(void)
{
  float tilt_axis = ACC_SIGN * acc[ACC_AXIS];   // gravity along the tilt direction
  float z_axis = fabsf(acc[2]);                 // always positive, works upside down

  // Tilt angle from the accelerometer in degrees
  acc_angle = atan2f(tilt_axis, z_axis) * RAD_TO_DEG;

  // Angular rate from the gyroscope (degrees per second)
  gyro_rate = GYRO_SIGN * gyro[GYRO_AXIS];

  // Complementary filter: mostly gyro (short term), a little accelerometer (long term)
  float alpha = filter_alpha;                   // read the variable once (main() may change it)
  angle = alpha * (angle + gyro_rate * DT) + (1.0f - alpha) * acc_angle;
}

// Print one line.
// PRINT_MODE 1: acc_angle,gyro_rate,angle    PRINT_MODE 2: angle,motor_output,error
// PRINT_MODE 3: D,ms,angle,acc_angle,gyro_rate,error,p,i,d,output   (for tuner.py)
void print_data(void)
{
  char msg[96];

#if PRINT_MODE == 1
  sprintf(msg, "%.2f,%.2f,%.2f\r\n", acc_angle, gyro_rate, angle);
#elif PRINT_MODE == 2
  sprintf(msg, "%.2f,%d,%.2f\r\n", angle, motor_output, pid_error);
#else
  sprintf(msg, "D,%lu,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%d\r\n",
          (unsigned long)snap_ms, snap_angle, snap_acc_angle, snap_gyro, snap_error,
          snap_p, snap_i, snap_d, snap_output);
#endif

  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
}

// ================= PID CONTROLLER =================

// Set the gains from the macros and clear the memory of the controller
void PIDController_Init(PIDController * controller)
{
  controller->sampling_time = DT;
  controller->kp = kp;                   // gains come from the variables (the macros are only their start values)
  controller->ki = ki;
  controller->kd = kd;

  controller->proportional = 0;
  controller->integral = 0;
  controller->derivative = 0;
  controller->prev_error = 0;
  controller->motor_output = 0;
}

// One PID step. The result is saved in controller->motor_output.
// error = setpoint - imu_reading (imu_reading is the filtered angle)
void PIDController_Update(PIDController * controller, float setpoint, float imu_reading)
{
  float error;

  error = setpoint - imu_reading;

  // P term
  controller->proportional = controller->kp * error;

  // I term (only in PI and PID mode)
  if (controller_mode == 1 || controller_mode == 3)
  {
    controller->integral = controller->integral + controller->ki * error * controller->sampling_time;

    // Anti-windup: do not let the I term grow too big
    if (controller->integral > INTEGRAL_LIMIT)
    {
      controller->integral = INTEGRAL_LIMIT;
    }
    if (controller->integral < -INTEGRAL_LIMIT)
    {
      controller->integral = -INTEGRAL_LIMIT;
    }
  }
  else
  {
    controller->integral = 0;
  }

  // D term (only in PD and PID mode).
  // The error changes at the opposite speed of the angle, so d(error)/dt = -gyro_rate.
  // The gyro rate is smoother than subtracting two errors (error - prev_error).
  if (controller_mode == 2 || controller_mode == 3)
  {
    controller->derivative = controller->kd * (-gyro_rate);
  }
  else
  {
    controller->derivative = 0;
  }

  controller->prev_error = error;        // remember the error

  // Add the three terms
  controller->motor_output = controller->proportional + controller->integral + controller->derivative;

  // Clamp the output
  if (controller->motor_output > OUTPUT_LIMIT)
  {
    controller->motor_output = OUTPUT_LIMIT;
  }
  if (controller->motor_output < -OUTPUT_LIMIT)
  {
    controller->motor_output = -OUTPUT_LIMIT;
  }
}

// ================= MOTORS =================

// Right motor: PC0 (D8) and PC1 (D12) = direction, TIM3 CH1 (PC6, D10) = speed
// speed > 0 = forward, speed < 0 = backward, 0 = stop
void set_motor_right(int speed)
{
  int pwm;

  speed = speed * MOTOR_SIGN_RIGHT;      // flip this wheel if needed

  if (speed > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);     // D8 high
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);   // D12 low
    pwm = speed + min_pwm;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);   // D8 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);     // D12 high
    pwm = -speed + min_pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);   // both low = stop
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
    pwm = 0;
  }

  if (pwm > MAX_PWM)
  {
    pwm = MAX_PWM;
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
}

// Left motor: PC2 (D7) and PC3 (D6) = direction, TIM3 CH2 (PC7, D9) = speed
void set_motor_left(int speed)
{
  int pwm;

  speed = speed * MOTOR_SIGN_LEFT;       // flip this wheel if needed

  if (speed > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);     // D7 high
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);   // D6 low
    pwm = speed + min_pwm;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);   // D7 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);     // D6 high
    pwm = -speed + min_pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);   // both low = stop
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
    pwm = 0;
  }

  if (pwm > MAX_PWM)
  {
    pwm = MAX_PWM;
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
}

// Drive both motors. Sign of output = direction, size = speed.
void set_motors(int output)
{
  set_motor_right(output);
  set_motor_left(output);
}

// Raw drive of one wheel (command "pwm L R"): pwm -600..600 goes straight to the timer, NO MIN_PWM.
// Positive = forward. The MOTOR_SIGN directions are kept.
void set_motor_right_raw(int pwm)
{
  pwm = pwm * MOTOR_SIGN_RIGHT;
  if (pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);
    pwm = -pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
}

void set_motor_left_raw(int pwm)
{
  pwm = pwm * MOTOR_SIGN_LEFT;
  if (pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);
    pwm = -pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
}

// Motor wiring test: each motor forward 2 s, backward 2 s, then stop
void test_motors(void)
{
  set_motor_right(TEST_PWM);             // right forward
  HAL_Delay(2000);
  set_motor_right(-TEST_PWM);            // right backward
  HAL_Delay(2000);
  set_motor_right(0);                    // right stop

  set_motor_left(TEST_PWM);              // left forward
  HAL_Delay(2000);
  set_motor_left(-TEST_PWM);             // left backward
  HAL_Delay(2000);
  set_motor_left(0);                     // left stop
}

// ================= FALL, SERIAL OUTPUT AND COMMANDS =================

// Send a text string over the serial port (called from main only, never from the interrupt)
void send_text(const char *text)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)text, strlen(text), 100);
}

// Stop the robot and remember why. Only the FIRST reason is kept.
// reason: 1 = angle too big, 2 = saturation rule, 3 = kill command, 4 = MAX_RUN_SECONDS timer
void set_fallen(int reason)
{
  if (fallen == 0)
  {
    fall_reason = reason;
    fall_angle_value = angle;
    fall_gyro = gyro_rate;
    fall_motor_output = motor_output;
    fall_ms = HAL_GetTick() - run_start_ms;
    fallen = 1;
  }
}

// Send the CFG line: all settings in one line
void print_cfg(void)
{
  char msg[192];

  sprintf(msg, "CFG,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%.4f,%d,%.0f,%.0f,%.1f,%.1f,%d,%d,%d,%d\r\n",
          controller_mode, kp, ki, kd, setpoint, angle_deadband, min_pwm, filter_alpha, DT,
          RAMP_STEP, OUTPUT_LIMIT, INTEGRAL_LIMIT, FALL_ANGLE, RESUME_ANGLE,
          SAT_OUTPUT, SAT_TICKS, MOTOR_SIGN_RIGHT, MOTOR_SIGN_LEFT);
  send_text(msg);
}

// Answer a good command: "OK name=value" and the event line "EV,ms,name=value"
void reply_ok(const char *name, const char *value_text)
{
  char msg[64];

  sprintf(msg, "OK %s=%s\r\n", name, value_text);
  send_text(msg);
  sprintf(msg, "EV,%lu,%s=%s\r\n", (unsigned long)(HAL_GetTick() - run_start_ms), name, value_text);
  send_text(msg);
}

// Answer a bad command: "ERR range name", "ERR value name" or "ERR cmd"
void reply_err(const char *what, const char *name)
{
  char msg[48];

  sprintf(msg, "ERR %s %s\r\n", what, name);
  send_text(msg);
}

// Read the number after the "=" of a command. Returns 1 if the whole text is a number, else 0.
int read_number(const char *text, float *value)
{
  char *end;

  *value = (float)strtod(text, &end);
  if (end == text || *end != '\0')
  {
    return 0;                            // nothing read, or extra characters after the number
  }
  return 1;
}

// Handle one command line (called from the main loop). Lowercase only. Commands:
//   kp=  ki=  kd=  sp=  mode=  db=  minpwm=  alpha=   get   kill   ping
void handle_command(const char *line)
{
  char value_text[24];
  float value;
  const char *name;                      // name of the setting
  const char *number;                    // text after the "="
  float low;                             // allowed range
  float high;
  int id;                                // 1 kp, 2 ki, 3 kd, 4 sp, 5 mode, 6 db, 7 minpwm, 8 alpha

  if (strcmp(line, "ping") == 0)
  {
    send_text("PONG\r\n");
    return;
  }
  if (strcmp(line, "get") == 0)
  {
    print_cfg();
    return;
  }
  if (strcmp(line, "kill") == 0)
  {
    killed = 1;                          // never resume
    set_fallen(3);                       // the interrupt turns the motors off in the next tick
    send_text("OK kill\r\n");
    return;
  }

  if (strcmp(line, "manual") == 0)
  {
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    manual_output = 0;
    manual_ticks = 0;
    manual_raw = 0;
    control_mode = 1;                    // the interrupt keeps the motors at 0 until fwd / back
    send_text("OK ctl=manual\r\n");
    return;
  }
  if (strcmp(line, "balance") == 0)
  {
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    manual_output = 0;
    manual_ticks = 0;
    pid.integral = 0;
    motor_output = 0;
    sat_count = 0;
    control_mode = 0;
    send_text("OK ctl=balance\r\n");
    return;
  }
  if (strcmp(line, "stop") == 0)         // accepted in every mode
  {
    manual_output = 0;
    manual_ticks = 0;
    manual_raw = 0;
    set_motors(0);
    send_text("OK stop\r\n");
    return;
  }
  if (strncmp(line, "pwm ", 4) == 0)     // raw PWM per wheel, MANUAL mode only
  {
    int left;
    int right;
    char msg[32];

    if (control_mode != 1)
    {
      send_text("ERR not manual\r\n");
      return;
    }
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    if (sscanf(line + 4, "%d %d", &left, &right) != 2)
    {
      reply_err("value", "pwm");
      return;
    }
    if (left < -MANUAL_MAX_RAW_PWM || left > MANUAL_MAX_RAW_PWM || right < -MANUAL_MAX_RAW_PWM || right > MANUAL_MAX_RAW_PWM)
    {
      reply_err("range", "pwm");
      return;
    }
    manual_pwm_left = left;
    manual_pwm_right = right;
    manual_raw = 1;
    manual_ticks = MANUAL_TIMEOUT_TICKS;
    sprintf(msg, "OK pwm %d %d\r\n", left, right);
    send_text(msg);
    return;
  }
  if (strncmp(line, "fwd ", 4) == 0 || strncmp(line, "back ", 5) == 0)
  {
    int forward = (line[0] == 'f');      // 1 = fwd, 0 = back
    int percent;
    char msg[24];

    if (control_mode != 1)
    {
      send_text("ERR not manual\r\n");
      return;
    }
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    if (read_number(line + (forward ? 4 : 5), &value) == 0)
    {
      reply_err("value", forward ? "fwd" : "back");
      return;
    }
    percent = (int)value;
    if (percent < 0)
    {
      percent = 0;
    }
    if (percent > MANUAL_MAX_PCT)
    {
      percent = MANUAL_MAX_PCT;
    }
    // set_motor_* adds min_pwm itself, so only the part above it is scaled here
    manual_output = percent * (MAX_PWM - min_pwm) / 100;
    if (forward == 0)
    {
      manual_output = -manual_output;
    }
    manual_raw = 0;
    manual_ticks = MANUAL_TIMEOUT_TICKS;
    sprintf(msg, "OK %s %d\r\n", forward ? "fwd" : "back", percent);
    send_text(msg);
    return;
  }

  // Find which setting it is
  if (strncmp(line, "kp=", 3) == 0)          { id = 1; name = "kp";     number = line + 3; low = 0;     high = 300;    }
  else if (strncmp(line, "ki=", 3) == 0)     { id = 2; name = "ki";     number = line + 3; low = 0;     high = 100;    }
  else if (strncmp(line, "kd=", 3) == 0)     { id = 3; name = "kd";     number = line + 3; low = 0;     high = 10;     }
  else if (strncmp(line, "sp=", 3) == 0)     { id = 4; name = "sp";     number = line + 3; low = -8;    high = 8;      }
  else if (strncmp(line, "mode=", 5) == 0)   { id = 5; name = "mode";   number = line + 5; low = 1;     high = 3;      }
  else if (strncmp(line, "db=", 3) == 0)     { id = 6; name = "db";     number = line + 3; low = 0;     high = 2;      }
  else if (strncmp(line, "minpwm=", 7) == 0) { id = 7; name = "minpwm"; number = line + 7; low = 0;     high = 400;    }
  else if (strncmp(line, "alpha=", 6) == 0)  { id = 8; name = "alpha";  number = line + 6; low = 0.9f;  high = 0.9999f; }
  else
  {
    send_text("ERR unknown\r\n");
    return;
  }

  if (read_number(number, &value) == 0)
  {
    reply_err("value", name);
    return;
  }
  if (value < low || value > high)
  {
    reply_err("range", name);
    return;
  }

  // Write ONE variable (the PID copy is needed for the gains), then forget the integral
  if (id == 1)      { kp = value; pid.kp = value; sprintf(value_text, "%.3f", value); }
  else if (id == 2) { ki = value; pid.ki = value; sprintf(value_text, "%.3f", value); }
  else if (id == 3) { kd = value; pid.kd = value; sprintf(value_text, "%.3f", value); }
  else if (id == 4) { setpoint = value;           sprintf(value_text, "%.3f", value); }
  else if (id == 5) { controller_mode = (int)(value + 0.5f); sprintf(value_text, "%d", controller_mode); }
  else if (id == 6) { angle_deadband = value;     sprintf(value_text, "%.3f", value); }
  else if (id == 7) { min_pwm = (int)(value + 0.5f); sprintf(value_text, "%d", min_pwm); }
  else              { filter_alpha = value;       sprintf(value_text, "%.4f", value); }

  pid.integral = 0;
  reply_ok(name, value_text);
}

// UART receive interrupt: one byte arrived. Build the line, set cmd_ready on '\n'.
// Only a few simple steps here, the parsing is done in main().
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (cmd_ready == 0)                  // while main() has not parsed the last line, new bytes are dropped
    {
      if (rx_byte == '\n')
      {
        if (rx_bad == 1)
        {
          rx_bad = 0;                    // damaged line: throw it away
          rx_len = 0;
          rx_bad_report = 1;
        }
        else if (rx_len > 0)
        {
          rx_line[rx_len] = 0;           // end of the text
          cmd_ready = 1;
        }
      }
      else if (rx_byte != '\r')
      {
        if (rx_len < 47)
        {
          rx_line[rx_len] = (char)rx_byte;
          rx_len = rx_len + 1;
        }
        else
        {
          rx_bad = 1;                    // line too long: discard it at the '\n'
        }
      }
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   // listen for the next byte
  }
}

// UART error (for example overrun: a byte was lost because the TIM6 interrupt was running).
// The line that is being built may be damaged, so mark it bad. Then listen again.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    rx_bad = 1;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  // Chip select of the gyro must start high (not selected)
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);

#if PRINT_MODE == 3
  send_text("BOOT,1\r\n");               // tells tuner.py that the board was reset
#endif

  // Start listening for commands (USART1 interrupt, lower priority than SysTick and TIM6)
  // Priorities (set here so a CubeMX regenerate cannot undo them): SysTick 0 > USART1 1 > TIM6 2.
  // The UART has no receive FIFO, so it must be able to interrupt the 0.9 ms TIM6 interrupt.
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0);
  HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  HAL_Delay(7000);                       // 7 s: open the terminal, place the robot at the balance point and let go

  gyro_init();                           // power on the gyroscope
  LSM_Init();                            // power on the accelerometer
  HAL_Delay(200);

#if CHECK_IDS
  char msg[64];
  // Check both sensors answer: gyro should be 0xD3, accelerometer 0x33
  uint8_t acc_id = 0;
  HAL_I2C_Mem_Read(&hi2c1, LSM_READ_ADDR, LSM_WHO_AM_I, 1, &acc_id, 1, 100);
  sprintf(msg, "Gyro ID = 0x%02X, Accel ID = 0x%02X\r\n", gyro_read(GYRO_WHO_AM_I), acc_id);
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
#endif

  calibrate();                           // robot upright and still!
#if CAL_MODE == 2
  angle = start_acc_angle;               // the filter starts at the measured tilt (not 0)
#endif

  PIDController_Init(&pid);              // set up the controller (gains from the macros)

  // Start the PWM on both motors (duty is 0 so the motors stay off)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  set_motors(0);

#if TEST_MOTORS
  // Only test the motors, then wait here forever. The timer is NOT started.
  test_motors();
  while (1)
  {
  }
#endif

#if TIMING_TEST
  int timing_count = 0;                  // counts the 100 ms prints
  char timing_msg[40];                   // text buffer for the timing line

  // Turn on the DWT cycle counter (counts CPU cycles, 48 cycles = 1 microsecond)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

#if PRINT_MODE == 3
  // Tell tuner.py how this run starts: time, calibration, start state, all settings
  {
    char msg[160];

    run_start_ms = HAL_GetTick();
    sprintf(msg, "RUN_START,%lu\r\n", (unsigned long)run_start_ms);
    send_text(msg);

    // old fields first, then gyro_std_x, gyro_std_y, gyro_std_z, start_acc_angle, cal_mode
    sprintf(msg, "CAL,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d\r\n",
            acc_offset[0], acc_offset[1], acc_offset[2], gyro_offset[0], gyro_offset[1], gyro_offset[2],
            gyro_std[0], gyro_std[1], gyro_std[2], start_acc_angle, CAL_MODE);
    send_text(msg);

    // One reading right after calibration = the start state.
    // The filter output "angle" is put back to its start value afterwards (0, or the measured tilt in CAL_MODE 2).
    read_sensors();
    update_angle();
    sprintf(msg, "INIT,%.2f,%.2f,%.2f\r\n", acc_angle, angle, gyro_rate);
    send_text(msg);
#if CAL_MODE == 2
    angle = start_acc_angle;
#else
    angle = 0;
#endif

    print_cfg();
    send_text("DATA_START\r\n");
  }
#else
  run_start_ms = HAL_GetTick();
#endif

#if PRINT_MODE == 3
  uint32_t last_hb_ms = 0;               // time of the last heartbeat line
#endif

  rx_len = 0;                            // forget any characters received during the start delay
  cmd_ready = 0;
  rx_bad = 0;

  // Start the 200 Hz timer interrupt only after calibration is finished
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if PRINT_MODE == 3
    // Heartbeat once per second: the dashboard uses it to see that the robot is alive
    if (HAL_GetTick() - last_hb_ms >= 1000)
    {
      char hb[48];

      last_hb_ms = HAL_GetTick();
      sprintf(hb, "HB,%lu,%d,%d\r\n", (unsigned long)last_hb_ms, control_mode, fallen);
      send_text(hb);
    }
#endif

    // A complete command line arrived: copy it, free the receiver, then handle it
    if (cmd_ready == 1)
    {
      char cmd[48];

      strcpy(cmd, rx_line);
      rx_len = 0;
      cmd_ready = 0;
      handle_command(cmd);
    }
    if (rx_bad_report == 1)
    {
      rx_bad_report = 0;
      send_text("ERR rx\r\n");
    }

#if LOG_MODE
    // After a fall: print the whole buffer once, oldest sample first
    if (dump_ready == 1)
    {
      char log_msg[96];                  // text buffer for one CSV line
      int start = 0;                     // index of the oldest sample
      int i;
      int k;

      if (log_count >= LOG_SIZE)
      {
        start = log_index;               // buffer is full: the oldest sample is the next one to be overwritten
      }

#if PRINT_MODE == 3
      // What happened: time, reason, angle, gyro, output and the direction (F = forward, B = backward)
      sprintf(log_msg, "FALL,%lu,%d,%.2f,%.2f,%d,%c\r\n", (unsigned long)fall_ms, fall_reason,
              fall_angle_value, fall_gyro, fall_motor_output, (fall_angle_value - setpoint >= 0) ? 'F' : 'B');
      HAL_UART_Transmit(&huart1, (uint8_t *)log_msg, strlen(log_msg), 100);
#endif

      // Header: how many sensor reads failed during the whole run
      sprintf(log_msg, "ERRORS,%d,%d\r\n", gyro_errors, acc_errors);
      HAL_UART_Transmit(&huart1, (uint8_t *)log_msg, strlen(log_msg), 100);

      HAL_UART_Transmit(&huart1, (uint8_t *)"LOG_START\r\n", 11, 100);
      for (i = 0; i < log_count; i++)
      {
        k = (start + i) % LOG_SIZE;
        sprintf(log_msg, "%d,%.2f,%.2f,%d\r\n", i, log_angle[k], log_gyro[k], log_motor[k]);
        HAL_UART_Transmit(&huart1, (uint8_t *)log_msg, strlen(log_msg), 100);
      }
      HAL_UART_Transmit(&huart1, (uint8_t *)"LOG_END\r\n", 9, 100);

      dump_ready = 0;                    // print only once, then do nothing until RESET
    }
    if (log_running == 0)
    {
      display_flag = 0;                  // stopped after a fall: no more normal printing
    }
#endif

    // The control loop runs in the timer interrupt. Here we only print at 10 Hz.
    if (display_flag == 1)
    {
      display_flag = 0;
#if TIMING_TEST
      // Once per second show the longest interrupt time in microseconds
      timing_count = timing_count + 1;
      if (timing_count >= 200 / DISPLAY_TICKS)
      {
        timing_count = 0;
        sprintf(timing_msg, "ISR max us = %lu\r\n", (unsigned long)(isr_max_cycles / (SystemCoreClock / 1000000)));
        HAL_UART_Transmit(&huart1, (uint8_t *)timing_msg, strlen(timing_msg), 100);
        isr_max_cycles = 0;
      }
#else
      print_data();
#endif
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 47;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 4999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USB Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_PCD_Init(void)
{

  /* USER CODE BEGIN USB_Init 0 */

  /* USER CODE END USB_Init 0 */

  /* USER CODE BEGIN USB_Init 1 */

  /* USER CODE END USB_Init 1 */
  hpcd_USB_FS.Instance = USB;
  hpcd_USB_FS.Init.dev_endpoints = 8;
  hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_Init 2 */

  /* USER CODE END USB_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 PC2 PC3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// Timer interrupt, called 200 times per second (TIM6).
// It reads the sensors, estimates the angle, runs the PID and drives the motors.
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  int target_output;                     // wanted motor output before the ramp

  if (htim->Instance == TIM6)
  {
#if TIMING_TEST
    uint32_t start_cycles = DWT->CYCCNT;   // time at the start of the interrupt body
#endif

    read_sensors();                      // read gyro and accelerometer
    update_angle();                      // complementary filter gives "angle"

    if (control_mode == 1)
    {
      // MANUAL: no fall / saturation safety, no PID. Drive the last command until it expires.
      pid_error = setpoint - angle;
      pid_updated = 0;
      if (killed == 0 && manual_ticks > 0)
      {
        if (manual_raw == 1)
        {
          motor_output = (manual_pwm_left + manual_pwm_right) / 2;   // for the telemetry
          set_motor_left_raw(manual_pwm_left);
          set_motor_right_raw(manual_pwm_right);
        }
        else
        {
          motor_output = manual_output;
          set_motors(manual_output);
        }
        manual_ticks = manual_ticks - 1;
      }
      else
      {
        motor_output = 0;
        set_motors(0);
      }
    }
    else
    {
      // Safety: stop if the robot is too far over, start again when it is back near upright
      if (fallen == 0)
      {
        if (fabsf(angle - setpoint) > FALL_ANGLE)
        {
          set_fallen(1);
        }
      }
      else
      {
#if LOG_MODE == 0
        // With the recorder on, the robot stays stopped after a fall until RESET
        if (fabsf(angle - setpoint) < RESUME_ANGLE && killed == 0)
        {
          fallen = 0;
        }
#endif
      }

      // Second safety rule: output at or above SAT_OUTPUT for SAT_TICKS ticks in a row
      // while |angle| is still growing means the robot cannot catch itself, so treat it as fallen
      if (abs(motor_output) >= SAT_OUTPUT)
      {
        if (sat_count == 0)
        {
          sat_start_angle = fabsf(angle - setpoint);  // remember |angle - setpoint| where the strong output started
        }
        sat_count = sat_count + 1;
        if (sat_count >= SAT_TICKS)
        {
          if (fabsf(angle - setpoint) > sat_start_angle)
          {
            set_fallen(2);                 // |angle| is bigger than 0.5 s ago: it is still falling
          }
          sat_count = 0;                   // otherwise start a new 0.5 s window
        }
      }
      else
      {
        sat_count = 0;                     // output dropped below the limit: start again
      }

#if MAX_RUN_SECONDS > 0
      // Test run timer: stop everything after MAX_RUN_SECONDS (200 ticks per second)
      if (run_ticks < MAX_RUN_SECONDS * 200)
      {
        run_ticks = run_ticks + 1;
      }
      else
      {
        set_fallen(4);
      }
#endif

      pid_error = setpoint - angle;

      if (fallen == 1)
      {
        pid.integral = 0;                  // forget the integral
        motor_output = 0;
        set_motors(0);                     // both PWM = 0
        pid_updated = 0;
      }
      else if (fabsf(angle - setpoint) < angle_deadband)
      {
        // Inside the dead band: motors off, no MIN_PWM, integral is NOT updated (frozen)
        motor_output = 0;
        set_motors(0);
        pid_updated = 0;
      }
      else
      {
        PIDController_Update(&pid, setpoint, angle);
        pid_updated = 1;

        // Tilt forward = angle positive = error negative = pid.motor_output negative.
        // We want the wheels to drive FORWARD (clockwise) then, so we turn the sign around.
        target_output = (int)(-pid.motor_output);

        // Ramp: the output may only move RAMP_STEP per tick, so it never jumps
        if (target_output > motor_output + RAMP_STEP)
        {
          motor_output = motor_output + RAMP_STEP;
        }
        else if (target_output < motor_output - RAMP_STEP)
        {
          motor_output = motor_output - RAMP_STEP;
        }
        else
        {
          motor_output = target_output;
        }

        set_motors(motor_output);
      }
    }

    // Every 20 ticks (100 ms) tell main() to print
    tick_count = tick_count + 1;
    if (tick_count >= DISPLAY_TICKS)
    {
      tick_count = 0;

      // Copy the values now, so the printed line is one consistent moment
      snap_ms = HAL_GetTick() - run_start_ms;
      snap_angle = angle;
      snap_acc_angle = acc_angle;
      snap_gyro = gyro_rate;
      snap_error = pid_error;
      if (pid_updated == 1)
      {
        snap_p = pid.proportional;
        snap_i = pid.integral;
        snap_d = pid.derivative;
      }
      else
      {
        snap_p = 0;                      // the PID did not run (fallen or dead band)
        snap_i = 0;
        snap_d = 0;
      }
      snap_output = motor_output;

      display_flag = 1;
    }

#if LOG_MODE
    // Black box: save one sample at the end of every tick
    if (log_running == 1)
    {
      log_angle[log_index] = angle;
      log_gyro[log_index] = gyro_rate;
      log_motor[log_index] = motor_output;

      log_index = log_index + 1;
      if (log_index >= LOG_SIZE)
      {
        log_index = 0;                   // wrap around, the oldest sample is overwritten
      }
      if (log_count < LOG_SIZE)
      {
        log_count = log_count + 1;
      }

      // The robot fell: stop recording and ask main() to print the buffer
      if (fallen == 1 && control_mode == 0)   // no dump in MANUAL mode
      {
        log_running = 0;
        dump_ready = 1;
      }
    }
#endif

#if TIMING_TEST
    // Save the longest interrupt time
    uint32_t used_cycles = DWT->CYCCNT - start_cycles;
    if (used_cycles > isr_max_cycles)
    {
      isr_max_cycles = used_cycles;
    }
#endif
  }
}

// UART1 interrupt (defined here so it survives CubeMX regeneration)
void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
