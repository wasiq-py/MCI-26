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
#define CALIB_SAMPLES    20        // number of readings averaged in calibrate()

// ---------- Which axis tilts the robot? (tested, see the comment block above) ----------
// 0 = X, 1 = Y, 2 = Z
#define ACC_AXIS         0         // accelerometer axis along the tilt direction (0 = X)
#define GYRO_AXIS        1         // gyro axis that rotates with the tilt (1 = Y)
#define ACC_SIGN         1.0f      // +1 or -1: turns the accelerometer angle around
#define GYRO_SIGN        -1.0f     // +1 or -1: turns the gyro rate around

// ---------- Output on the serial port ----------
#define PRINT_MODE       2         // 1 = acc_angle,gyro_rate,angle (Task 1)   2 = angle,motor_output,error (Task 2)
#define CHECK_IDS        0         // 1 = print the sensor IDs once at start (for checking), 0 = only numbers (for the plot)
#define DISPLAY_TICKS    20        // ticks between prints. 200 Hz / 20 = 10 Hz

// ---------- Controller settings (tuned on the robot) ----------
#define CONTROLLER_MODE  2         // 1 = PI, 2 = PD, 3 = PID  (P only is NOT allowed). KI is only used in mode 1 and 3
#define KP               100.0f    // proportional gain (output counts per degree)
#define KI               1.0f      // integral gain (output counts per degree per second)
#define KD               7.0f      // derivative gain (output counts per degree per second)
#define SETPOINT         0.0f      // wanted angle in degrees (0 = upright)
#define INTEGRAL_LIMIT   300.0f    // anti-windup: the I term is kept between +/- this value (output counts)
#define OUTPUT_LIMIT     1000.0f   // the PID output is kept between +/- this value (output counts, PWM goes 0 to 999)
#define ANGLE_DEADBAND   0.5f      // degrees around the setpoint where the motors stay off
#define RAMP_STEP        200       // the motor output can change at most this much per tick (output counts per 5 ms)

// ---------- Motor settings ----------
#define MOTOR_SIGN_RIGHT -1        // +1 or -1: turns the right wheel direction around
#define MOTOR_SIGN_LEFT  -1        // +1 or -1: turns the left wheel direction around
#define MIN_PWM          80        // dead zone: smallest PWM (0 to 999) that makes the motor move
#define MAX_PWM          999       // largest PWM = timer period (CCR goes 0 to 999)
#define TEST_MOTORS      0         // 1 = only test the motors (no PID, no timer). Wheels OFF the ground! 0 = normal
#define TEST_PWM         500       // PWM (0 to 999) used by the motor test

// ---------- Safety ----------
#define FALL_ANGLE       45.0f     // degrees. Above this angle the motors stop
#define RESUME_ANGLE     20.0f     // degrees. Below this angle the controller starts again

// ---------- Timing test ----------
#define TIMING_TEST      0         // 1 = measure the interrupt time and print the longest one (microseconds) every second. 0 = normal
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

float acc_angle = 0;     // tilt angle from the accelerometer (degrees)
float gyro_rate = 0;     // angular rate from the gyroscope (degrees/second)
volatile float angle = 0;  // final filtered angle (degrees), shared with the interrupt

PIDController pid;               // the controller
volatile int motor_output = 0;   // value sent to the motors (positive = forward)
volatile float pid_error = 0;    // error = setpoint - angle
int fallen = 0;                  // 1 = robot fell over, motors are off
int tick_count = 0;              // counts the 200 Hz interrupts
volatile int display_flag = 0;   // set to 1 by the interrupt every 100 ms

float acc_raw[3];                // accelerometer in g, offset NOT removed
float gyro_raw[3];               // gyroscope in degrees per second, offset NOT removed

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
  uint8_t data[6];

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);   // CS low
  HAL_SPI_Transmit(&hspi1, &command, 1, 1000);            // send start address
  HAL_SPI_Receive(&hspi1, data, 6, 1000);                 // read XL XH YL YH ZL ZH
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);     // CS high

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
  uint8_t data[6];
  int16_t raw_x, raw_y, raw_z;

  HAL_I2C_Mem_Read(&hi2c1, LSM_READ_ADDR, LSM_OUT_X_L | 0x80, 1, data, 6, 100);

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

// Called ONCE before the while loop with the robot held upright and still.
// Averages 20 readings of each sensor. These averages are the "zero" values.
void calibrate(void)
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
  angle = 0.98f * (angle + gyro_rate * DT) + 0.02f * acc_angle;
}

// Print one comma-separated line (no labels).
// PRINT_MODE 1: acc_angle,gyro_rate,angle    PRINT_MODE 2: angle,motor_output,error
void print_data(void)
{
  char msg[64];

#if PRINT_MODE == 1
  sprintf(msg, "%.2f,%.2f,%.2f\r\n", acc_angle, gyro_rate, angle);
#else
  sprintf(msg, "%.2f,%d,%.2f\r\n", angle, motor_output, pid_error);
#endif

  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
}

// ================= PID CONTROLLER =================

// Set the gains from the macros and clear the memory of the controller
void PIDController_Init(PIDController * controller)
{
  controller->sampling_time = DT;
  controller->kp = KP;
  controller->ki = KI;
  controller->kd = KD;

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
  if (CONTROLLER_MODE == 1 || CONTROLLER_MODE == 3)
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
  if (CONTROLLER_MODE == 2 || CONTROLLER_MODE == 3)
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
    pwm = speed + MIN_PWM;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);   // D8 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);     // D12 high
    pwm = -speed + MIN_PWM;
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
    pwm = speed + MIN_PWM;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);   // D7 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);     // D6 high
    pwm = -speed + MIN_PWM;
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

  HAL_Delay(2000);                       // time to open the terminal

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

  // Start the 200 Hz timer interrupt only after calibration is finished
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // The control loop runs in the timer interrupt. Here we only print at 10 Hz.
    if (display_flag == 1)
    {
      display_flag = 0;
#if TIMING_TEST
      // Every 10 prints (1 second) show the longest interrupt time in microseconds
      timing_count = timing_count + 1;
      if (timing_count >= 10)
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

    // Safety: stop if the robot is too far over, start again when it is back near upright
    if (fallen == 0)
    {
      if (fabsf(angle) > FALL_ANGLE)
      {
        fallen = 1;
      }
    }
    else
    {
      if (fabsf(angle) < RESUME_ANGLE)
      {
        fallen = 0;
      }
    }

    pid_error = SETPOINT - angle;

    if (fallen == 1)
    {
      pid.integral = 0;                  // forget the integral
      motor_output = 0;
      set_motors(0);                     // both PWM = 0
    }
    else if (fabsf(angle - SETPOINT) < ANGLE_DEADBAND)
    {
      // Inside the dead band: motors off, no MIN_PWM, integral is NOT updated (frozen)
      motor_output = 0;
      set_motors(0);
    }
    else
    {
      PIDController_Update(&pid, SETPOINT, angle);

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

    // Every 20 ticks (100 ms) tell main() to print
    tick_count = tick_count + 1;
    if (tick_count >= DISPLAY_TICKS)
    {
      tick_count = 0;
      display_flag = 1;
    }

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
