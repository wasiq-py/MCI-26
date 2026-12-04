/**
  * sensors.c - gyroscope (SPI) and accelerometer (I2C): reading, calibration and the angle filter.
  */
#include "sensors.h"
#include "config.h"
#include "settings.h"
#include "comms.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

float acc[3];            // accelerometer in g (X, Y, Z), offset removed
float acc_offset[3];     // accelerometer offsets from calibration
float gyro[3];           // gyroscope in degrees per second, offset removed
float gyro_offset[3];    // gyroscope offsets from calibration
float gyro_std[3];       // standard deviation of the gyro during calibration (CAL_MODE 2), dps
float start_acc_angle = 0;   // mean tilt from the accelerometer during calibration (CAL_MODE 2): the filter starts here

float acc_angle = 0;     // tilt angle from the accelerometer (degrees)
float gyro_rate = 0;     // angular rate from the gyroscope (degrees/second)
volatile float angle = 0;  // final filtered angle (degrees), shared with the interrupt

float acc_raw[3];                // accelerometer in g, offset NOT removed
float gyro_raw[3];               // gyroscope in degrees per second, offset NOT removed
volatile int gyro_errors = 0;    // number of failed gyro reads (old values were kept)
volatile int acc_errors = 0;     // number of failed accelerometer reads (old values were kept)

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
