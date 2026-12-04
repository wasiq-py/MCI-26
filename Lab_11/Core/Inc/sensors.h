/**
  * sensors.h - gyroscope (SPI) and accelerometer (I2C): reading, calibration and the angle filter.
  *
  * Sign convention: tilting FORWARD gives a POSITIVE angle (acc_angle, angle) and a positive gyro_rate.
  */
#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>

// ---- values (written by the 200 Hz interrupt and by calibrate(), read everywhere)
extern float acc_raw[3];               // accelerometer in g, offset NOT removed
extern float gyro_raw[3];              // gyroscope in degrees per second, offset NOT removed
extern float acc[3];                   // accelerometer in g (X, Y, Z), offset removed
extern float gyro[3];                  // gyroscope in degrees per second, offset removed
extern float acc_offset[3];            // accelerometer offsets from calibration
extern float gyro_offset[3];           // gyroscope offsets from calibration
extern float gyro_std[3];              // std of the gyro during calibration (CAL_MODE 2), dps
extern float start_acc_angle;          // mean tilt during calibration (CAL_MODE 2): the filter starts here
extern float acc_angle;                // tilt angle from the accelerometer (degrees)
extern float gyro_rate;                // angular rate from the gyroscope (degrees/second)
extern volatile float angle;           // final filtered angle (degrees)
extern volatile int gyro_errors;       // number of failed gyro reads (old values were kept)
extern volatile int acc_errors;        // number of failed accelerometer reads (old values were kept)

// ---- gyroscope
uint8_t gyro_read(uint8_t address);    // read one register
void gyro_write(uint8_t address, uint8_t value);
void gyro_init(void);                  // power on, X Y Z enabled
void gyro_read_all(void);              // all 3 axes in one SPI transfer -> gyro_raw

// ---- accelerometer
void LSM_Init(void);                   // wake up
void LSM_read_all(void);               // all 3 axes in one I2C transfer -> acc_raw

// ---- readings, calibration, filter
void read_sensors(void);               // read both sensors, remove the offsets -> acc[], gyro[]
void calibrate_old(void);              // CAL_MODE 1
void calibrate_new(void);              // CAL_MODE 2
void calibrate(void);                  // the one selected by CAL_MODE
void update_angle(void);               // acc_angle, gyro_rate and the filtered angle

#endif /* SENSORS_H */
