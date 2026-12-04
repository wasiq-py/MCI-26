/**
  * blackbox.c - "black box" recorder (see blackbox.h).
  */
#include "blackbox.h"
#include "config.h"

#if LOG_MODE

#include "control.h"
#include "sensors.h"
#include "settings.h"
#include "comms.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

float log_angle[LOG_SIZE];       // circular buffer: angle (degrees)
float log_gyro[LOG_SIZE];        // circular buffer: gyro_rate (degrees/second)
int log_motor[LOG_SIZE];         // circular buffer: motor_output sent to the motors
int log_index = 0;               // where the next sample is written (wraps around)
int log_count = 0;               // number of valid samples (stops at LOG_SIZE)
volatile int log_running = 1;    // 1 = recording, 0 = stopped after a fall
volatile int dump_ready = 0;     // 1 = blackbox_service() must print the buffer once

// Black box: save one sample (called at the end of every tick, in the interrupt)
void blackbox_record(void)
{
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

    // The robot fell: stop recording and ask the main loop to print the buffer
    if (fallen == 1 && control_mode == 0)   // no dump in MANUAL mode
    {
      log_running = 0;
      dump_ready = 1;
    }
  }
}

// Called from the main loop
void blackbox_service(void)
{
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
}

#else  /* LOG_MODE 0: no recorder */

void blackbox_record(void)
{
}

void blackbox_service(void)
{
}

#endif /* LOG_MODE */
