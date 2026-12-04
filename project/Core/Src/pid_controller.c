/**
  * pid_controller.c - the PI / PD / PID controller.
  */
#include "pid_controller.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"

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
