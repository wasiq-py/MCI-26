/**
  * pid_controller.h - the PI / PD / PID controller (CONTROLLER_MODE in settings.c, gains from settings.c).
  */
#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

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

// Set the gains from the live settings and clear the memory of the controller
void PIDController_Init(PIDController * controller);

// One PID step. The result is saved in controller->motor_output.
// error = setpoint - imu_reading (imu_reading is the filtered angle)
void PIDController_Update(PIDController * controller, float setpoint, float imu_reading);

#endif /* PID_CONTROLLER_H */
