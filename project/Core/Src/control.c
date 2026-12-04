/**
  * control.c - run state of the robot and the 200 Hz control loop (TIM6 interrupt).
  */
#include "control.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "motors.h"
#include "blackbox.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>

PIDController pid;               // the controller
volatile int motor_output = 0;   // value sent to the motors (positive = forward)
volatile float pid_error = 0;    // error = setpoint - angle
volatile int pid_updated = 0;    // 1 = the PID ran in the last tick (0 = fallen or dead band)
int sat_count = 0;               // ticks in a row with |motor_output| >= SAT_OUTPUT
static float sat_start_angle = 0;    // |angle - setpoint| when the current run of strong output started
static int tick_count = 0;           // counts the 200 Hz interrupts
#if MAX_RUN_SECONDS > 0
static int run_ticks = 0;            // ticks since the start (for MAX_RUN_SECONDS)
#endif

int fallen = 0;                  // 1 = robot fell over, motors are off
volatile int killed = 0;         // 1 = "kill" command received, never resume
volatile int fall_reason = 0;    // 1 = angle above FALL_ANGLE, 2 = saturation rule, 3 = kill command, 4 = MAX_RUN_SECONDS timer
volatile float fall_angle_value = 0;   // angle at the moment fallen became 1
volatile float fall_gyro = 0;          // gyro_rate at that moment
volatile int fall_motor_output = 0;    // motor_output at that moment
volatile uint32_t fall_ms = 0;         // time of the fall in ms since RUN_START
uint32_t run_start_ms = 0;             // HAL_GetTick() when the run started

volatile int control_mode = 0;   // 0 = BALANCE (default), 1 = MANUAL (fwd / back commands)
volatile int manual_output = 0;  // output counts in MANUAL mode (positive = forward)
volatile int manual_ticks = 0;   // ticks left before the manual command expires
volatile int manual_raw = 0;     // 1 = the "pwm L R" command is active (raw PWM per wheel, no MIN_PWM)
volatile int manual_pwm_left = 0;    // raw PWM of the left wheel (positive = forward)
volatile int manual_pwm_right = 0;   // raw PWM of the right wheel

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
volatile int display_flag = 0;   // set to 1 by the interrupt every 100 ms

volatile uint32_t isr_max_cycles = 0;   // longest interrupt time so far (CPU cycles)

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

    blackbox_record();                   // black box: save one sample at the end of every tick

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
