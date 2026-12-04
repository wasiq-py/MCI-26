/**
  * control.h - run state of the robot and the 200 Hz control loop (TIM6 interrupt).
  *
  * BALANCE mode: fall check, saturation rule, dead band, PID, ramp. MANUAL mode (dashboard): fwd / back / pwm
  * commands that expire after MANUAL_TIMEOUT_TICKS. The interrupt also copies the values for the 50 Hz print
  * (snap_*) and calls the black box recorder.
  */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "pid_controller.h"

extern PIDController pid;                  // the controller
extern volatile int motor_output;          // value sent to the motors (positive = forward)
extern volatile float pid_error;           // error = setpoint - angle
extern volatile int pid_updated;           // 1 = the PID ran in the last tick (0 = fallen or dead band)
extern int sat_count;                      // ticks in a row with |motor_output| >= SAT_OUTPUT

// ---- fall / kill
extern int fallen;                         // 1 = robot fell over, motors are off
extern volatile int killed;                // 1 = "kill" command received, never resume
extern volatile int fall_reason;           // 1 = angle, 2 = saturation rule, 3 = kill, 4 = MAX_RUN_SECONDS timer
extern volatile float fall_angle_value;    // angle at the moment fallen became 1
extern volatile float fall_gyro;           // gyro_rate at that moment
extern volatile int fall_motor_output;     // motor_output at that moment
extern volatile uint32_t fall_ms;          // time of the fall in ms since RUN_START
extern uint32_t run_start_ms;              // HAL_GetTick() when the run started
void set_fallen(int reason);               // stop the robot and remember why (only the first reason is kept)

// ---- manual mode
extern volatile int control_mode;          // 0 = BALANCE (default), 1 = MANUAL
extern volatile int manual_output;         // output counts in MANUAL mode (positive = forward)
extern volatile int manual_ticks;          // ticks left before the manual command expires
extern volatile int manual_raw;            // 1 = the "pwm L R" command is active (raw PWM, no MIN_PWM)
extern volatile int manual_pwm_left;       // raw PWM of the left wheel (positive = forward)
extern volatile int manual_pwm_right;      // raw PWM of the right wheel

// ---- copy of the values for the 50 Hz print (one consistent moment, made in the interrupt)
extern volatile uint32_t snap_ms;
extern volatile float snap_angle;
extern volatile float snap_acc_angle;
extern volatile float snap_gyro;
extern volatile float snap_error;
extern volatile float snap_p;
extern volatile float snap_i;
extern volatile float snap_d;
extern volatile int snap_output;
extern volatile int display_flag;          // set to 1 by the interrupt when a new print is ready

extern volatile uint32_t isr_max_cycles;   // longest interrupt time so far (CPU cycles, TIMING_TEST)

#endif /* CONTROL_H */
