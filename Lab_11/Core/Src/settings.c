/**
  * settings.c - the live settings. They start with the macro values of config.h at every reset.
  */
#include "settings.h"
#include "config.h"

volatile int controller_mode = CONTROLLER_MODE;    // 1 = PI, 2 = PD, 3 = PID
volatile float kp = KP;                            // proportional gain
volatile float ki = KI;                            // integral gain
volatile float kd = KD;                            // derivative gain
volatile float setpoint = SETPOINT;                // wanted angle (degrees)
volatile float angle_deadband = ANGLE_DEADBAND;    // dead band (degrees)
volatile int min_pwm = MIN_PWM;                    // smallest PWM that moves the motors
volatile float filter_alpha = FILTER_ALPHA;        // complementary filter weight of the gyro
