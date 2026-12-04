/**
  * settings.h - the live settings (changed over the serial port with kp=..., sp=..., see comms.c).
  * main() / the command handler write them, the 200 Hz interrupt only reads them.
  */
#ifndef SETTINGS_H
#define SETTINGS_H

extern volatile int controller_mode;       // 1 = PI, 2 = PD, 3 = PID
extern volatile float kp;                  // proportional gain
extern volatile float ki;                  // integral gain
extern volatile float kd;                  // derivative gain
extern volatile float setpoint;            // wanted angle (degrees)
extern volatile float angle_deadband;      // dead band (degrees)
extern volatile int min_pwm;               // smallest PWM that moves the motors
extern volatile float filter_alpha;        // complementary filter weight of the gyro

#endif /* SETTINGS_H */
