/**
  * motors.h - the two wheel motors (direction pins + TIM3 PWM).
  * Positive speed = forward. MOTOR_SIGN_RIGHT / MOTOR_SIGN_LEFT (config.h) flip a wheel.
  */
#ifndef MOTORS_H
#define MOTORS_H

void set_motor_right(int speed);       // speed > 0 forward, < 0 backward, 0 stop. min_pwm is added
void set_motor_left(int speed);
void set_motors(int output);           // both wheels
void set_motor_right_raw(int pwm);     // raw PWM -600..600 straight to the timer, NO min_pwm
void set_motor_left_raw(int pwm);
void test_motors(void);                // wiring test: each wheel forward 2 s, backward 2 s (wheels OFF the ground)

#endif /* MOTORS_H */
