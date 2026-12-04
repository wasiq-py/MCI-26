/**
  * motors.c - the two wheel motors (direction pins + TIM3 PWM).
  */
#include "motors.h"
#include "config.h"
#include "settings.h"
#include "main.h"

// ================= MOTORS =================

// Right motor: PC0 (D8) and PC1 (D12) = direction, TIM3 CH1 (PC6, D10) = speed
// speed > 0 = forward, speed < 0 = backward, 0 = stop
void set_motor_right(int speed)
{
  int pwm;

  speed = speed * MOTOR_SIGN_RIGHT;      // flip this wheel if needed

  if (speed > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);     // D8 high
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);   // D12 low
    pwm = speed + min_pwm;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);   // D8 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);     // D12 high
    pwm = -speed + min_pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);   // both low = stop
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
    pwm = 0;
  }

  if (pwm > MAX_PWM)
  {
    pwm = MAX_PWM;
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
}

// Left motor: PC2 (D7) and PC3 (D6) = direction, TIM3 CH2 (PC7, D9) = speed
void set_motor_left(int speed)
{
  int pwm;

  speed = speed * MOTOR_SIGN_LEFT;       // flip this wheel if needed

  if (speed > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);     // D7 high
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);   // D6 low
    pwm = speed + min_pwm;
  }
  else if (speed < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);   // D7 low
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);     // D6 high
    pwm = -speed + min_pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);   // both low = stop
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
    pwm = 0;
  }

  if (pwm > MAX_PWM)
  {
    pwm = MAX_PWM;
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
}

// Drive both motors. Sign of output = direction, size = speed.
void set_motors(int output)
{
  set_motor_right(output);
  set_motor_left(output);
}

// Raw drive of one wheel (command "pwm L R"): pwm -600..600 goes straight to the timer, NO MIN_PWM.
// Positive = forward. The MOTOR_SIGN directions are kept.
void set_motor_right_raw(int pwm)
{
  pwm = pwm * MOTOR_SIGN_RIGHT;
  if (pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);
    pwm = -pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
}

void set_motor_left_raw(int pwm)
{
  pwm = pwm * MOTOR_SIGN_LEFT;
  if (pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);
    pwm = -pwm;
  }
  else
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
}

// Motor wiring test: each motor forward 2 s, backward 2 s, then stop
void test_motors(void)
{
  set_motor_right(TEST_PWM);             // right forward
  HAL_Delay(2000);
  set_motor_right(-TEST_PWM);            // right backward
  HAL_Delay(2000);
  set_motor_right(0);                    // right stop

  set_motor_left(TEST_PWM);              // left forward
  HAL_Delay(2000);
  set_motor_left(-TEST_PWM);             // left backward
  HAL_Delay(2000);
  set_motor_left(0);                     // left stop
}
