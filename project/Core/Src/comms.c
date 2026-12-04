/**
  * comms.c - serial link to the PC (see comms.h).
  */
#include "comms.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "control.h"
#include "motors.h"
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Serial command receiver (filled by the UART interrupt, parsed in comms_service)
static uint8_t rx_byte = 0;                 // the byte that is being received
static char rx_line[48];                    // the line that is being built
static volatile int rx_len = 0;             // number of characters in rx_line
static volatile int cmd_ready = 0;          // 1 = a complete line is waiting to be parsed
static volatile int rx_bad = 0;             // 1 = the line being built is damaged (too long or UART error): throw it away
static volatile int rx_bad_report = 0;      // 1 = "ERR rx" must be sent

// Send a text string over the serial port (called from main only, never from the interrupt)
void send_text(const char *text)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)text, strlen(text), 100);
}

// Print one line.
// PRINT_MODE 1: acc_angle,gyro_rate,angle    PRINT_MODE 2: angle,motor_output,error
// PRINT_MODE 3: D,ms,angle,acc_angle,gyro_rate,error,p,i,d,output   (for tuner.py)
void print_data(void)
{
  char msg[96];

#if PRINT_MODE == 1
  sprintf(msg, "%.2f,%.2f,%.2f\r\n", acc_angle, gyro_rate, angle);
#elif PRINT_MODE == 2
  sprintf(msg, "%.2f,%d,%.2f\r\n", angle, motor_output, pid_error);
#else
  sprintf(msg, "D,%lu,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%d\r\n",
          (unsigned long)snap_ms, snap_angle, snap_acc_angle, snap_gyro, snap_error,
          snap_p, snap_i, snap_d, snap_output);
#endif

  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
}

// Send the CFG line: all settings in one line
void print_cfg(void)
{
  char msg[192];

  sprintf(msg, "CFG,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%.4f,%d,%.0f,%.0f,%.1f,%.1f,%d,%d,%d,%d\r\n",
          controller_mode, kp, ki, kd, setpoint, angle_deadband, min_pwm, filter_alpha, DT,
          RAMP_STEP, OUTPUT_LIMIT, INTEGRAL_LIMIT, FALL_ANGLE, RESUME_ANGLE,
          SAT_OUTPUT, SAT_TICKS, MOTOR_SIGN_RIGHT, MOTOR_SIGN_LEFT);
  send_text(msg);
}

// Answer a good command: "OK name=value" and the event line "EV,ms,name=value"
void reply_ok(const char *name, const char *value_text)
{
  char msg[64];

  sprintf(msg, "OK %s=%s\r\n", name, value_text);
  send_text(msg);
  sprintf(msg, "EV,%lu,%s=%s\r\n", (unsigned long)(HAL_GetTick() - run_start_ms), name, value_text);
  send_text(msg);
}

// Answer a bad command: "ERR range name", "ERR value name" or "ERR cmd"
void reply_err(const char *what, const char *name)
{
  char msg[48];

  sprintf(msg, "ERR %s %s\r\n", what, name);
  send_text(msg);
}

// Read the number after the "=" of a command. Returns 1 if the whole text is a number, else 0.
int read_number(const char *text, float *value)
{
  char *end;

  *value = (float)strtod(text, &end);
  if (end == text || *end != '\0')
  {
    return 0;                            // nothing read, or extra characters after the number
  }
  return 1;
}

// Handle one command line (called from the main loop). Lowercase only. Commands:
//   kp=  ki=  kd=  sp=  mode=  db=  minpwm=  alpha=   get   kill   ping
void handle_command(const char *line)
{
  char value_text[24];
  float value;
  const char *name;                      // name of the setting
  const char *number;                    // text after the "="
  float low;                             // allowed range
  float high;
  int id;                                // 1 kp, 2 ki, 3 kd, 4 sp, 5 mode, 6 db, 7 minpwm, 8 alpha

  if (strcmp(line, "ping") == 0)
  {
    send_text("PONG\r\n");
    return;
  }
  if (strcmp(line, "get") == 0)
  {
    print_cfg();
    return;
  }
  if (strcmp(line, "kill") == 0)
  {
    killed = 1;                          // never resume
    set_fallen(3);                       // the interrupt turns the motors off in the next tick
    send_text("OK kill\r\n");
    return;
  }

  if (strcmp(line, "manual") == 0)
  {
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    manual_output = 0;
    manual_ticks = 0;
    manual_raw = 0;
    control_mode = 1;                    // the interrupt keeps the motors at 0 until fwd / back
    send_text("OK ctl=manual\r\n");
    return;
  }
  if (strcmp(line, "balance") == 0)
  {
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    manual_output = 0;
    manual_ticks = 0;
    pid.integral = 0;
    motor_output = 0;
    sat_count = 0;
    control_mode = 0;
    send_text("OK ctl=balance\r\n");
    return;
  }
  if (strcmp(line, "stop") == 0)         // accepted in every mode
  {
    manual_output = 0;
    manual_ticks = 0;
    manual_raw = 0;
    set_motors(0);
    send_text("OK stop\r\n");
    return;
  }
  if (strncmp(line, "pwm ", 4) == 0)     // raw PWM per wheel, MANUAL mode only
  {
    int left;
    int right;
    char msg[32];

    if (control_mode != 1)
    {
      send_text("ERR not manual\r\n");
      return;
    }
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    if (sscanf(line + 4, "%d %d", &left, &right) != 2)
    {
      reply_err("value", "pwm");
      return;
    }
    if (left < -MANUAL_MAX_RAW_PWM || left > MANUAL_MAX_RAW_PWM || right < -MANUAL_MAX_RAW_PWM || right > MANUAL_MAX_RAW_PWM)
    {
      reply_err("range", "pwm");
      return;
    }
    manual_pwm_left = left;
    manual_pwm_right = right;
    manual_raw = 1;
    manual_ticks = MANUAL_TIMEOUT_TICKS;
    sprintf(msg, "OK pwm %d %d\r\n", left, right);
    send_text(msg);
    return;
  }
  if (strncmp(line, "fwd ", 4) == 0 || strncmp(line, "back ", 5) == 0)
  {
    int forward = (line[0] == 'f');      // 1 = fwd, 0 = back
    int percent;
    char msg[24];

    if (control_mode != 1)
    {
      send_text("ERR not manual\r\n");
      return;
    }
    if (killed == 1)
    {
      send_text("ERR killed\r\n");
      return;
    }
    if (read_number(line + (forward ? 4 : 5), &value) == 0)
    {
      reply_err("value", forward ? "fwd" : "back");
      return;
    }
    percent = (int)value;
    if (percent < 0)
    {
      percent = 0;
    }
    if (percent > MANUAL_MAX_PCT)
    {
      percent = MANUAL_MAX_PCT;
    }
    // set_motor_* adds min_pwm itself, so only the part above it is scaled here
    manual_output = percent * (MAX_PWM - min_pwm) / 100;
    if (forward == 0)
    {
      manual_output = -manual_output;
    }
    manual_raw = 0;
    manual_ticks = MANUAL_TIMEOUT_TICKS;
    sprintf(msg, "OK %s %d\r\n", forward ? "fwd" : "back", percent);
    send_text(msg);
    return;
  }

  // Find which setting it is
  if (strncmp(line, "kp=", 3) == 0)          { id = 1; name = "kp";     number = line + 3; low = 0;     high = 300;    }
  else if (strncmp(line, "ki=", 3) == 0)     { id = 2; name = "ki";     number = line + 3; low = 0;     high = 100;    }
  else if (strncmp(line, "kd=", 3) == 0)     { id = 3; name = "kd";     number = line + 3; low = 0;     high = 10;     }
  else if (strncmp(line, "sp=", 3) == 0)     { id = 4; name = "sp";     number = line + 3; low = -8;    high = 8;      }
  else if (strncmp(line, "mode=", 5) == 0)   { id = 5; name = "mode";   number = line + 5; low = 1;     high = 3;      }
  else if (strncmp(line, "db=", 3) == 0)     { id = 6; name = "db";     number = line + 3; low = 0;     high = 2;      }
  else if (strncmp(line, "minpwm=", 7) == 0) { id = 7; name = "minpwm"; number = line + 7; low = 0;     high = 400;    }
  else if (strncmp(line, "alpha=", 6) == 0)  { id = 8; name = "alpha";  number = line + 6; low = 0.9f;  high = 0.9999f; }
  else
  {
    send_text("ERR unknown\r\n");
    return;
  }

  if (read_number(number, &value) == 0)
  {
    reply_err("value", name);
    return;
  }
  if (value < low || value > high)
  {
    reply_err("range", name);
    return;
  }

  // Write ONE variable (the PID copy is needed for the gains), then forget the integral
  if (id == 1)      { kp = value; pid.kp = value; sprintf(value_text, "%.3f", value); }
  else if (id == 2) { ki = value; pid.ki = value; sprintf(value_text, "%.3f", value); }
  else if (id == 3) { kd = value; pid.kd = value; sprintf(value_text, "%.3f", value); }
  else if (id == 4) { setpoint = value;           sprintf(value_text, "%.3f", value); }
  else if (id == 5) { controller_mode = (int)(value + 0.5f); sprintf(value_text, "%d", controller_mode); }
  else if (id == 6) { angle_deadband = value;     sprintf(value_text, "%.3f", value); }
  else if (id == 7) { min_pwm = (int)(value + 0.5f); sprintf(value_text, "%d", min_pwm); }
  else              { filter_alpha = value;       sprintf(value_text, "%.4f", value); }

  pid.integral = 0;
  reply_ok(name, value_text);
}

// UART receive interrupt: one byte arrived. Build the line, set cmd_ready on '\n'.
// Only a few simple steps here, the parsing is done in main().
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (cmd_ready == 0)                  // while main() has not parsed the last line, new bytes are dropped
    {
      if (rx_byte == '\n')
      {
        if (rx_bad == 1)
        {
          rx_bad = 0;                    // damaged line: throw it away
          rx_len = 0;
          rx_bad_report = 1;
        }
        else if (rx_len > 0)
        {
          rx_line[rx_len] = 0;           // end of the text
          cmd_ready = 1;
        }
      }
      else if (rx_byte != '\r')
      {
        if (rx_len < 47)
        {
          rx_line[rx_len] = (char)rx_byte;
          rx_len = rx_len + 1;
        }
        else
        {
          rx_bad = 1;                    // line too long: discard it at the '\n'
        }
      }
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   // listen for the next byte
  }
}

// UART error (for example overrun: a byte was lost because the TIM6 interrupt was running).
// The line that is being built may be damaged, so mark it bad. Then listen again.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    rx_bad = 1;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

// UART1 interrupt (defined here so it survives CubeMX regeneration)
void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

// Start listening for commands (the USART1 interrupt itself is enabled in main())
void comms_start(void)
{
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

// Forget any characters received so far
void comms_clear_rx(void)
{
  rx_len = 0;
  cmd_ready = 0;
  rx_bad = 0;
}

// Main loop: heartbeat once per second, a received command, a damaged line
void comms_service(void)
{
#if PRINT_MODE == 3
  static uint32_t last_hb_ms = 0;        // time of the last heartbeat line

  // Heartbeat once per second: the dashboard uses it to see that the robot is alive
  if (HAL_GetTick() - last_hb_ms >= 1000)
  {
    char hb[48];

    last_hb_ms = HAL_GetTick();
    sprintf(hb, "HB,%lu,%d,%d\r\n", (unsigned long)last_hb_ms, control_mode, fallen);
    send_text(hb);
  }
#endif

  // A complete command line arrived: copy it, free the receiver, then handle it
  if (cmd_ready == 1)
  {
    char cmd[48];

    strcpy(cmd, rx_line);
    rx_len = 0;
    cmd_ready = 0;
    handle_command(cmd);
  }
  if (rx_bad_report == 1)
  {
    rx_bad_report = 0;
    send_text("ERR rx\r\n");
  }
}

// Tell the PC how this run starts: time, calibration, start state, all settings (PRINT_MODE 3)
void comms_send_run_header(void)
{
#if PRINT_MODE == 3
  char msg[160];

  sprintf(msg, "RUN_START,%lu\r\n", (unsigned long)run_start_ms);
  send_text(msg);

  // old fields first, then gyro_std_x, gyro_std_y, gyro_std_z, start_acc_angle, cal_mode
  sprintf(msg, "CAL,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d\r\n",
          acc_offset[0], acc_offset[1], acc_offset[2], gyro_offset[0], gyro_offset[1], gyro_offset[2],
          gyro_std[0], gyro_std[1], gyro_std[2], start_acc_angle, CAL_MODE);
  send_text(msg);

  // One reading right after calibration = the start state.
  // The filter output "angle" is put back to its start value afterwards (0, or the measured tilt in CAL_MODE 2).
  read_sensors();
  update_angle();
  sprintf(msg, "INIT,%.2f,%.2f,%.2f\r\n", acc_angle, angle, gyro_rate);
  send_text(msg);
#if CAL_MODE == 2
  angle = start_acc_angle;
#else
  angle = 0;
#endif

  print_cfg();
  send_text("DATA_START\r\n");
#endif
}
