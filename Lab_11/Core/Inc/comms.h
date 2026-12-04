/**
  * comms.h - serial link to the PC (USART1, 115200): text output, the command receiver and the 50 Hz data line.
  *
  * Protocol (all lines end with CR LF): BOOT, RUN_START, CAL, INIT, CFG, DATA_START, D,... , HB,... , EV,... ,
  * FALL, ERRORS, LOG_START ... LOG_END. Commands (one per line): kp= ki= kd= sp= mode= db= minpwm= alpha=
  * get kill ping manual balance fwd N back N pwm L R stop. See LAB11_NOTES.md.
  */
#ifndef COMMS_H
#define COMMS_H

void send_text(const char *text);      // send a string (main loop only, never from the control interrupt)
void print_cfg(void);                  // the CFG line: all settings in one line
void print_data(void);                 // one data line (the format depends on PRINT_MODE)
void handle_command(const char *line); // handle one command line (called from the main loop)

void comms_start(void);                // start listening for commands (UART receive interrupt)
void comms_clear_rx(void);             // forget characters received so far (during the start delay)
void comms_service(void);              // main loop: heartbeat, parse a received command, report a damaged line
void comms_send_run_header(void);      // RUN_START, CAL, INIT, CFG, DATA_START (PRINT_MODE 3)

#endif /* COMMS_H */
