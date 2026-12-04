/**
  * blackbox.h - "black box" recorder: the last LOG_SIZE ticks (2 s) of angle, gyro_rate and motor_output.
  * After a fall the recording stops and main() prints the buffer once (blackbox_service).
  * With LOG_MODE 0 both functions do nothing.
  */
#ifndef BLACKBOX_H
#define BLACKBOX_H

void blackbox_record(void);    // called at the END of every control tick (interrupt): save one sample
void blackbox_service(void);   // called from the main loop: after a fall print FALL, ERRORS and the buffer once

#endif /* BLACKBOX_H */
