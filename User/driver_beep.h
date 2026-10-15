#ifndef DRIVER_BEEP_H
#define DRIVER_BEEP_H

#include <stdint.h>

/* Owns PE2. Main loop only; no audio PWM is assumed. */
void driver_beep_init(void);
void driver_beep_process(uint32_t now_ms);
void driver_beep_start(uint32_t duration_ms);
void driver_beep_stop(void);

#endif
