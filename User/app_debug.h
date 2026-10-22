#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

/* Finite RAM acquisition, then CSV export from main loop. Never actuates motors.
 * UART commands: i = capture new IMU frames; c = capture every control tick;
 * l = decimated long trend capture; s = finish and export collected samples;
 * x = discard/cancel capture/export. No newline required. See DEBUG.md. */
bool app_debug_init(void); /* after clocks, before IMU RX/control interrupts */
void app_debug_process(void); /* main loop only, nonblocking */
bool app_debug_start(bool imu_only); /* main loop; false while busy */
bool app_debug_start_long(void); /* main loop; divider from config.h */
void app_debug_finish(void); /* main loop; preserves partial capture */
void app_debug_cancel(void); /* main loop */

/* TIM7 only: surround app_control_tick; timing excludes recorder overhead.
 * Outside CAPTURING both hooks return without copying snapshots or timing. */
void app_debug_control_begin(void);
void app_debug_control_end(void);

#endif
