#ifndef APP_FOC_TEST_H
#define APP_FOC_TEST_H

#include <stdbool.h>
#include <stdint.h>

/* Standalone CAN current calibration selected by APP_FOC_CURRENT_TEST.
 * No balance controller, IMU or motor-speed claim.
 * Init after MX_FDCAN1_Init and driver_uart_init, before starting TIM7.
 * CubeMX owns peripheral settings and HAL initialization; the test installs
 * CAN filters/notifications and starts the already initialized peripheral.
 * Boot schedules QUERY -> INIT -> idle, without ARM/current.
 * Initialization is asynchronous; true means CAN started, not calibration done.
 * MCU debug UART: i = QUERY, INIT (reuse valid calibration), then remain idle;
 * 1..6 select +/-3 A short, +/-4 A short/long profiles (see config.h);
 * g = QUERY, INIT if unaligned, ARM, zero/current/zero sequence, STOP, CSV;
 * c = explicit CAN CLEAR; s = STOP; ! = ESTOP; ? = status and profile;
 * d = CSV again.
 * Select and run in separate UART batches. Capture/export blocks a new run.
 * Requires fresh valid near-zero speed before starting; all powered stages
 * enforce the bench speed limit. Zero Iq is powered operation, not STOP.
 * All MCU-to-FOC operations use 1 Mbit/s classic extended CAN, protocol v2
 * (motion-v22d). RX assembles 0x281..0x283; no FOC UART is needed. */
bool app_foc_test_init(void);
void app_foc_test_process(void); /* Main loop: UART only. */
void app_foc_test_tick(void);    /* TIM7: bounded, nonblocking CAN service. */
void app_foc_test_rx(uint32_t flags);
/* Record CAN errors; flags are HAL interrupt flags, or 0 for the HAL error
 * callback / receive API failure. One isolated ARM-reset RX stuff error waits
 * for fresh ARM confirmation; all other errors still request ESTOP. */
void app_foc_test_error(uint32_t flags);
void app_foc_test_uart_error(void);

#endif
