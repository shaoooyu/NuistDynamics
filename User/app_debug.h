#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdbool.h>
#include <stdint.h>
#include "app_control.h"

/* Normal-application line console, event history and first-fault snapshot.
 * Commands execute in the main loop through control APIs. See DEBUG.md.
 * Independent FOC calibration retains its own UART owner/protocol. */
bool app_debug_init(void); /* after clocks, before IMU RX/control interrupts */
void app_debug_process(void); /* main loop only, nonblocking */
/* Fixed-size event writes only; safe from main/IRQ, preserve PRIMASK.
 * Fault hooks run BEFORE resetting PID state or zeroing outputs.
 * Motor hook runs after driver_motor_diag.first_stop is populated. */
void app_debug_mode_changed(uint32_t from, uint32_t to);
void app_debug_fault(uint32_t faults);
void app_debug_motor_stop(void);
/* Callers log admission; the controller has no request IDs or UI sources. */
typedef enum {
    APP_OP_NONE, APP_OP_INIT, APP_OP_START, APP_OP_STOP, APP_OP_CLEAR
} app_debug_operation_t;
typedef enum { APP_SOURCE_UI, APP_SOURCE_CONSOLE } app_debug_source_t;
void app_debug_control_request(app_debug_operation_t operation, app_debug_source_t source,
    uint32_t id, app_control_request_result_t result);
void app_debug_capture_ready(uint32_t count);

#endif
