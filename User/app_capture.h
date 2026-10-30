#ifndef APP_CAPTURE_H
#define APP_CAPTURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Existing finite RAM recorder. No command parser or UART transmitter. */
typedef enum { APP_CAPTURE_EMPTY, APP_CAPTURE_RUNNING, APP_CAPTURE_READY } app_capture_state_t;
typedef struct {
    app_capture_state_t state;
    uint32_t count;
} app_capture_status_t;

bool app_capture_init(void); /* before TIM7 starts; enables the DWT counter */
bool app_capture_start(bool imu_only, uint32_t divider);
void app_capture_stop(void);
void app_capture_clear(void);
app_capture_status_t app_capture_status(void);

/* Main-loop only. The caller keeps the capture frozen during export and owns
 * its row cursor and UART scheduling. Formatting never advances the cursor:
 * retry the same row after a failed send. Returns snprintf's length, or zero
 * after the final row. No sample buffers or private layout cross this API. */
int app_capture_format_row(uint32_t row, char *line, size_t capacity);

/* TIM7 only: surround app_control_tick + driver_motor_tick. */
void app_capture_control_begin(void);
void app_capture_control_end(void);

#endif
