#ifndef APP_CAPTURE_H
#define APP_CAPTURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Finite/continuous recorder sharing one buffer; no UART ownership. */
typedef enum { APP_CAPTURE_EMPTY, APP_CAPTURE_RUNNING, APP_CAPTURE_READY,
    APP_CAPTURE_STREAMING, APP_CAPTURE_DRAINING, APP_CAPTURE_DONE } app_capture_state_t;
typedef struct {
    app_capture_state_t state;
    uint32_t count;
    uint32_t queued, dropped;
} app_capture_status_t;

bool app_capture_init(void); /* before TIM7 starts; enables the DWT counter */
bool app_capture_start(bool imu_only, uint32_t divider);
bool app_capture_stream_start(uint32_t divider);
void app_capture_stop(void);
void app_capture_clear(void);
app_capture_status_t app_capture_status(void);

/* Continuous timing, independent of the finite recorder. Completed ticks only.
 * span includes capture work, but excludes IRQ/HAL entry/exit and stats update. */
typedef struct {
    uint32_t ticks, period_min_cycles, period_max_cycles, span_max_cycles, overruns;
    bool available;
} app_capture_perf_t;
app_capture_perf_t app_capture_perf(void);
void app_capture_perf_reset(void); /* main loop only; preserves samples/faults */

/* Finite export, main-loop only. The caller keeps samples frozen and owns
 * the row cursor and UART scheduling. Formatting never advances the cursor:
 * retry the same row after a failed send. Returns snprintf's length, or zero
 * after the final row. No sample buffers or private layout cross this API. */
int app_capture_format_row(uint32_t row, char *line, size_t capacity);

/* Main-loop stream consumer: peek is repeatable; advance only after DMA accepts
 * the row. Producer drops NEW samples on full, never overwrites queued rows.
 * format_row(0..3) supplies headers; once draining and empty, (4..5) the footer.
 * finish is called after the final footer is submitted. */
int app_capture_stream_peek(char *line, size_t capacity);
void app_capture_stream_advance(void);
void app_capture_stream_finish(void);

/* TIM7 only: surround app_control_tick + driver_motor_tick. */
void app_capture_control_begin(void);
void app_capture_control_end(void);

#endif
