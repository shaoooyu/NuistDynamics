#ifndef APP_CAPTURE_H
#define APP_CAPTURE_H

#include "app_config.h"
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
bool app_capture_rear_start(void); /* Finite 100 Hz CAN snapshots, no motor command. */
bool app_capture_rear_stream_start(uint32_t divider); /* CSV CAN snapshots, no motor command. */
bool app_capture_stream_start(uint32_t divider);
bool app_capture_identification_start(void); /* schema 5/6/7/8, 500 Hz only */
bool app_capture_moving_start(void); /* Same main samples plus low-rate NDX1 frames. */
bool app_capture_moving(void);
bool app_capture_mark(uint32_t label_id); /* Timestamp at MCU receipt; never actuates. */
#define APP_CAPTURE_AUX_FRAME_SIZE 64U
enum { APP_CAPTURE_MOTION=6, APP_CAPTURE_SLOW=7, APP_CAPTURE_EVENT=8, APP_CAPTURE_AUX_END=9,
       APP_CAPTURE_MOVING_BIAS=10, APP_CAPTURE_MOMENTUM=12, APP_CAPTURE_EQUILIBRIUM=13, APP_CAPTURE_FAST=14 };
bool app_capture_aux_peek(uint8_t frame[64], uint32_t sequence);
void app_capture_aux_advance(void);
void app_capture_aux_end(uint8_t frame[64], uint32_t sequence);
bool app_capture_identification(void);
bool app_capture_identification_ready(void); /* caller excludes TIM7 */
const char *app_capture_identification_blocker(void); /* NULL if ready; caller excludes TIM7 */
int app_capture_identification_meta(uint32_t row, char *line, size_t capacity);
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

/* Main-loop stream consumer: peek is repeatable; advance only after UART accepts
 * the row. Producer drops NEW samples on full, never overwrites queued rows.
 * format_row(0..header_rows-1) supplies headers; header_rows and +1 the footer.
 * finish is called after the final footer is submitted. */
unsigned app_capture_stream_header_rows(void);
int app_capture_stream_peek(char *line, size_t capacity);
void app_capture_stream_advance(void);
void app_capture_stream_finish(void);

/* NDB1/NDB3 wire protocol. See DEBUG_BINARY.md; never transmit a native struct. */
#define APP_CAPTURE_BINARY_FRAME_SIZE 100U
#define APP_CAPTURE_BINARY_PAYLOAD_SIZE 84U
#define APP_CAPTURE_DYNAMIC_FRAME_SIZE 164U
#define APP_CAPTURE_DYNAMIC_PAYLOAD_SIZE 148U
#define APP_CAPTURE_IDENT_META_ROWS 4U
#define APP_CAPTURE_HEADER_ROWS (4U+APP_CONFIG_META_ROWS+3U)
int app_capture_config_meta(unsigned row, char *line, size_t capacity);
#define APP_CAPTURE_BINARY_FIRST 0x80U
#define APP_CAPTURE_BINARY_LAST 0x40U
enum { APP_CAPTURE_BINARY_BEGIN = 1, APP_CAPTURE_BINARY_SAMPLE, APP_CAPTURE_BINARY_META,
       APP_CAPTURE_BINARY_REPLY, APP_CAPTURE_BINARY_END };

/* Main-loop encoding; payload length must fit app_capture_binary_sample_bytes().
 * Buffer ownership and DMA scheduling stay with the caller. */
/* Allocate MAX (dynamic) sizes; legacy streams still send exactly 100 bytes.
 * Identification schema 5 uses NDB3, 164 bytes, including nominal PID state;
 * schema 6 records slow-reference diagnostics and schema 7 observer diagnostics. */
uint16_t app_capture_binary_frame_bytes(void);
uint16_t app_capture_binary_sample_bytes(void);
unsigned app_capture_binary_schema(void);
void app_capture_binary_frame(uint8_t *frame, uint8_t type,
                              uint32_t sequence, const uint8_t *payload, uint16_t size);
/* Fixed wire payloads, little endian; peek has the same ownership as CSV. */
void app_capture_stream_begin_binary(uint8_t payload[24], uint32_t id);
bool app_capture_stream_peek_binary(uint8_t *payload);
void app_capture_stream_end_binary(uint8_t payload[48], uint32_t id, bool cancelled);

/* TIM7 only: surround app_control_tick + driver_motor_tick. */
void app_capture_control_begin(void);
void app_capture_control_end(void);

#endif
