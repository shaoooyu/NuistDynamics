#ifndef APP_IDENTIFY_H
#define APP_IDENTIFY_H
#include <stdbool.h>
#include <stdint.h>

/* All state is control-owner state. Main-loop callers MUST exclude TIM7 with
 * a short critical section. No I/O, allocation, HAL, or actuator calls here. */
typedef enum { IDENT_IDLE, IDENT_PREPARED, IDENT_BASELINE, IDENT_RUN,
    IDENT_RECOVERY, IDENT_DONE, IDENT_ABORTED } app_identify_phase_t;
typedef enum { IDENT_OK, IDENT_USER, IDENT_MODE, IDENT_CAPTURE, IDENT_HEARTBEAT,
    IDENT_NONFINITE, IDENT_ANGLE, IDENT_RATE, IDENT_SPEED, IDENT_TORQUE,
    IDENT_UNSTEADY, IDENT_TIMING, IDENT_REFERENCE, IDENT_DRIVE } app_identify_reason_t;
typedef struct {
    uint32_t run_id, tick;
    app_identify_phase_t phase;
    app_identify_reason_t reason;
    uint8_t profile;
    float base_nm, requested_nm, applied_nm, baseline_rad;
} app_identify_snapshot_t;

/* Profiles 1/2: +/- first pulse at 5 mNm; 3/4: same at 10 mNm.
 * 5/6: multisine phase A/B at total peak bound 5 mNm; 7/8: 10 mNm.
 * 9/10: same phase A/B waveforms at total peak bound 30 mNm.
 * 11/12: 0.55, 0.7, 3 Hz; 6 mNm per tone, 18 mNm total bound, 6 cycles.
 * Bounds below are conservative experiment guards, NOT recoverability ratings. */
/* 13/14: 0.55 + 1.6/2.2 Hz at 6+6 mNm; 15/16: 6+9 mNm.
 * All dual-tone phases zero, six 20 s cycles. */
/* 17/18: single .55/.7 Hz, phase A then B; 19/20 reverse order.
 * 20 s background + 62 s tone + 20 s background + 62 s tone + 20 s
 * recovery. Initial 10 s baseline admission test is unchanged. */
/* 21: .55 Hz, 6-A / 18-A / 18-B / 6-B mNm. Four 62 s tones,
 * with 20 s before, between and after: 348 s including admission. */
/* 22: .70 Hz, 18 mNm, phase A then B; same 184 s schedule as 18. */
#define IDENT_VERSION 6U
#define IDENT_PROFILE_MAX 22U
#define IDENT_BLOCK_BACKGROUND_TICKS 10000U
#define IDENT_BLOCK_TONE_TICKS 31000U
#define IDENT_BLOCK_END_TICKS 92000U
#define IDENT_AMPLITUDE_END_TICKS 174000U
#define IDENT_FOCUSED_CYCLES 6U
#define IDENT_PERIOD_MS 2U
#define IDENT_BASELINE_TICKS 5000U
#define IDENT_HEARTBEAT_MS 1500U
#define IDENT_ROLL_LIMIT_RAD 0.01745329252f
#define IDENT_RATE_LIMIT_RAD_S 0.0872664626f
#define IDENT_START_SPEED_LIMIT_RPM 500.0f
#define IDENT_SPEED_LIMIT_RPM 800.0f
#define IDENT_BASE_TORQUE_LIMIT_NM 0.8f
#define IDENT_BASELINE_STD_RAD 0.001745329252f
#define IDENT_BASELINE_RATE_RMS 0.006981317008f

void app_identify_init(void);
bool app_identify_configure(uint8_t profile);
bool app_identify_start(uint32_t run_id, uint32_t now_ms);
void app_identify_heartbeat(uint32_t now_ms);
void app_identify_recording(bool healthy);
void app_identify_abort(app_identify_reason_t reason);
bool app_identify_active(void);
app_identify_snapshot_t app_identify_snapshot(void);
float app_identify_amplitude(uint8_t profile);
/* Returns additive command, never total motor torque. Caller retains final
 * limiting and original fault handling; report true reference clipping. */
float app_identify_update(float roll, float rate, float rpm, float base_nm,
                         float torque_limit_nm, bool reference_clipped,
                         uint32_t now_ms);
#endif
