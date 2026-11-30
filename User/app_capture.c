#include "app_capture.h"
#include "app_balance.h"
#include "app_identify.h"
#include "app_control.h"
#include "app_debug.h"
#include "app_fault.h"
#include "app_observer.h"
#include "app_moving_bias.h"
#include "config.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_comm.h"
#include "driver_uart.h"
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(APP_DEBUG_SAMPLES > 0U, "Capture must have storage");
_Static_assert(APP_DEBUG_LONG_DIVIDER > 0U, "Capture divider must be positive");
_Static_assert(APP_DEBUG_STREAM_100_DIVIDER > 0U, "100 Hz stream divider must be positive");
_Static_assert(APP_DEBUG_STREAM_250_DIVIDER > 0U, "250 Hz stream divider must be positive");
_Static_assert(APP_DEBUG_STREAM_500_DIVIDER > 0U, "500 Hz stream divider must be positive");

typedef struct {
    uint32_t tick, ms, cycles, period, work, imu_seq, imu_age, motor_age;
    uint32_t mode, faults, flags;
    float roll, rate, wheel_rpm;
    union { float torque; float rear_target_rpm; };
    float roll_ref, rate_ref;
    int16_t iq_cmd_2ma, iq_2ma; /* CAN Iq uses 2 mA units; export restores mA. */
    uint16_t foc_status, ilimit, tx_seq, ack_seq;
    int16_t vq_mv;
    uint16_t vbus_mv;
    uint32_t ident_run, ident_tick, ident_status;
    float ident_base, ident_requested, ident_applied;
    float rate_filtered;
    uint32_t filter_valid;
    float rate_slow, nominal_raw, dynamic_added, dynamic_shadow, dynamic_roll_ref, dynamic_rate_ref;
    uint32_t dynamic_flags;
    float nominal[9];
} debug_sample_t;
_Static_assert(sizeof(debug_sample_t) == 180U, "Update RAM budget if changed");


/* Recorder state: written by TIM7, commands synchronize through PRIMASK. */
static struct {
    debug_sample_t samples[APP_DEBUG_SAMPLES], pending;
    volatile app_capture_state_t phase;
    volatile uint32_t count;
    volatile uint32_t queued, dropped;
    uint32_t write_index, read_index;
    bool imu_only, have_tick, have_imu;
    uint32_t tick, previous_cycles, start_cycles, last_imu_seq;
    uint32_t period_min, period_max, work_max, overruns, repeated, skipped;
    uint32_t sample_divider, divider_count;
    app_balance_tuning_t tuning;
    bool identify, rear;
    uint8_t identify_profile;
    unsigned filter_mode;
    unsigned dynamic_mode;
    uint32_t revision;
} capture;

static bool initialized;
/* Separate bounded low-rate queue: never enlarges the 500 Hz sample buffer.
 * IRQ producer, foreground peek/advance. All wire encoding stays foreground. */
#define AUX_QUEUE 32U
typedef struct { uint32_t word[11]; uint8_t type, size; } aux_record_t;
static struct {
    bool enabled, have_previous;
    aux_record_t rows[AUX_QUEUE];
    volatile uint32_t queued;
    uint32_t head, tail, produced, dropped, sent, suppressed;
    uint32_t event_epoch, event_count, rear_target, rear_state, steer, slow, mode;
} auxiliary;
static uint32_t float_word(float v) { uint32_t b; memcpy(&b,&v,4); return b; }
static bool aux_push(uint8_t type, const uint32_t *words, uint8_t size)
{
    ++auxiliary.produced;
    if (auxiliary.queued==AUX_QUEUE) { ++auxiliary.dropped; return false; }
    aux_record_t *r=&auxiliary.rows[auxiliary.head];
    r->type=type; r->size=size; memcpy(r->word,words,size);
    auxiliary.head=(auxiliary.head+1U)%AUX_QUEUE;
    __DMB(); ++auxiliary.queued; return true;
}
static bool aux_event(uint32_t kind,uint32_t a,uint32_t b,uint32_t c)
{
    /* Bound event chatter at ten per second. Suppression is explicitly counted.
     * Periodic snapshots continue even if a noisy gate exhausts this budget. */
    if (capture.tick-auxiliary.event_epoch>=500U) {
        auxiliary.event_epoch=capture.tick; auxiliary.event_count=0;
    }
    if (auxiliary.event_count>=10U) { ++auxiliary.suppressed; return false; }
    ++auxiliary.event_count;
    uint32_t w[]={capture.tick,HAL_GetTick(),kind,a,b,c};
    return aux_push(APP_CAPTURE_EVENT,w,sizeof(w));
}
static void aux_snapshot(void)
{
    if (!auxiliary.enabled) return;
    driver_motor_feedback_t m=driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
    driver_motor_protocol_feedback_t f=driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL];
    driver_motor_diag_t diag; driver_motor_get_diag_for(DRIVER_MOTOR_REAR_WHEEL,&diag);
    driver_comm_command_t cmd=driver_comm_command;
    uint32_t age=m.valid ? (uint32_t)(capture.pending.ms-m.timestamp_ms) : UINT32_MAX;
    bool speed_valid=m.valid && (f.status&0x40U);
    bool target_valid=diag.tx_control && diag.speed_mode;
    bool steer_valid=cmd.valid && isfinite(cmd.steering_rad);
    /* Steering is the received host command, NOT a measured/applied angle.
     * No actual-angle feedback source exists in this firmware yet. */
    uint32_t flags=(m.valid ? 1U:0U)|(speed_valid ? 2U:0U)|(target_valid ? 4U:0U)|
        (m.enabled ? 8U:0U)|(steer_valid ? 16U:0U)|((m.valid && age<=MOTOR_REAR_FEEDBACK_TIMEOUT_MS) ? 64U:0U);
    uint32_t target=float_word(target_valid ? (float)diag.last_control_rpm_x10*.1f : NAN);
    uint32_t steer=float_word(steer_valid ? cmd.steering_rad : NAN);
    uint32_t slow=app_balance_debug.valid ? app_balance_debug.slow_flags : 0U;
    if (auxiliary.have_previous) {
        if (target!=auxiliary.rear_target || (flags&12U)!=auxiliary.rear_state)
            (void)aux_event(1,target,flags,diag.last_control_sequence);
        if (steer!=auxiliary.steer) (void)aux_event(2,steer,flags,0);
        if (slow!=auxiliary.slow) (void)aux_event(3,slow,auxiliary.slow,0);
        if ((uint32_t)app_control_mode!=auxiliary.mode)
            (void)aux_event(4,(uint32_t)app_control_mode,auxiliary.mode,app_fault_flags);
    }
    auxiliary.have_previous=true; auxiliary.rear_target=target; auxiliary.rear_state=flags&12U;
    auxiliary.steer=steer; auxiliary.slow=slow; auxiliary.mode=(uint32_t)app_control_mode;
    if ((capture.tick-1U)%25U==0U) {
        uint32_t w[]={capture.tick,capture.pending.ms,target,
            float_word(speed_valid ? (float)f.rpm_x10*.1f : NAN),age,flags,
            steer,float_word(NAN),cmd.valid ? (uint32_t)(capture.pending.ms-cmd.timestamp_ms):UINT32_MAX};
        (void)aux_push(APP_CAPTURE_MOTION,w,sizeof(w));
    }
    if ((capture.tick-1U)%50U==0U) {
        uint32_t w[]={capture.tick,capture.pending.ms,float_word(app_balance_debug.slow_applied_rad),
            float_word(app_balance_debug.slow_wheel_rad_s),float_word(app_balance_debug.slow_quiet_ms),slow};
        (void)aux_push(APP_CAPTURE_SLOW,w,sizeof(w));
#if APP_EQUILIBRIUM_ENABLE
        if (capture.tuning.equilibrium.mode) {
            const app_equilibrium_debug_t *e=&app_balance_debug.equilibrium;
            uint32_t ew[]={capture.tick,capture.pending.ms,float_word(e->beta_rad),
                float_word(e->body_term_rad),float_word(e->wheel_term_rad),float_word(e->residual_rad),
                float_word(e->target_rad),float_word(e->candidate_rad),float_word(e->applied_rad),
                float_word(e->wheel_lp_rad_s),e->flags};
            (void)aux_push(APP_CAPTURE_EQUILIBRIUM,ew,sizeof(ew));
        }
#endif
#if APP_FAST_BALANCE_ENABLE || APP_EQ_MOVING_ENABLE
        if(capture.tuning.fast_mode || capture.tuning.equilibrium_moving_mode) {
            const app_fast_debug_t *f=&app_balance_debug.fast;
            uint32_t fw[]={capture.tick,capture.pending.ms,float_word(f->beta_rad),
                float_word(f->uncompensated_nm),float_word(f->candidate_nm),float_word(f->applied_nm),
                float_word(f->shadow_total_nm),float_word(f->moving_candidate_rad),
                float_word(f->moving_rate_rad_s),float_word(f->blend),f->flags};
            (void)aux_push(APP_CAPTURE_FAST,fw,sizeof(fw));
        }
#endif
#if APP_MOMENTUM_ENABLE
        const app_momentum_debug_t *m=&app_balance_debug.momentum;
        uint32_t mw[]={capture.tick,capture.pending.ms,float_word(m->mean_rpm),
            float_word(m->trend_rpm_s),float_word(m->positive_margin_rpm),float_word(m->negative_margin_rpm),
            float_word((m->flags&APP_MOMENTUM_OUTWARD) ? m->outward_horizon_s:NAN),float_word(m->gain),
            float_word(m->candidate_rate_rad_s),float_word(m->applied_rate_rad_s),m->flags};
        (void)aux_push(APP_CAPTURE_MOMENTUM,mw,sizeof(mw));
#endif
#if APP_MOVING_BIAS_SHADOW_ENABLE
        const app_moving_bias_debug_t *b=&app_moving_bias_debug;
        uint32_t bw[]={capture.tick,capture.pending.ms,float_word(b->mean_rad_s),
            float_word(b->continuous_lp_rad_s),float_word(b->window_s),float_word(b->covered_turns),
            float_word(b->proposal_rate_rad_s),float_word(b->proposal_delta_rad),
            float_word(b->proposal_reference_rad),b->flags,b->resets};
        (void)aux_push(APP_CAPTURE_MOVING_BIAS,bw,sizeof(bw));
#endif
    }
}
static struct {
    app_capture_perf_t stats;
    uint32_t start, previous;
    bool have_previous;
} perf;

void app_capture_perf_reset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    perf.stats = (app_capture_perf_t){0};
    perf.have_previous = false;
    __set_PRIMASK(mask);
}

app_capture_perf_t app_capture_perf(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_capture_perf_t result = perf.stats;
    result.available = initialized;
    if (result.period_min_cycles == UINT32_MAX) result.period_min_cycles = 0U;
    __set_PRIMASK(mask);
    return result;
}

static void snapshot_motor(debug_sample_t *s)
{
    driver_motor_id_t node = capture.rear ? DRIVER_MOTOR_REAR_WHEEL : DRIVER_MOTOR_REACTION_WHEEL;
    driver_motor_feedback_t motor = driver_motor_feedback[node];
    driver_motor_protocol_feedback_t foc = driver_motor_protocol_feedback[node];
    s->motor_age = motor.valid ? (uint32_t)(HAL_GetTick() - motor.timestamp_ms) : UINT32_MAX;
    s->wheel_rpm = motor.speed_rpm;
    s->flags = (s->flags & ~58U) | (motor.valid ? 2U : 0U) |
        ((motor.valid && s->motor_age <= MOTOR_TIMEOUT_MS) ? 8U : 0U) |
        (motor.enabled ? 16U : 0U) | (motor.fault ? 32U : 0U);
    s->iq_cmd_2ma = (int16_t)(driver_motor_diag.last_control_iq_ma / 2);
    s->tx_seq = driver_motor_diag.last_control_sequence;
    if (capture.rear) {
        driver_motor_diag_t diag;
        driver_motor_get_diag_for(DRIVER_MOTOR_REAR_WHEEL, &diag);
        /* Both speeds use the raw FOC shaft axis, not the body-axis sign. */
        s->rear_target_rpm = (float)diag.last_control_rpm_x10 * 0.1f;
        s->wheel_rpm = (float)foc.rpm_x10 * 0.1f;
        s->iq_cmd_2ma = 0; /* Local rear PI command is not in CAN feedback. */
        s->tx_seq = diag.last_control_sequence;
    }
    s->iq_2ma = (int16_t)(foc.iq_ma / 2);
    s->foc_status = foc.status; s->ilimit = foc.ilimit_ma;
    s->ack_seq = foc.applied_control_sequence;
    s->vq_mv = foc.vq_mv; s->vbus_mv = foc.vbus_mv;
}

bool app_capture_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    initialized = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
    capture.phase = APP_CAPTURE_EMPTY;
    capture.count = 0U;
    capture.queued = capture.dropped = 0U;
    app_capture_perf_reset();
    return initialized;
}

app_capture_status_t app_capture_status(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_capture_status_t status = {capture.phase, capture.count, capture.queued, capture.dropped};
    __set_PRIMASK(mask);
    return status;
}

/* Main-loop lifecycle, sampling only in TIM7; both modes share the buffer. */
static bool start_capture(bool new_imu_only, uint32_t divider, bool stream, bool identify, bool rear)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!initialized || divider == 0U || capture.phase == APP_CAPTURE_RUNNING ||
        capture.phase == APP_CAPTURE_STREAMING || capture.phase == APP_CAPTURE_DRAINING) {
        __set_PRIMASK(mask);
        return false;
    }
    capture.count = 0U;
    capture.queued = capture.dropped = capture.write_index = capture.read_index = 0U;
    memset(&auxiliary,0,sizeof(auxiliary));
    capture.tick = 0U;
    capture.sample_divider = divider;
    capture.divider_count = 0U;
    capture.imu_only = new_imu_only;
    capture.have_tick = capture.have_imu = false;
    capture.period_min = UINT32_MAX;
    capture.period_max = capture.work_max = capture.overruns = capture.repeated = capture.skipped = 0U;
    capture.tuning = *app_balance_current_tuning();
    capture.revision=app_config_revision();
    capture.identify = identify;
    capture.rear = rear;
    capture.identify_profile = app_identify_snapshot().profile;
    capture.filter_mode = app_balance_rate_filter_mode();
    capture.dynamic_mode = app_balance_dynamic_mode();
    __DMB();
    capture.phase = stream ? APP_CAPTURE_STREAMING : APP_CAPTURE_RUNNING;
    __set_PRIMASK(mask);
    return true;
}

bool app_capture_start(bool imu_only, uint32_t divider)
{
    return start_capture(imu_only, divider, false, false, false);
}

bool app_capture_rear_start(void)
{
    /* 100 Hz cache snapshots, 512 points; does not command either motor. */
    return start_capture(false, APP_DEBUG_STREAM_100_DIVIDER, false, false, true);
}

bool app_capture_stream_start(uint32_t divider)
{
    return start_capture(false, divider, true, false, false);
}

bool app_capture_rear_stream_start(uint32_t divider)
{
    return start_capture(false, divider, true, false, true);
}

unsigned app_capture_stream_header_rows(void)
{
    return capture.rear ? 2U : APP_CAPTURE_HEADER_ROWS;
}

bool app_capture_identification_start(void)
{
#if APP_IDENTIFICATION_ENABLE
    return start_capture(false, 1U, true, true, false);
#else
    return false;
#endif
}
bool app_capture_identification(void)
{
#if APP_IDENTIFICATION_ENABLE
    return capture.identify;
#else
    return false;
#endif
}
bool app_capture_moving_start(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    bool ok=app_capture_identification_start();
    if (ok) auxiliary.enabled=true;
    __set_PRIMASK(mask); return ok;
}
bool app_capture_moving(void) { return auxiliary.enabled; }
bool app_capture_mark(uint32_t label_id)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    bool ok=auxiliary.enabled && capture.phase==APP_CAPTURE_STREAMING && aux_event(6,label_id,0,0);
    __set_PRIMASK(mask); return ok;
}
bool app_capture_identification_ready(void)
{
    return app_capture_identification_blocker() == NULL;
}
const char *app_capture_identification_blocker(void)
{
#if !APP_IDENTIFICATION_ENABLE
    return "IDENT_DISABLED";
#else
    if (!capture.identify || capture.phase != APP_CAPTURE_STREAMING) return "CAPTURE_NOT_STREAMING";
    if (capture.sample_divider != 1U) return "CAPTURE_RATE";
    if (capture.dropped) return "CAPTURE_DROPPED";
    if (capture.overruns) return "CONTROL_OVERRUN";
    if (capture.queued >= (APP_DEBUG_SAMPLES*3U+3U)/4U) return "CAPTURE_BACKLOG";
    if (memcmp(&capture.tuning, app_balance_current_tuning(), sizeof(capture.tuning)) != 0) return "TUNING_CHANGED";
    if (capture.identify_profile != app_identify_snapshot().profile) return "PROFILE_CHANGED";
    if (capture.filter_mode != app_balance_rate_filter_mode()) return "FILTER_CHANGED";
    if (capture.dynamic_mode != app_balance_dynamic_mode()) return "DYNAMIC_CHANGED";
    return NULL;
#endif
}

void app_capture_stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_identify_recording(false);
    if (capture.phase == APP_CAPTURE_RUNNING) {
        __DMB();
        capture.phase = capture.count != 0U ? APP_CAPTURE_READY : APP_CAPTURE_EMPTY;
    } else if (capture.phase == APP_CAPTURE_STREAMING) {
        capture.phase = APP_CAPTURE_DRAINING;
    }
    __set_PRIMASK(mask);
}

void app_capture_clear(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_identify_recording(false);
    capture.phase = APP_CAPTURE_EMPTY;
    capture.count = 0U;
    capture.queued = capture.dropped = 0U;
    auxiliary.dropped+=auxiliary.queued; auxiliary.queued=0;
    __set_PRIMASK(mask);
    /* An already submitted UART DMA packet may still finish. */
}

void app_capture_control_begin(void)
{
    if (!initialized) return;
    app_identify_recording(app_capture_identification_ready());
    uint32_t now = DWT->CYCCNT;
    perf.start = now;
    /* Main-loop commands cannot run between begin/end in TIM7. When not
     * recording, only continuous timing remains active. */
    if (capture.phase != APP_CAPTURE_RUNNING && capture.phase != APP_CAPTURE_STREAMING) return;
    capture.pending.tick = ++capture.tick;
    capture.pending.ms = HAL_GetTick();
    capture.pending.cycles = now;
    capture.pending.period = capture.have_tick ? (uint32_t)(now - capture.previous_cycles) : 0U;
    capture.previous_cycles = now;
    capture.have_tick = true;
    /* TIM7 priority 1 cannot be preempted by IMU/CAN publishers. */
    driver_imu_data_t imu = driver_imu_data;
    capture.pending.imu_seq = imu.sequence;
    capture.pending.imu_age = imu.valid ? (uint32_t)(now - imu.publish_cycles) : UINT32_MAX;
    capture.pending.roll = imu.roll_rad;
    capture.pending.rate = imu.roll_rate_rad_s;
    /* Bits 0/1: validity, 2/3: fresh, 4/5: motor enabled/fault.
     * Bit 6 means a new IMU frame in this capture; bit 7 controller ran. */
    capture.pending.flags = (imu.valid ? 1U : 0U) |
        ((imu.valid && (uint32_t)(capture.pending.ms - imu.timestamp_ms) <= IMU_TIMEOUT_MS) ? 4U : 0U);
    capture.start_cycles = DWT->CYCCNT;
}

static void capture_control_end(void)
{
    if (capture.phase != APP_CAPTURE_RUNNING && capture.phase != APP_CAPTURE_STREAMING) return;
    aux_snapshot();
    capture.pending.work = (uint32_t)(DWT->CYCCNT - capture.start_cycles);
    if (capture.pending.period != 0U) {
        if (capture.pending.period < capture.period_min) capture.period_min = capture.pending.period;
        if (capture.pending.period > capture.period_max) capture.period_max = capture.pending.period;
    }
    if (capture.pending.work > capture.work_max) capture.work_max = capture.pending.work;
    if (capture.pending.work >= (SystemCoreClock / 1000U) * CONTROL_PERIOD_MS) ++capture.overruns;
    bool new_imu = (capture.pending.flags & 1U) && (!capture.have_imu || capture.pending.imu_seq != capture.last_imu_seq);
    if (new_imu) {
        if (capture.have_imu) capture.skipped += (uint32_t)(capture.pending.imu_seq - capture.last_imu_seq) - 1U;
        capture.last_imu_seq = capture.pending.imu_seq;
        capture.have_imu = true;
        capture.pending.flags |= 64U;
    } else if (capture.pending.flags & 1U) {
        ++capture.repeated;
    }
    if (capture.imu_only && !new_imu) return;
    /* Timing/IMU counters above still cover every control tick. Long mode
     * retains instantaneous snapshots, not averages or anti-aliased data. */
    if (capture.divider_count != 0U) {
        --capture.divider_count;
        return;
    }
    capture.divider_count = capture.sample_divider - 1U;
    if (capture.phase == APP_CAPTURE_STREAMING && capture.queued == APP_DEBUG_SAMPLES) {
        ++capture.dropped;
        return; /* Control never waits for the consumer or UART. */
    }
    capture.pending.mode = (uint32_t)app_control_mode;
    capture.pending.faults = app_fault_flags;
    capture.pending.torque = app_control_torque_nm;
    capture.pending.roll_ref = app_balance_debug.roll_ref_rad;
    capture.pending.rate_ref = app_balance_debug.rate_ref_rad_s;
    capture.pending.rate_filtered = app_balance_debug.valid ? app_balance_debug.rate_filtered_rad_s : capture.pending.rate;
    capture.pending.filter_valid = app_balance_debug.valid && app_balance_debug.rate_filter_valid;
    capture.pending.rate_slow = app_balance_debug.rate_slow_rad_s;
    capture.pending.nominal_raw = app_balance_debug.nominal_raw_nm;
    capture.pending.dynamic_added = app_balance_debug.dynamic_added_nm;
    capture.pending.dynamic_shadow = app_balance_debug.dynamic_shadow_nm;
    capture.pending.dynamic_roll_ref = app_balance_debug.dynamic_roll_ref_rad;
    capture.pending.dynamic_rate_ref = app_balance_debug.dynamic_rate_ref_rad_s;
    const float nominal[]={app_balance_debug.nominal_limited_nm,app_balance_debug.nominal_roll_ref_rad,
        app_balance_debug.nominal_rate_ref_rad_s,app_balance_speed_pid.integral,app_balance_roll_pid.integral,
        app_balance_rate_pid.integral,app_balance_speed_pid.derivative,app_balance_roll_pid.derivative,app_balance_rate_pid.derivative};
    memcpy(capture.pending.nominal,nominal,sizeof(nominal));
    if(capture.tuning.observer.mode) {
        capture.pending.nominal[3]=app_observer_debug.estimate_rad;
        capture.pending.nominal[4]=app_observer_debug.predicted_rad;
        capture.pending.nominal[5]=app_observer_debug.bias_rad_s;
        capture.pending.nominal[6]=app_observer_debug.innovation_rad;
        capture.pending.nominal[7]=app_observer_debug.correction_rad;
        memcpy(&capture.pending.nominal[8],&app_observer_debug.flags,4);
    } else if(capture.tuning.slow.mode) {
        capture.pending.nominal[3]=app_balance_debug.slow_applied_rad;
        capture.pending.nominal[4]=app_balance_debug.slow_next_rad;
        capture.pending.nominal[5]=app_balance_debug.slow_wheel_rad_s;
        capture.pending.nominal[6]=app_balance_debug.slow_candidate_nm;
        capture.pending.nominal[7]=app_balance_debug.slow_quiet_ms;
        memcpy(&capture.pending.nominal[8],&app_balance_debug.slow_flags,4);
    }
    capture.pending.dynamic_flags = app_balance_debug.valid ? app_balance_debug.dynamic_flags : 0U;
    if (capture.tuning.lqr.mode) {
        /* Schema 8 reuses the diagnostic slots: no larger sample/RAM/wire cost. */
        const app_lqr_debug_t *l=&app_balance_debug.lqr;
        capture.pending.rate_slow=l->previous_nm;
        capture.pending.nominal_raw=l->raw_nm;
        capture.pending.dynamic_added=l->limited_nm;
        capture.pending.dynamic_shadow=l->reference_rad;
        capture.pending.dynamic_roll_ref=l->wheel_rad_s;
        capture.pending.dynamic_rate_ref=l->legacy_nm;
        capture.pending.dynamic_flags=app_balance_debug.valid ? l->flags : 0;
        capture.pending.nominal[0]=app_balance_debug.slow_applied_rad;
        capture.pending.nominal[1]=app_balance_debug.slow_next_rad;
        memcpy(&capture.pending.nominal[2],&app_balance_debug.slow_flags,4);
    }
    if (app_balance_debug.valid) capture.pending.flags |= 128U;
    snapshot_motor(&capture.pending);
    app_identify_snapshot_t ident = app_identify_snapshot();
    capture.pending.ident_run = ident.run_id;
    capture.pending.ident_tick = ident.tick;
    capture.pending.ident_status = ((uint32_t)ident.phase << 3U) |
        ((uint32_t)ident.reason << 6U) | ((uint32_t)ident.profile << 11U);
    capture.pending.ident_base = ident.base_nm;
    capture.pending.ident_requested = ident.requested_nm;
    capture.pending.ident_applied = ident.applied_nm;
    if (capture.phase == APP_CAPTURE_STREAMING) {
        capture.samples[capture.write_index] = capture.pending;
        capture.write_index = (capture.write_index + 1U) % APP_DEBUG_SAMPLES;
        ++capture.count;
        __DMB();
        ++capture.queued;
        return;
    }
    capture.samples[capture.count] = capture.pending;
    ++capture.count;
    if (capture.count == APP_DEBUG_SAMPLES) {
        __DMB();
        capture.phase = APP_CAPTURE_READY;
        app_debug_capture_ready(capture.count);
    }
}

void app_capture_control_end(void)
{
    if (!initialized) return;
    capture_control_end();
    uint32_t span = (uint32_t)(DWT->CYCCNT - perf.start);
    if (perf.have_previous) {
        uint32_t period = (uint32_t)(perf.start - perf.previous);
        if (period < perf.stats.period_min_cycles) perf.stats.period_min_cycles = period;
        if (period > perf.stats.period_max_cycles) perf.stats.period_max_cycles = period;
    } else {
        perf.stats.period_min_cycles = UINT32_MAX;
    }
    perf.previous = perf.start;
    perf.have_previous = true;
    ++perf.stats.ticks;
    if (span > perf.stats.span_max_cycles) perf.stats.span_max_cycles = span;
    if (span >= (SystemCoreClock / 1000U) * CONTROL_PERIOD_MS) ++perf.stats.overruns;
}

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "Binary protocol requires IEEE 754 binary32");

static void binary_u16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value; dst[1] = (uint8_t)(value >> 8);
}
static void binary_u32(uint8_t *dst, uint32_t value)
{
    for (unsigned i = 0; i < 4U; ++i) dst[i] = (uint8_t)(value >> (8U * i));
}
static void binary_f32(uint8_t *dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    binary_u32(dst, bits);
}
static uint32_t binary_crc32(const uint8_t *data, size_t size)
{
    /* CRC-32/ISO-HDLC, compatible with Python zlib.crc32. Nibble table
     * avoids 768 bit-at-a-time iterations per frame with only 64 B of ROM. */
    static const uint32_t table[16] = {
        0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
        0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
        0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
        0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
    };
    uint32_t crc = UINT32_MAX;
    while (size--) {
        crc ^= *data++;
        crc = (crc >> 4) ^ table[crc & 15U];
        crc = (crc >> 4) ^ table[crc & 15U];
    }
    return crc ^ UINT32_MAX;
}
unsigned app_capture_binary_schema(void)
{
    return capture.identify ? (capture.tuning.lqr.mode ? 8U : capture.tuning.observer.mode ? 7U : capture.tuning.slow.mode ? 6U : 5U) : 1U;
}
uint16_t app_capture_binary_frame_bytes(void)
{
    return app_capture_binary_schema() >= 5U ? APP_CAPTURE_DYNAMIC_FRAME_SIZE : APP_CAPTURE_BINARY_FRAME_SIZE;
}
uint16_t app_capture_binary_sample_bytes(void)
{
    return app_capture_binary_schema() >= 5U ? APP_CAPTURE_DYNAMIC_PAYLOAD_SIZE : APP_CAPTURE_BINARY_PAYLOAD_SIZE;
}
void app_capture_binary_frame(uint8_t *frame, uint8_t type,
                              uint32_t sequence, const uint8_t *payload, uint16_t size)
{
    const uint16_t length = app_capture_binary_frame_bytes();
    memset(frame, 0, length);
    memcpy(frame, length == APP_CAPTURE_DYNAMIC_FRAME_SIZE ? "NDB3" : "NDB1", 4U);
    frame[4] = length == APP_CAPTURE_DYNAMIC_FRAME_SIZE ? 3U : 1U; frame[5] = type;
    binary_u16(frame + 6U, size);
    binary_u32(frame + 8U, sequence);
    if (size) memcpy(frame + 12U, payload, size);
    binary_u32(frame + length - 4U, binary_crc32(frame, length - 4U));
}

static void aux_frame(uint8_t *frame,uint8_t type,uint32_t sequence,const uint32_t *w,uint16_t size)
{
    memset(frame,0,APP_CAPTURE_AUX_FRAME_SIZE); memcpy(frame,"NDX1",4);
    frame[4]=1U; frame[5]=type; binary_u16(frame+6,size); binary_u32(frame+8,sequence);
    for (unsigned i=0;i<size/4U;++i) binary_u32(frame+12U+4U*i,w[i]);
    binary_u32(frame+60U,binary_crc32(frame,60));
}
bool app_capture_aux_peek(uint8_t frame[64],uint32_t sequence)
{
    if (!auxiliary.enabled || !auxiliary.queued) return false;
    aux_record_t r=auxiliary.rows[auxiliary.tail];
    aux_frame(frame,r.type,sequence,r.word,r.size); return true;
}
void app_capture_aux_advance(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    if (auxiliary.queued) { auxiliary.tail=(auxiliary.tail+1U)%AUX_QUEUE; --auxiliary.queued; ++auxiliary.sent; }
    __set_PRIMASK(mask);
}
void app_capture_aux_end(uint8_t frame[64],uint32_t sequence)
{
    uint32_t w[]={auxiliary.produced,auxiliary.sent,auxiliary.dropped,auxiliary.suppressed};
    aux_frame(frame,APP_CAPTURE_AUX_END,sequence,w,sizeof(w));
}

static int format_sample(const debug_sample_t *s, char *line, size_t capacity)
{
    if (capture.rear) return snprintf(line, capacity,
        "%lu,%lu,%.6g,%.6g,%ld,%d,%u,%u,%lu,%lu,%u,%u,%u\r\n",
        (unsigned long)s->tick, (unsigned long)s->ms,
        (double)s->rear_target_rpm, (double)s->wheel_rpm, (long)s->iq_2ma * 2L,
        (int)s->vq_mv, (unsigned)s->vbus_mv, (unsigned)s->ilimit,
        (unsigned long)s->motor_age, (unsigned long)s->flags,
        (unsigned)s->foc_status, (unsigned)s->tx_seq, (unsigned)s->ack_seq);
    return snprintf(line, capacity,
        "%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%u,%u,%u,%u,%d,%u\r\n",
        (unsigned long)s->tick, (unsigned long)s->ms, (unsigned long)s->cycles,
        (unsigned long)s->period, (unsigned long)s->work, (unsigned long)s->imu_seq,
        (unsigned long)s->imu_age, (unsigned long)s->motor_age,
        (unsigned long)s->mode, (unsigned long)s->faults, (unsigned long)s->flags,
        (double)s->roll, (double)s->rate, (double)s->wheel_rpm, (double)s->torque,
        (double)s->roll_ref, (double)s->rate_ref,
        (int)s->iq_cmd_2ma * 2, (int)s->iq_2ma * 2, (unsigned)s->foc_status,
        (unsigned)s->ilimit, (unsigned)s->tx_seq, (unsigned)s->ack_seq,
        (int)s->vq_mv, (unsigned)s->vbus_mv);
}

int app_capture_stream_peek(char *line, size_t capacity)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if ((capture.phase != APP_CAPTURE_STREAMING && capture.phase != APP_CAPTURE_DRAINING) || !capture.queued) {
        __set_PRIMASK(mask);
        return 0;
    }
    debug_sample_t sample = capture.samples[capture.read_index];
    __set_PRIMASK(mask);
    return format_sample(&sample, line, capacity);
}

void app_capture_stream_begin_binary(uint8_t payload[24], uint32_t id)
{
    const uint32_t words[] = {id, SystemCoreClock, capture.sample_divider,
        CONTROL_PERIOD_MS, 5U, app_capture_binary_schema()};
    for (unsigned i = 0; i < 6U; ++i) binary_u32(payload + 4U * i, words[i]);
}

bool app_capture_stream_peek_binary(uint8_t *payload)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if ((capture.phase != APP_CAPTURE_STREAMING && capture.phase != APP_CAPTURE_DRAINING) || !capture.queued) {
        __set_PRIMASK(mask);
        return false;
    }
    debug_sample_t s = capture.samples[capture.read_index];
    __set_PRIMASK(mask);
    const uint32_t words[] = {s.tick, s.ms, s.cycles, s.period, s.work, s.imu_seq,
        s.imu_age, s.motor_age, s.mode, s.faults, s.flags};
    const float floats[] = {s.roll, s.rate, s.wheel_rpm, s.torque, s.roll_ref, s.rate_ref};
    const uint16_t shorts[] = {(uint16_t)s.iq_cmd_2ma, (uint16_t)s.iq_2ma,
        s.foc_status, s.ilimit, s.tx_seq, s.ack_seq, (uint16_t)s.vq_mv, s.vbus_mv};
    if (capture.identify) {
        const uint32_t ident_words[] = {s.tick, s.ms, s.imu_seq, 0U, s.motor_age,
            s.ident_run, s.ident_tick, s.ident_status | (s.mode & 7U) |
            ((s.flags & 255U) << 16U) | ((s.faults & 127U) << 24U) |
            (s.filter_valid ? 0x80000000U : 0U)};
        const float ident_floats[] = {s.roll, s.rate, s.wheel_rpm, s.ident_base,
            s.ident_requested, s.ident_applied, s.torque, s.roll_ref, s.rate_ref};
        for (unsigned i=0; i<8U; ++i) binary_u32(payload+i*4U, ident_words[i]);
        /* schema 3: replaces imu_age word with filtered gyro, explicitly named. */
        binary_f32(payload+12U, s.rate_filtered);
        for (unsigned i=0; i<9U; ++i) binary_f32(payload+32U+i*4U, ident_floats[i]);
        for (unsigned i=0; i<8U; ++i) binary_u16(payload+68U+i*2U, shorts[i]);
        if (app_capture_binary_schema() >= 5U) {
            const float extra[] = {s.rate_slow, s.nominal_raw, s.dynamic_added,
                s.dynamic_shadow, s.dynamic_roll_ref, s.dynamic_rate_ref};
            for (unsigned i=0; i<6U; ++i) binary_f32(payload+84U+i*4U, extra[i]);
            binary_u32(payload+108U, s.dynamic_flags);
            for(unsigned i=0;i<9;++i) binary_f32(payload+112U+4U*i,s.nominal[i]);
            if(app_capture_binary_schema()==8U) {
                uint32_t sf; memcpy(&sf,&s.nominal[2],4); binary_u32(payload+120U,sf);
            }
            if(app_capture_binary_schema()==6U || app_capture_binary_schema()==7U || app_capture_binary_schema()==8U) {
                uint32_t sf; memcpy(&sf,&s.nominal[8],4); binary_u32(payload+144U,sf);
            }
        }
        return true;
    }
    for (unsigned i = 0; i < 11U; ++i) binary_u32(payload + i * 4U, words[i]);
    for (unsigned i = 0; i < 6U; ++i) binary_f32(payload + 44U + i * 4U, floats[i]);
    for (unsigned i = 0; i < 8U; ++i) binary_u16(payload + 68U + i * 2U, shorts[i]);
    return true;
}

void app_capture_stream_end_binary(uint8_t payload[48], uint32_t id, bool cancelled)
{
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    /* Caller stops sampling first. Submitted samples include the UART-owned
     * pending slot; FIFO ordering puts them before END. Capture-buffered
     * samples are reported separately on cancellation. */
    const uint32_t words[] = {id, cancelled ? 1U : 0U,
        capture.count - capture.queued, capture.dropped, capture.tick,
        capture.period_min == UINT32_MAX ? 0U : capture.period_min,
        capture.period_max, capture.work_max, capture.overruns,
        uart.uart_errors, uart.tx_aborts, capture.queued};
    for (unsigned i = 0; i < 12U; ++i) binary_u32(payload + i * 4U, words[i]);
}

void app_capture_stream_advance(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (capture.queued) {
        capture.read_index = (capture.read_index + 1U) % APP_DEBUG_SAMPLES;
        --capture.queued;
    }
    __set_PRIMASK(mask);
}

void app_capture_stream_finish(void)
{
    if (capture.phase == APP_CAPTURE_DRAINING && capture.queued == 0U)
        capture.phase = APP_CAPTURE_DONE;
}

static int format_stream_footer(uint32_t row, char *line, size_t capacity)
{
    if (capture.phase != APP_CAPTURE_DRAINING || capture.queued != 0U) return 0;
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (row == 0U) return snprintf(line, capacity,
        "# stream_end samples=%lu dropped=%lu ticks=%lu period_min_cycles=%lu period_max_cycles=%lu work_max_cycles=%lu overruns=%lu uart_errors=%lu tx_aborts=%lu\r\n",
        (unsigned long)capture.count, (unsigned long)capture.dropped, (unsigned long)capture.tick,
        (unsigned long)(capture.period_min == UINT32_MAX ? 0U : capture.period_min),
        (unsigned long)capture.period_max, (unsigned long)capture.work_max,
        (unsigned long)capture.overruns, (unsigned long)uart.uart_errors, (unsigned long)uart.tx_aborts);
    return row == 1U ? snprintf(line, capacity, "# end\r\n") : 0;
}

int app_capture_format_row(uint32_t row, char *line, size_t capacity)
{
    bool stream = capture.phase == APP_CAPTURE_STREAMING || capture.phase == APP_CAPTURE_DRAINING;
    if (capture.rear) {
        if (!stream && (capture.phase != APP_CAPTURE_READY || row > capture.count + 2U)) return 0;
        if (stream && row >= 2U) return format_stream_footer(row - 2U, line, capacity);
        if (stream && row == 0U) return snprintf(line, capacity,
            "# rear_stream_v1 source=can_cache axis=foc_shaft sample_ms=%lu target=last_transmitted_speed repeated_feedback=possible\r\n",
            (unsigned long)(capture.sample_divider * CONTROL_PERIOD_MS));
        if (row == 0U) return snprintf(line, capacity,
            "# rear_capture_v1 source=can_cache axis=foc_shaft samples=%lu sample_ms=%lu target=last_transmitted_speed repeated_feedback=possible\r\n",
            (unsigned long)capture.count, (unsigned long)(capture.sample_divider * CONTROL_PERIOD_MS));
        if (row == 1U) return snprintf(line, capacity,
            "tick,ms,target_rpm,rpm,iq_ma,vq_mv,vbus_mv,limit_ma,feedback_age_ms,flags,foc_status,tx_seq,ack_seq\r\n");
        if (row == capture.count + 2U) return snprintf(line, capacity, "# end\r\n");
        return format_sample(&capture.samples[row - 2U], line, capacity);
    }
    if(row>=3U && row<APP_CAPTURE_HEADER_ROWS-1U) return app_capture_config_meta(row-3U,line,capacity);
    if(row>=APP_CAPTURE_HEADER_ROWS-1U) row-=APP_CAPTURE_HEADER_ROWS-4U;
    if (!stream && (capture.phase != APP_CAPTURE_READY || row > capture.count + 4U)) return 0;
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (row == 0U) {
        if (stream) return snprintf(line, capacity,
            "# %s can_protocol=5 clock_hz=%lu imu_only=0 divider=%lu control_period_ms=%lu dynamic_mode=%u dynamic_version=%u rate_filter_mode=%u config_version=%u\r\n",
            capture.identify ? "identify_stream_v1" : "debug_stream_v1",
            (unsigned long)SystemCoreClock, (unsigned long)capture.sample_divider,
            (unsigned long)CONTROL_PERIOD_MS,capture.dynamic_mode,APP_DYNAMIC_VERSION,capture.filter_mode,APP_CONFIG_VERSION);
        int length = snprintf(line, capacity,
            "# debug_v3 can_protocol=5 clock_hz=%lu samples=%lu imu_only=%u divider=%lu control_period_ms=%lu period_min_cycles=%lu period_max_cycles=%lu work_max_cycles=%lu overruns=%lu repeated=%lu skipped=%lu uart_errors=%lu tx_aborts=%lu rx_dropped=%lu dynamic_mode=%u dynamic_version=%u rate_filter_mode=%u config_version=%u\r\n",
            (unsigned long)SystemCoreClock, (unsigned long)capture.count, capture.imu_only ? 1U : 0U,
            (unsigned long)capture.sample_divider, (unsigned long)CONTROL_PERIOD_MS,
            (unsigned long)(capture.period_min == UINT32_MAX ? 0U : capture.period_min),
            (unsigned long)capture.period_max, (unsigned long)capture.work_max, (unsigned long)capture.overruns,
            (unsigned long)capture.repeated, (unsigned long)capture.skipped,
            (unsigned long)uart.uart_errors, (unsigned long)uart.tx_aborts,
            (unsigned long)uart.rx_dropped_bytes,capture.dynamic_mode,APP_DYNAMIC_VERSION,capture.filter_mode,APP_CONFIG_VERSION);
        return length;
    }
    if (row == 1U) {
        int length = snprintf(line, capacity,
            "# motor_config reaction_sign=%d iq_ma_per_nm=%.9g ilimit_ma=%u slew_ma_s=%lu arm_deg=%.6g fall_deg=%.6g arm_rpm=%.6g trip_rpm=%.6g\r\n",
            MOTOR_REACTION_SIGN, (double)MOTOR_IQ_MA_PER_NM, (unsigned)MOTOR_RUN_ILIMIT_MA,
            (unsigned long)MOTOR_IQ_SLEW_MA_S, (double)BALANCE_ARM_ROLL_RAD * 57.2957795,
            (double)BALANCE_FALL_ROLL_RAD * 57.2957795, (double)WHEEL_ARM_SPEED_RPM,
            (double)WHEEL_TRIP_SPEED_RPM);
        return length;
    }
    if (row == 2U) {
        const app_balance_tuning_t *t = &capture.tuning;
        int length = snprintf(line, capacity,
            "# tuning speed_kp=%.9g speed_ki=%.9g speed_kd=%.9g speed_limit_rad=%.9g roll_kp=%.9g roll_ki=%.9g roll_kd=%.9g roll_limit_rad_s=%.9g rate_kp=%.9g rate_ki=%.9g rate_kd=%.9g rate_limit_nm=%.9g upright_rad=%.9g ref_limit_rad=%.9g\r\n",
            (double)t->loop[0].kp, (double)t->loop[0].ki, (double)t->loop[0].kd, (double)t->loop[0].output_limit,
            (double)t->loop[1].kp, (double)t->loop[1].ki, (double)t->loop[1].kd, (double)t->loop[1].output_limit,
            (double)t->loop[2].kp, (double)t->loop[2].ki, (double)t->loop[2].kd, (double)t->loop[2].output_limit,
            (double)t->upright_rad, (double)t->roll_reference_limit_rad);
        return length;
    }
    if (row == 3U) {
        if (capture.identify) return snprintf(line, capacity,
            "tick,ms,imu_seq,rate_filtered_rad_s,motor_age_ms,run_id,ident_tick,mode,ident_phase,ident_reason,ident_profile,flags,faults,filter_valid,roll_rad,rate_rad_s,wheel_rpm,base_nm,requested_nm,applied_nm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,foc_status,ilimit_ma,tx_seq,ack_seq,vq_mv,vbus_mv%s\r\n",
            app_capture_binary_schema() == 8U ? ",lqr_previous_nm,lqr_raw_nm,lqr_limited_nm,lqr_reference_rad,lqr_wheel_rad_s,lqr_legacy_nm,lqr_flags,slow_applied_rad,slow_next_rad,slow_flags,observer_estimate_rad,observer_predicted_rad,observer_bias_rad_s,observer_innovation_rad,observer_correction_rad,observer_flags" :
            app_capture_binary_schema() == 7U ? ",rate_slow_rad_s,nominal_raw_nm,dynamic_added_nm,dynamic_shadow_nm,dynamic_roll_ref_rad,dynamic_rate_ref_rad_s,dynamic_flags,nominal_limited_nm,nominal_roll_ref_rad,nominal_rate_ref_rad_s,observer_estimate_rad,observer_predicted_rad,observer_bias_rad_s,observer_innovation_rad,observer_correction_rad,observer_flags" :
            app_capture_binary_schema() == 6U ? ",rate_slow_rad_s,nominal_raw_nm,dynamic_added_nm,dynamic_shadow_nm,dynamic_roll_ref_rad,dynamic_rate_ref_rad_s,dynamic_flags,nominal_limited_nm,nominal_roll_ref_rad,nominal_rate_ref_rad_s,slow_applied_rad,slow_next_rad,slow_wheel_rad_s,slow_candidate_nm,slow_quiet_ms,slow_flags" :
            app_capture_binary_schema() == 5U ? ",rate_slow_rad_s,nominal_raw_nm,dynamic_added_nm,dynamic_shadow_nm,dynamic_roll_ref_rad,dynamic_rate_ref_rad_s,dynamic_flags,nominal_limited_nm,nominal_roll_ref_rad,nominal_rate_ref_rad_s,speed_i,angle_i,rate_i,speed_d,angle_d,rate_d" : "");
        return snprintf(line, capacity, "tick,ms,cycles,period_cycles,work_cycles,imu_seq,imu_age_cycles,motor_age_ms,mode,faults,flags,roll_rad,rate_rad_s,wheel_rpm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,foc_status,ilimit_ma,tx_seq,ack_seq,vq_mv,vbus_mv\r\n");
    }
    if (stream) {
        return format_stream_footer(row - 4U, line, capacity);
    }
    if (row < capture.count + 4U) {
        return format_sample(&capture.samples[row - 4U], line, capacity);
    }
    return snprintf(line, capacity, "# end\r\n");
}

int app_capture_config_meta(unsigned row,char *line,size_t capacity)
{
    const app_balance_tuning_t *c=&capture.tuning;
    app_lqr_coefficients_t gains=app_balance_lqr_coefficients(c);
    if(row<APP_CONFIG_META_ROWS) return app_config_format(c,capture.revision,row,line,capacity);
    if(row==APP_CONFIG_META_ROWS+2U) return snprintf(line,capacity,
        "# lqr algorithm=" APP_LQR_ALGORITHM " mode=%u sample_ms=2 memory=%.12g angle=%.12g rate=%.12g wheel=%.12g state=clipped_candidate injection=external reference=trim_plus_slow\r\n",
        (unsigned)c->lqr.mode,(double)gains.memory,(double)gains.angle,(double)gains.rate,(double)gains.wheel);
    bool dynamic=row==APP_CONFIG_META_ROWS+1U;
    float t=tanf(3.14159265359f*(dynamic ? c->dynamic.cutoff_hz : c->filter.cutoff_hz)*.002f);
    float b=t/(1+t),a=(1-t)/(1+t);
    if(dynamic) return snprintf(line,capacity,
        "# dynamic version=2 mode=%u k=%.9g w=%.9g rate_high=%.9g rate_low=%.9g rate_add=%.9g cutoff_hz=%.9g sample_ms=2 b=%.12g a=%.12g source=rate_lp limits=cascade_and_total persistent=save_required\r\n",
        capture.dynamic_mode,(double)c->dynamic.k,(double)c->dynamic.w,(double)c->dynamic.rate_high,
        (double)c->dynamic.rate_low,(double)(c->dynamic.rate_low-c->dynamic.rate_high),(double)c->dynamic.cutoff_hz,(double)b,(double)a);
    return snprintf(line,capacity,"# rate_filter version=2 mode=%u cutoff_hz=%.9g sample_ms=2 method=bilinear b=%.12g a=%.12g protection=raw\r\n",capture.filter_mode,(double)c->filter.cutoff_hz,(double)b,(double)a);
}

int app_capture_identification_meta(uint32_t row, char *line, size_t capacity)
{
#if !APP_IDENTIFICATION_ENABLE
    (void)row; (void)line; (void)capacity;
    return 0;
#else
    if (!capture.identify) return 0;
    if(row==2U) return app_capture_config_meta(APP_CONFIG_META_ROWS,line,capacity);
    if(row==3U) return app_capture_config_meta(APP_CONFIG_META_ROWS+1U,line,capacity);
    if (row == 0U) return snprintf(line, capacity,
        "# identify version=%u profile=%u peak_bound_nm=%.9g baseline_ticks=%u heartbeat_ms=%u roll_limit_rad=%.9g rate_limit_rad_s=%.9g speed_limit_rpm=%.9g base_limit_nm=%.9g baseline_std_rad=%.9g baseline_rate_rms=%.9g\r\n",
        IDENT_VERSION, capture.identify_profile, (double)app_identify_amplitude(capture.identify_profile),
        IDENT_BASELINE_TICKS, IDENT_HEARTBEAT_MS, (double)IDENT_ROLL_LIMIT_RAD,
        (double)IDENT_RATE_LIMIT_RAD_S, (double)IDENT_SPEED_LIMIT_RPM,
        (double)IDENT_BASE_TORQUE_LIMIT_NM, (double)IDENT_BASELINE_STD_RAD, (double)IDENT_BASELINE_RATE_RMS);
    if (row == 1U && capture.identify_profile == 21U) return snprintf(line, capacity,
        "# identify_wave version=5 kind=amplitude_blocks period_ticks=10000 bins=11 order=AABB tone_peaks_nm=0.006,0.018,0.018,0.006 scale=1/1.00001 starts_ticks=10000,51000,92000,133000 tone_ticks=31000 background_ticks=10000 total_ticks=174000 cycles=3 ramp_ticks=1000 discard_cycles=1 envelope=smoothstep phase_origin=block_start\r\n");
    if (row == 1U && capture.identify_profile >= 17U) return snprintf(line, capacity,
        "# identify_wave version=4 kind=phase_blocks period_ticks=10000 bins=%u order=%s tone_peak_nm=%s scale=1/1.00001 starts_ticks=10000,51000 tone_ticks=31000 background_ticks=10000 total_ticks=92000 cycles=3 ramp_ticks=1000 discard_cycles=1 envelope=smoothstep phase_origin=block_start\r\n",
        (capture.identify_profile==17U || capture.identify_profile==19U) ? 11U : 14U,
        (capture.identify_profile==19U || capture.identify_profile==20U) ? "BA" : "AB",
        capture.identify_profile==22U ? "0.018" : "0.006");
    if (row == 1U && capture.identify_profile >= 13U) return snprintf(line, capacity,
        "# identify_wave version=3 period_ticks=10000 bins=11,%u phase_rad=0,0 scale=weighted tone_peaks_nm=0.006,%s cycles=%u ramp_ticks=1000 edge_ticks=10 pulse_ticks=120 rest_ticks=10000 envelope=smoothstep\r\n",
        (capture.identify_profile==13U || capture.identify_profile==15U) ? 32U : 44U,
        capture.identify_profile>=15U ? "0.009" : "0.006",IDENT_FOCUSED_CYCLES);
    if (row == 1U && capture.identify_profile >= 11U) return snprintf(line, capacity,
        "# identify_wave version=2 period_ticks=10000 bins=11,14,60 phase_rad=%s scale=1/3 tone_peak_nm=0.006 cycles=%u ramp_ticks=1000 edge_ticks=10 pulse_ticks=120 rest_ticks=10000 envelope=smoothstep\r\n",
        capture.identify_profile == 12U ? "1.5707963268,0,3.1415926536" : "0,2.0943951024,4.1887902048",
        IDENT_FOCUSED_CYCLES);
    if (row == 1U) return snprintf(line, capacity,
        "# identify_wave version=1 period_ticks=10000 bins=4,6,9,11,14,18,24,32,44,60 phase_A=pi*i*(i-1)/10 phase_B=A+2*pi*((7*i+3)mod11)/11 scale=1/10.01 cycles=4 ramp_ticks=1000 edge_ticks=10 pulse_ticks=120 rest_ticks=10000 envelope=smoothstep\r\n");
    return 0;
#endif
}
