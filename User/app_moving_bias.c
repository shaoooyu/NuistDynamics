#include "app_moving_bias.h"
#include "config.h"
#include <math.h>
#include <stddef.h>

app_moving_bias_debug_t app_moving_bias_debug;
#if APP_MOVING_BIAS_SHADOW_ENABLE
/* 25 Hz integration buckets, 10.24 s history, 3072 bytes. The 500 Hz owner
 * integrates all inputs. Only a trailing bucket boundary is interpolated.
 * Two turns at the supported minimum 15 rpm need 8 s, below this capacity. */
#define BIAS_CAPACITY 256U
#define BIAS_BUCKET_MS 40U
#define BIAS_SETTLE_MS 1000U
#define BIAS_MIN_RPM 15.0f
#define BIAS_MAX_RPM 60.0f
#define BIAS_ACTUAL_MIN_RPM 2.0f
#define BIAS_MAX_WINDOW_S 10.0
typedef struct { float turns, area, seconds; } bias_bucket_t;
static bias_bucket_t history[BIAS_CAPACITY];
static unsigned head, count, pending_ms;
static float pending_turns, pending_area, previous_rpm, previous_wheel;
/* Bounded rolling sums, no ever-growing absolute phase or integrated area.
 * Double sums at 25 Hz prevent cancellation drift during long sessions. */
static double turns, area, seconds;
static float target, reference, lp, lp_alpha, lp_cutoff;
static uint32_t settling_ms;
static bool have_target, have_previous, lp_valid, reference_seeded;
static bool moving_selected;
static uint32_t stopped_ms;

static void clear_history(void)
{
    if (count || pending_ms || reference_seeded) ++app_moving_bias_debug.resets;
    head=count=pending_ms=0; pending_turns=pending_area=0;
    turns=area=seconds=0; have_previous=reference_seeded=false;
}
static void remove_oldest(void)
{
    const bias_bucket_t *b=&history[head];
    turns-=b->turns; area-=b->area; seconds-=b->seconds;
    head=(head+1U)%BIAS_CAPACITY; --count;
}
static float bound(float x,float lo,float hi) { return fmaxf(lo,fminf(hi,x)); }
#endif

void app_moving_bias_reset(void)
{
    app_moving_bias_debug=(app_moving_bias_debug_t){.mean_rad_s=NAN,.continuous_lp_rad_s=NAN};
#if APP_MOVING_BIAS_SHADOW_ENABLE
    clear_history(); app_moving_bias_debug.resets=0;
    have_target=lp_valid=false; target=reference=lp=0; settling_ms=0;
    moving_selected=false; stopped_ms=0;
    app_moving_bias_debug.flags=APP_BIAS_ENABLED;
#endif
}

void app_moving_bias_update(const app_moving_bias_input_t *in,
                            const app_balance_tuning_t *c,uint32_t dt_ms)
{
#if !APP_MOVING_BIAS_SHADOW_ENABLE
    (void)in; (void)c; (void)dt_ms;
#else
    uint32_t f=APP_BIAS_ENABLED;
    app_moving_bias_debug.proposal_rate_rad_s=0;
    if (!in || !c || dt_ms!=CONTROL_PERIOD_MS || !isfinite(in->wheel_rad_s) ||
        !isfinite(in->actual_reference_rad) || !isfinite(c->slow.ki) || c->slow.ki<0 ||
        !isfinite(c->slow.cutoff_hz) || c->slow.cutoff_hz<=0 ||
        !isfinite(c->slow.limit_rad) || c->slow.limit_rad<0 ||
        !isfinite(c->slow.slew_rad_s) || c->slow.slew_rad_s<0 ||
        !isfinite(c->upright_rad) || !isfinite(c->roll_reference_limit_rad) ||
        c->roll_reference_limit_rad<=0) {
        app_moving_bias_reset();
        app_moving_bias_debug.flags=f|(dt_ms!=CONTROL_PERIOD_MS ? APP_BIAS_BAD_TIME : APP_BIAS_BAD_INPUT);
        return;
    }
    const float dt=dt_ms*.001f;
#if APP_MOVING_REFERENCE_ENABLE
    /* Latch from commanded motion through coast-down. Missing rear feedback
     * cannot falsely classify a moving vehicle as stationary. */
    bool stopped=in->rear_valid && isfinite(in->rear_rpm) && fabsf(in->rear_rpm)<=2.0f &&
        ((!in->rear_enabled && !in->rear_output_enabled) ||
         (in->rear_enabled && isfinite(in->target_rpm) && fabsf(in->target_rpm)<.05f));
    if (in->rear_enabled && (!isfinite(in->target_rpm) || fabsf(in->target_rpm)>=.05f)) moving_selected=true;
    if ((in->rear_output_enabled && !in->rear_enabled) ||
        (in->rear_valid && isfinite(in->rear_rpm) && fabsf(in->rear_rpm)>2.0f))
        moving_selected=true;
    if (moving_selected) {
        stopped_ms=stopped ? stopped_ms+dt_ms : 0;
        if (stopped_ms>=1000U) moving_selected=false;
    } else stopped_ms=0;
    if (moving_selected) f|=APP_BIAS_CONTROL_SELECTED;
    if (in->rear_fault) f|=APP_BIAS_REAR_FAULT;
    if (!in->rear_output_enabled) f|=APP_BIAS_OUTPUT_OFF;
    /* Fault status cannot hide invalid speed feedback in telemetry, including
     * when output is off. Only trustworthy speed can establish standstill. */
    if (!in->rear_valid || !isfinite(in->rear_rpm)) f|=APP_BIAS_REAR_INVALID;
#endif
    /* Continuous comparison LP survives ordinary MOTION/SETTLING gates. */
    if (!lp_valid || lp_cutoff!=c->slow.cutoff_hz) {
        lp_alpha=-expm1f(-6.28318530718f*c->slow.cutoff_hz*dt);
        lp_cutoff=c->slow.cutoff_hz;
    }
    if (!lp_valid) { lp=in->wheel_rad_s; lp_valid=true; }
    else lp+=lp_alpha*(in->wheel_rad_s-lp);
    app_moving_bias_debug.continuous_lp_rad_s=lp; f|=APP_BIAS_LP_VALID;
    if (!in->rear_enabled) { f|=APP_BIAS_REAR_OFF; have_target=false; }
    else if (!in->rear_valid || !isfinite(in->rear_rpm) || !isfinite(in->target_rpm)) {
        f|=APP_BIAS_REAR_INVALID; have_target=false;
    } else {
        if (!have_target || fabsf(in->target_rpm-target)>.05f) {
            clear_history(); target=in->target_rpm; have_target=true; settling_ms=BIAS_SETTLE_MS;
        }
        float speed=fabsf(in->rear_rpm),goal=fabsf(in->target_rpm);
        float actual_min=APP_MOVING_REFERENCE_ENABLE ? BIAS_ACTUAL_MIN_RPM : BIAS_MIN_RPM;
        if (speed<actual_min || speed>BIAS_MAX_RPM || goal<BIAS_MIN_RPM ||
            goal>BIAS_MAX_RPM || in->rear_rpm*in->target_rpm<=0) f|=APP_BIAS_SPEED_RANGE;
#if APP_MOVING_REFERENCE_ENABLE
        if (fabsf(in->rear_rpm-in->target_rpm)>fmaxf(2.0f,.15f*goal)) f|=APP_BIAS_TRACKING;
        /* Hold integration outside the wider tracking band, but do not throw
         * away valid phase history on a single speed-error sample. */
        if (fabsf(in->rear_rpm-in->target_rpm)>fmaxf(4.0f,.25f*goal)) f|=APP_BIAS_TRACKING_HOLD;
#endif
        if (settling_ms) {
            f|=APP_BIAS_SETTLING;
            settling_ms=settling_ms>dt_ms ? settling_ms-dt_ms : 0;
        }
    }
    if (in->guarded) f|=APP_BIAS_GUARDED;
    if (f&(APP_BIAS_REAR_OFF|APP_BIAS_REAR_INVALID|APP_BIAS_SPEED_RANGE|APP_BIAS_SETTLING|APP_BIAS_GUARDED|APP_BIAS_REAR_FAULT|APP_BIAS_OUTPUT_OFF)) {
        clear_history();
        app_moving_bias_debug.mean_rad_s=NAN;
        app_moving_bias_debug.window_s=app_moving_bias_debug.covered_turns=0;
        reference=in->actual_reference_rad;
    } else {
        const float rpm=fabsf(in->rear_rpm);
        pending_turns+=(have_previous ? .5f*(rpm+previous_rpm) : rpm)*dt/60.0f;
        pending_area+=(have_previous ? .5f*(in->wheel_rad_s+previous_wheel) : in->wheel_rad_s)*dt;
        previous_rpm=rpm; previous_wheel=in->wheel_rad_s; have_previous=true;
        pending_ms+=dt_ms;
        if (pending_ms>=BIAS_BUCKET_MS) {
#if APP_MOVING_REFERENCE_ENABLE
            /* Retain a bounded rolling history at slow actual speeds. No
             * ever-growing window, nor complete reset on capacity pressure. */
            if (count==BIAS_CAPACITY) remove_oldest();
#endif
            if (count==BIAS_CAPACITY) { clear_history(); f|=APP_BIAS_OVERFLOW; }
            else {
                bias_bucket_t b={pending_turns,pending_area,pending_ms*.001f};
                history[(head+count)%BIAS_CAPACITY]=b; ++count;
                turns+=b.turns; area+=b.area; seconds+=b.seconds;
                pending_ms=0; pending_turns=pending_area=0;
                while (count>1U && turns-history[head].turns>=2.0) remove_oldest();
#if APP_MOVING_REFERENCE_ENABLE
                while (count>1U && seconds-history[head].seconds>=BIAS_MAX_WINDOW_S) remove_oldest();
#endif
            }
            if (turns>=2.0 && count) {
                const bias_bucket_t *b=&history[head];
                double excess=(turns-2.0)/b->turns;
                double window=seconds-excess*b->seconds;
                app_moving_bias_debug.mean_rad_s=(!APP_MOVING_REFERENCE_ENABLE || window<=BIAS_MAX_WINDOW_S) ?
                    (float)((area-excess*b->area)/window) : NAN;
                app_moving_bias_debug.window_s=(float)window;
                app_moving_bias_debug.covered_turns=2;
            } else {
                app_moving_bias_debug.mean_rad_s=NAN;
                app_moving_bias_debug.window_s=(float)seconds;
                app_moving_bias_debug.covered_turns=(float)turns;
            }
        }
#if APP_MOVING_REFERENCE_ENABLE
        if (!isfinite(app_moving_bias_debug.mean_rad_s) && app_moving_bias_debug.window_s>=BIAS_MAX_WINDOW_S)
            f|=APP_BIAS_WINDOW_OLD;
#endif
        if (isfinite(app_moving_bias_debug.mean_rad_s)) {
            f|=APP_BIAS_CYCLE_VALID;
            if (!reference_seeded) { reference=in->actual_reference_rad; reference_seeded=true; }
            if (c->slow.mode==0 || (c->dynamic.mode!=2 && c->lqr.mode!=2)) f|=APP_BIAS_SLOW_OFF;
            else {
                float velocity=-c->slow.ki*app_moving_bias_debug.mean_rad_s;
                float bounded=bound(velocity,-c->slow.slew_rad_s,c->slow.slew_rad_s);
                app_moving_bias_debug.proposal_rate_rad_s=bounded;
                if (bounded!=velocity) f|=APP_BIAS_SLEW;
                if (in->proposal_allowed && !APP_MOVING_REFERENCE_ENABLE) {
                    float proposed=reference+bounded*dt;
                    float lo=fmaxf(-c->slow.limit_rad,-c->roll_reference_limit_rad-c->upright_rad);
                    float hi=fminf(c->slow.limit_rad,c->roll_reference_limit_rad-c->upright_rad);
                    reference=bound(proposed,lo,hi); f|=APP_BIAS_INTEGRATING;
                    if (proposed!=reference) f|=APP_BIAS_LIMIT;
                } else f|=APP_BIAS_GATE_CLOSED;
            }
        } else { f|=APP_BIAS_WARMUP; reference=in->actual_reference_rad; }
    }
    app_moving_bias_debug.proposal_reference_rad=reference;
    app_moving_bias_debug.proposal_delta_rad=reference-in->actual_reference_rad;
    app_moving_bias_debug.flags=f;
#endif
}

bool app_moving_bias_update_allowed(void)
{
#if APP_MOVING_REFERENCE_ENABLE
    const uint32_t f=app_moving_bias_debug.flags;
    return (f&(APP_BIAS_CONTROL_SELECTED|APP_BIAS_CYCLE_VALID))==
           (APP_BIAS_CONTROL_SELECTED|APP_BIAS_CYCLE_VALID) &&
           !(f&(APP_BIAS_TRACKING_HOLD|APP_BIAS_REAR_FAULT|APP_BIAS_OUTPUT_OFF));
#else
    return false;
#endif
}

void app_moving_bias_feedback(const app_balance_debug_t *b, bool guarded)
{
#if APP_MOVING_REFERENCE_ENABLE
    uint32_t f=app_moving_bias_debug.flags;
    if (guarded) {
        clear_history();
        app_moving_bias_debug.mean_rad_s=NAN;
        app_moving_bias_debug.window_s=app_moving_bias_debug.covered_turns=0;
        f=(f & ~(APP_BIAS_CYCLE_VALID|APP_BIAS_WARMUP))|APP_BIAS_GUARDED;
    }
    f &= ~(APP_BIAS_INTEGRATING|APP_BIAS_GATE_CLOSED|APP_BIAS_SLEW|APP_BIAS_LIMIT|APP_BIAS_SLOW_OFF|APP_BIAS_CONTROL_ON);
    if (!(b->slow_flags&APP_SLOW_VALID)) f|=APP_BIAS_SLOW_OFF;
    if ((f&APP_BIAS_CONTROL_SELECTED) && (b->slow_flags&APP_SLOW_ON)) f|=APP_BIAS_CONTROL_ON;
    bool admitted=app_moving_bias_update_allowed() && (f&APP_BIAS_CYCLE_VALID) &&
        (b->slow_flags&APP_SLOW_UPDATING) && !guarded;
    if (admitted) f|=APP_BIAS_INTEGRATING;
    else f|=APP_BIAS_GATE_CLOSED;
    if (b->slow_flags&APP_SLOW_SLEW) f|=APP_BIAS_SLEW;
    if (b->slow_flags&APP_SLOW_LIMIT) f|=APP_BIAS_LIMIT;
    /* Report the realized next-state rate, including amplitude projection.
     * reference was anchored to previous shared state, not a second integral. */
    app_moving_bias_debug.proposal_rate_rad_s=admitted ?
        (b->slow_next_rad-reference)/(CONTROL_PERIOD_MS*.001f) : 0;
    reference=b->slow_next_rad;
    app_moving_bias_debug.proposal_reference_rad=b->slow_next_rad;
    app_moving_bias_debug.proposal_delta_rad=admitted ? b->slow_next_rad-b->slow_applied_rad : 0;
    /* In slow shadow, applied=0; report proposed state, but not an applied increment. */
    if (!(b->slow_flags&APP_SLOW_ON)) app_moving_bias_debug.proposal_delta_rad=0;
    app_moving_bias_debug.flags=f;
#else
    (void)b; (void)guarded;
#endif
}
