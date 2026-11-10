#include "app_observer.h"
#include "config.h"
#include <math.h>

app_observer_debug_t app_observer_debug;
static float estimate_rad, bias_rad_s, previous_raw_rad;
static uint32_t previous_sequence, quiet_ms, prediction_ms;
static uint32_t held_ms, held_quiet_ms;
static uint32_t warning_flags, fault_flags;
static bool initialized, previous_raw_valid;

static float clamp(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

static uint32_t advance_ms(uint32_t value, uint32_t dt_ms, uint32_t limit)
{
    return value >= limit || dt_ms >= limit-value ? limit : value+dt_ms;
}

void app_observer_configure(const app_observer_tuning_t *tuning)
{
    (void)tuning;
    app_observer_reset();
}

void app_observer_reset(void)
{
    estimate_rad=bias_rad_s=previous_raw_rad=0.0f;
    previous_sequence=quiet_ms=prediction_ms=0U;
    held_ms=held_quiet_ms=0U;
    warning_flags=fault_flags=0U;
    initialized=previous_raw_valid=false;
    app_observer_debug=(app_observer_debug_t){0};
}

float app_observer_update(const app_observer_tuning_t *t, float raw, float q,
                          uint32_t sequence, bool identification_active,
                          bool previous_final_clipped, uint32_t dt_ms)
{
    /* A real bypass: OFF/compiled-out never depends on estimator tuning. */
    if (!APP_OBSERVER_ENABLE || (t && t->mode==0.0f)) {
        app_observer_reset();
        return raw;
    }
    if (!t || !isfinite(raw) || !isfinite(q) || dt_ms == 0U ||
        !isfinite(t->cutoff_hz) || !isfinite(t->correction_limit_rad) ||
        !isfinite(t->slew_rad_s) || !isfinite(t->bias_ki) ||
        !isfinite(t->bias_limit_rad_s) || !isfinite(t->motion_gate_rad_s) ||
        !isfinite(t->quiet_ms) || t->cutoff_hz<=0 || t->correction_limit_rad<=0 ||
        t->slew_rad_s<=0 || t->bias_ki<0 || t->bias_limit_rad_s<=0 ||
        t->motion_gate_rad_s<=0 || t->quiet_ms<0 ||
        (t->mode!=1.0f && t->mode!=2.0f)) {
        app_observer_reset();
        return NAN;
    }
    const float dt=(float)dt_ms*.001f;
    uint32_t flags=APP_OBSERVER_VALID;
    if (t->mode==2.0f) flags|=APP_OBSERVER_ON;
    bool fresh=!previous_raw_valid || sequence!=previous_sequence;
    if (fresh) flags|=APP_OBSERVER_FRESH;
    /* A new packet may still contain the SAME old Euler angle. Repeated values
     * are not independent observations, even at gyro rates below motion_gate. */
    bool angle_updated=fresh && (!previous_raw_valid || raw!=previous_raw_rad);
    if (angle_updated) flags|=APP_OBSERVER_ANGLE_UPDATED;
    bool stale_angle=previous_raw_valid && !angle_updated;
    if (stale_angle) flags|=APP_OBSERVER_STALE_ANGLE;
    bool moving=fabsf(q)>t->motion_gate_rad_s;
    if (moving) flags|=APP_OBSERVER_MOTION;
    /* A changed angle restarts the grace interval. Motion, injection and
     * clipping also require a new quiet interval before using the held prior.
     * A repeated packet is never corrected; short asynchronous repeats do
     * not reset the timers (the controller independently rejects IMU timeout). */
    if (angle_updated) held_ms=held_quiet_ms=0U;
    else {
        held_ms=advance_ms(held_ms,dt_ms,APP_OBSERVER_HELD_GRACE_MS);
        if (moving || identification_active || previous_final_clipped)
            held_quiet_ms=0U;
        else held_quiet_ms=advance_ms(held_quiet_ms,dt_ms,(uint32_t)t->quiet_ms);
    }
    if (!initialized) {
        estimate_rad=raw; initialized=true; quiet_ms=0U;
        app_observer_debug.predicted_rad=raw;
        flags|=APP_OBSERVER_RESET;
    } else {
        float predicted=estimate_rad+(q-bias_rad_s)*dt;
        float innovation=raw-predicted;
        float max_innovation=t->correction_limit_rad;
        float bounded=clamp(innovation,-max_innovation,max_innovation);
        if (bounded!=innovation) flags|=APP_OBSERVER_INNOVATION_CLIPPED;
        float alpha=0.0f;
        float max_step=t->slew_rad_s*dt;
        if (angle_updated)
            alpha=1.0f-expf(-2.0f*3.14159265359f*t->cutoff_hz*dt);
        else if (fresh && !moving && !identification_active && !previous_final_clipped &&
                 held_ms>=APP_OBSERVER_HELD_GRACE_MS &&
                 held_quiet_ms>=(uint32_t)t->quiet_ms) {
            /* Weak held-angle prior: never learn bias from it, never label it
             * ANGLE_UPDATED, never snap/project. Respect tighter user limits. */
            float cutoff=fminf(t->cutoff_hz,APP_OBSERVER_HELD_CUTOFF_HZ);
            alpha=-expm1f(-2.0f*3.14159265359f*cutoff*dt);
            max_step=fminf(t->slew_rad_s,APP_OBSERVER_HELD_SLEW_RAD_S)*dt;
            flags|=APP_OBSERVER_HELD_CORRECTION;
        }
        float correction=alpha*bounded;
        if (fabsf(correction)>max_step) { correction=clamp(correction,-max_step,max_step); flags|=APP_OBSERVER_CORRECTION_SLEW; }
        estimate_rad=predicted+correction;
        /* NO projection after the correction limiter: a raw jump must never
         * bypass it. Monitor confidence separately from hard rejection.
         * Quiet, unchanged zero-rate samples need not cause a timeout. */
        if ((angle_updated && fabsf(innovation)<=max_innovation) ||
            fabsf(estimate_rad-raw)<=APP_OBSERVER_PREDICTION_EVIDENCE_RAD) {
            prediction_ms=0U;
        } else if (prediction_ms<APP_OBSERVER_PREDICTION_MAX_MS) {
            uint32_t remaining=APP_OBSERVER_PREDICTION_MAX_MS-prediction_ms;
            prediction_ms+=dt_ms<remaining ? dt_ms : remaining;
        }
        if (prediction_ms>=APP_OBSERVER_PREDICTION_MAX_MS)
            warning_flags|=APP_OBSERVER_UNCERTAIN|APP_OBSERVER_PREDICTION_TIMEOUT;
        if (!isfinite(estimate_rad) || fabsf(estimate_rad-raw)>APP_OBSERVER_REJECT_DEVIATION_RAD)
            fault_flags|=APP_OBSERVER_UNCERTAIN|APP_OBSERVER_LIMIT;
        /* Timeout is diagnostic, not evidence of a dangerous angle. Keep the
         * same prediction/correction path (no snap to raw), but freeze bias
         * learning until reset. The independent 1 deg guard still bounds
         * how far an uncorrected prediction may diverge before ON stops. */
        if (!warning_flags && !fault_flags && !moving && angle_updated &&
            fabsf(innovation)<t->correction_limit_rad*.25f &&
            !identification_active && !previous_final_clipped) {
            if (quiet_ms<(uint32_t)t->quiet_ms) quiet_ms += dt_ms;
            if (quiet_ms>=(uint32_t)t->quiet_ms && t->bias_ki>0) {
                /* Positive gyro bias predicts too high: innovation is negative. */
                bias_rad_s=clamp(bias_rad_s-t->bias_ki*innovation*dt,
                                 -t->bias_limit_rad_s,t->bias_limit_rad_s);
                flags|=APP_OBSERVER_BIAS_UPDATE;
            }
        } else quiet_ms=0U;
        app_observer_debug.predicted_rad=predicted;
        app_observer_debug.innovation_rad=innovation;
        app_observer_debug.correction_rad=correction;
        app_observer_debug.alpha=alpha;
    }
    if (fresh) { previous_raw_rad=raw; previous_raw_valid=true; previous_sequence=sequence; }
    app_observer_debug.estimate_rad=estimate_rad;
    app_observer_debug.bias_rad_s=bias_rad_s;
    app_observer_debug.quiet_ms=(float)quiet_ms;
    app_observer_debug.flags=flags|warning_flags|fault_flags;
    if (t->mode==2.0f && fault_flags) return NAN;
    return t->mode==2.0f ? estimate_rad : raw;
}
