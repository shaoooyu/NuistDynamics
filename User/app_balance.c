#include "app_balance.h"
#include "config.h"
#include "app_observer.h"

#include <math.h>
#include <stddef.h>
#include <stdatomic.h>

pid_controller_t app_balance_speed_pid;
pid_controller_t app_balance_roll_pid;
pid_controller_t app_balance_rate_pid;
app_balance_debug_t app_balance_debug;
static app_balance_tuning_t tuning_buffers[2];
static _Atomic(app_balance_tuning_t *) published_tuning=&tuning_buffers[0];
#define current_tuning (*atomic_load_explicit(&published_tuning,memory_order_acquire))
static uint32_t revision;
uint32_t app_balance_revision(void) { return revision; }
static float filter_b, filter_a, dynamic_b, dynamic_a;
#define rate_filter_mode ((unsigned)current_tuning.filter.mode)
#define dynamic_mode ((unsigned)current_tuning.dynamic.mode)
#if APP_DYNAMIC_ENABLE
static float dynamic_previous_input, dynamic_previous_output;
#endif
static bool dynamic_initialized;
static float lqr_previous;
static bool lqr_initialized;
#if APP_RATE_FILTER_ENABLE
static float filter_previous_raw, filter_previous_output;
#endif
static bool filter_initialized;
static float slow_correction, slow_wheel, slow_alpha;
static uint32_t slow_quiet_ms;
static bool slow_initialized;
static bool moving_was_selected;
static float momentum_mean, momentum_trend, momentum_alpha;
static uint32_t momentum_age_ms;
static bool momentum_initialized;

static void momentum_reset(void)
{
    momentum_mean=momentum_trend=0; momentum_age_ms=0; momentum_initialized=false;
}

static void momentum_monitor(float rpm, float dt)
{
    app_momentum_debug_t *m=&app_balance_debug.momentum;
    *m=(app_momentum_debug_t){.outward_horizon_s=NAN, .gain=1};
    if (!APP_MOMENTUM_ENABLE) return;
    const app_balance_tuning_t *c=&current_tuning;
    if (!momentum_initialized) { momentum_mean=rpm; momentum_initialized=true; }
    float change=momentum_alpha*(rpm-momentum_mean);
    momentum_mean+=change;
    momentum_trend+=momentum_alpha*(change/dt-momentum_trend);
    if (momentum_age_ms<APP_MOMENTUM_SETTLE_MS) momentum_age_ms+=CONTROL_PERIOD_MS;
    m->mean_rpm=momentum_mean; m->trend_rpm_s=momentum_trend;
    m->positive_margin_rpm=fmaxf(0,c->wheel_limit_rpm-rpm);
    m->negative_margin_rpm=fmaxf(0,c->wheel_limit_rpm+rpm);
    m->flags=APP_MOMENTUM_VALID | APP_MOMENTUM_HELD;
    if (c->momentum.mode==1) m->flags|=APP_MOMENTUM_SHADOW;
    if (c->momentum.mode==2) m->flags|=APP_MOMENTUM_ON;
    if (momentum_age_ms>=APP_MOMENTUM_SETTLE_MS) m->flags|=APP_MOMENTUM_READY;
    else m->flags|=APP_MOMENTUM_SETTLING;
    if (fabsf(momentum_mean)>=c->momentum.start_fraction*c->wheel_limit_rpm)
        m->flags|=APP_MOMENTUM_PRESSURE;
    if ((m->flags&APP_MOMENTUM_READY) && fabsf(momentum_trend)>1 &&
        momentum_mean*momentum_trend>0 && rpm*momentum_trend>0) {
        m->flags|=APP_MOMENTUM_OUTWARD;
        m->outward_horizon_s=(rpm>0 ? m->positive_margin_rpm:m->negative_margin_rpm)/fabsf(momentum_trend);
    }
}

/* A one-step counterfactual at the SAME shared slow state, not an independently
 * evolving shadow controller. Both modes use the exact same admission gates. */
#if APP_SLOW_REFERENCE_ENABLE
static float momentum_velocity(float base, float source_rad_s, float wheel_rpm,
                               float *slew)
{
    app_momentum_debug_t *m=&app_balance_debug.momentum;
    const app_balance_tuning_t *c=&current_tuning;
    if (!APP_MOMENTUM_ENABLE || !c->momentum.mode || !(m->flags&APP_MOMENTUM_READY)) return base;
    if (source_rad_s*m->mean_rpm<=0 || wheel_rpm*m->mean_rpm<=0) {
        m->flags|=APP_MOMENTUM_SIGN; return base;
    }
    float fraction=fminf(fabsf(source_rad_s/RAD_S_PER_RPM),fabsf(m->mean_rpm))/c->wheel_limit_rpm;
    float x=fmaxf(0,fminf(1,(fraction-c->momentum.start_fraction)/
                                  (c->momentum.full_fraction-c->momentum.start_fraction)));
    x=x*x*(3-2*x); /* continuous ramp, no threshold step */
    m->gain=1+(c->momentum.gain_max-1)*x;
    *slew=fminf(c->slow.slew_rad_s*m->gain,fmaxf(c->slow.slew_rad_s,c->momentum.slew_max_rad_s));
    return base*m->gain;
}
#endif

unsigned app_balance_rate_filter_mode(void) { return rate_filter_mode; }
unsigned app_balance_dynamic_mode(void) { return dynamic_mode; }
const char *app_balance_dynamic_blocker(void)
{
    if (!APP_DYNAMIC_ENABLE) return "DYNAMIC_DISABLED";
    if (current_tuning.slow.mode && (!APP_SLOW_REFERENCE_ENABLE || (current_tuning.lqr.mode!=2 && (dynamic_mode != 2U || current_tuning.dynamic.w<=0))))
        return "SLOW_REQUIRES_DYNAMIC_ON";
    if (rate_filter_mode != 2U) return "LP8_ON_REQUIRED";
    for (unsigned i = 0; i < 3U; ++i) {
        const app_balance_pid_params_t *p = &current_tuning.loop[i];
        if (!isfinite(p->kp) || !isfinite(p->ki) || !isfinite(p->kd))
            return "INVALID_PID";
        if (!isfinite(p->output_limit) || p->output_limit <= 0.0f)
            return "INVALID_LIMIT";
    }
    if (!isfinite(current_tuning.upright_rad) ||
        !isfinite(current_tuning.roll_reference_limit_rad) ||
        current_tuning.roll_reference_limit_rad <= 0.0f) return "INVALID_REFERENCE";
    return NULL;
}

static float clamp_symmetric(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

const app_balance_tuning_t *app_balance_defaults(void)
{
    static const app_balance_tuning_t defaults = {
        .loop = {
            {.kp=0.000035f, .output_limit=0.0523598776f, .integral_limit=0.0523598776f, .terms=7}, /* Wheel-speed correction: 3 deg. */
            {.kp=11.765f, .output_limit=0.5f, .integral_limit=0.5f, .terms=7},
            {.kp=8.5f, .output_limit=MOTOR_TORQUE_LIMIT_NM, .integral_limit=MOTOR_TORQUE_LIMIT_NM, .terms=7}
        },
        .upright_rad = 0.0f,
        .roll_reference_limit_rad = 0.0523598776f,
        .dynamic = {APP_DYNAMIC_DEFAULT_MODE,100,0.0036414f,8,10.5f,1.5f},
        .filter = {APP_RATE_FILTER_DEFAULT_MODE,8}, .wheel_limit_rpm=WHEEL_TRIP_SPEED_RPM,
        .slow = {0,7.2828e-7f,0.1f,0.001745329252f,0.00003490658504f,
                 0.005235987756f,0.00436332313f,2000},
        .observer = {0,0.6f,0.00872664626f,0.00610865238f,0.0f,0.000872664626f,
                     0.005235987756f,2000},
        .momentum = {APP_MOMENTUM_ENABLE ? 1 : 0,0.4f,0.7f,2.0f,0.0001745329252f}
    };
    return &defaults;
}

void app_balance_init(void)
{
    app_balance_configure(app_balance_defaults());
}

const app_balance_tuning_t *app_balance_current_tuning(void)
{
    return &current_tuning;
}

void app_balance_configure(const app_balance_tuning_t *tuning)
{
    lqr_previous=0; lqr_initialized=false;
    filter_initialized = false;
    dynamic_initialized = false;
    app_balance_tuning_t *next=(&current_tuning==&tuning_buffers[0]) ? &tuning_buffers[1] : &tuning_buffers[0];
    *next=*tuning;
    float t = tanf(3.14159265359f * tuning->filter.cutoff_hz * CONTROL_PERIOD_MS * .001f);
    filter_b=t/(1+t); filter_a=(1-t)/(1+t);
    t = tanf(3.14159265359f * tuning->dynamic.cutoff_hz * CONTROL_PERIOD_MS * .001f);
    dynamic_b=t/(1+t); dynamic_a=(1-t)/(1+t);
    slow_alpha=-expm1f(-2.0f*3.14159265359f*tuning->slow.cutoff_hz*CONTROL_PERIOD_MS*.001f);
    momentum_alpha=-expm1f(-2.0f*3.14159265359f*APP_MOMENTUM_CUTOFF_HZ*CONTROL_PERIOD_MS*.001f);
    momentum_reset();
    slow_correction=slow_wheel=0; slow_quiet_ms=0; slow_initialized=false; moving_was_selected=false;
    app_observer_configure(&next->observer);
    app_balance_debug = (app_balance_debug_t){0};
    pid_controller_t *const loops[] = {
        &app_balance_speed_pid, &app_balance_roll_pid, &app_balance_rate_pid
    };
    for (unsigned int i = 0; i < 3U; ++i) {
        const app_balance_pid_params_t *p = &next->loop[i];
        pid_init(loops[i], p->kp, p->ki, p->kd, p->output_limit);
        pid_advanced(loops[i], p->integral_limit, p->d_cutoff_hz, (unsigned)p->terms, CONTROL_PERIOD_MS*.001f);
    }
    atomic_store_explicit(&published_tuning,next,memory_order_release);
    ++revision;
}

void app_balance_reset(void)
{
    momentum_reset();
    lqr_previous=0; lqr_initialized=false;
    filter_initialized = false;
    dynamic_initialized = false;
    slow_correction=slow_wheel=0; slow_quiet_ms=0; slow_initialized=false; moving_was_selected=false;
    app_observer_reset();
    app_balance_debug = (app_balance_debug_t){0};
    pid_reset(&app_balance_speed_pid);
    pid_reset(&app_balance_roll_pid);
    pid_reset(&app_balance_rate_pid);
}

#if APP_SLOW_REFERENCE_ENABLE
/* Exactly one slow state, admitted by the SELECTED controller's reference and
 * limits. A shadow LQR must never freeze or otherwise change legacy feedback. */
static bool slow_reference_update(const app_balance_input_t *input,
    const app_balance_tuning_t *c, float dt_s, uint32_t dt_ms,
    float wheel_speed, float filtered, float applied_slow, float reference,
    float shadow_raw, bool saturated)
{
    if (!c->slow.mode) return true;
    uint32_t sf=APP_SLOW_VALID | (c->slow.mode==2U ? APP_SLOW_ON : 0U);
    app_balance_debug.slow_candidate_nm=clamp_symmetric(shadow_raw,c->loop[2].output_limit);
    /* Gate against actual feedback error, not absolute IMU zero. */
    const bool moving=APP_MOVING_REFERENCE_ENABLE && input->moving_reference_selected;
    if (fabsf(filtered)>(moving ? APP_MOVING_RATE_GATE_RAD_S : c->slow.rate_gate_rad_s) ||
        fabsf(input->roll_rad-reference)>(moving ? APP_MOVING_ANGLE_GATE_RAD : c->slow.angle_gate_rad)) sf|=APP_SLOW_MOTION;
    if (input->identification_active) sf|=APP_SLOW_IDENT;
    if (saturated || input->previous_final_clipped) sf|=APP_SLOW_SATURATION;
    if (sf&(APP_SLOW_IDENT|APP_SLOW_MOTION|APP_SLOW_SATURATION)) {
        slow_quiet_ms=0; slow_initialized=false;
        /* Reset the wheel LP to the current value; do not integrate
         * a stale impact transient after the quiet admission period. */
        slow_wheel=wheel_speed;
    } else if (moving && (!input->moving_mean_valid || !input->moving_update_allowed ||
                          !isfinite(input->moving_mean_rad_s))) {
        slow_quiet_ms=0; slow_initialized=false; slow_wheel=wheel_speed;
        sf|=APP_SLOW_SETTLING;
    } else {
        if (moving) {
            /* A clean complete history already supplies admission.
             * Stationary LP/quiet state must restart after moving. */
            slow_wheel=input->moving_mean_rad_s; slow_initialized=false;
            slow_quiet_ms=(uint32_t)c->slow.quiet_ms;
        } else {
            if (!slow_initialized) { slow_wheel=wheel_speed; slow_initialized=true; }
            else slow_wheel+=slow_alpha*(wheel_speed-slow_wheel);
            /* Moving may have filled this timer; restart on source exit. */
            if (moving_was_selected) slow_quiet_ms=0;
            if (slow_quiet_ms<(uint32_t)c->slow.quiet_ms) slow_quiet_ms+=dt_ms;
        }
        if (slow_quiet_ms<(uint32_t)c->slow.quiet_ms) sf|=APP_SLOW_SETTLING;
        else {
            float velocity=-c->slow.ki*slow_wheel;
            float coordinated_slew=c->slow.slew_rad_s;
            float coordinated=momentum_velocity(velocity,slow_wheel,
                input->reaction_wheel_speed_rad_s/RAD_S_PER_RPM,&coordinated_slew);
            float candidate_velocity=clamp_symmetric(coordinated,coordinated_slew);
            float lo=fmaxf(-c->slow.limit_rad,-c->roll_reference_limit_rad-c->upright_rad);
            float hi=fminf(c->slow.limit_rad,c->roll_reference_limit_rad-c->upright_rad);
            float candidate_next=fmaxf(lo,fminf(hi,slow_correction+candidate_velocity*dt_s));
            app_momentum_debug_t *m=&app_balance_debug.momentum;
            if (APP_MOMENTUM_ENABLE) {
                m->flags&=~APP_MOMENTUM_HELD;
                m->candidate_rate_rad_s=(candidate_next-slow_correction)/dt_s;
                if(candidate_velocity!=coordinated) m->flags|=APP_MOMENTUM_SLEW;
                if(candidate_next!=slow_correction+candidate_velocity*dt_s) m->flags|=APP_MOMENTUM_RANGE;
            }
            float slew=c->slow.slew_rad_s;
            if(APP_MOMENTUM_ENABLE && c->momentum.mode==2) { velocity=coordinated; slew=coordinated_slew; }
            float bounded=clamp_symmetric(velocity,slew);
            if (velocity!=bounded) sf|=APP_SLOW_SLEW;
            float proposal=slow_correction+bounded*dt_s;
            /* The integral state itself is projected: no hidden windup.
             * Manual trim remains unchanged; total reference bound wins. */
            float next=fmaxf(lo,fminf(hi,proposal));
            if(next!=proposal) sf|=APP_SLOW_LIMIT;
            if(APP_MOMENTUM_ENABLE && c->slow.mode==2) {
                m->applied_rate_rad_s=(next-slow_correction)/dt_s;
                float base_next=fmaxf(lo,fminf(hi,slow_correction+
                    clamp_symmetric(-c->slow.ki*slow_wheel,c->slow.slew_rad_s)*dt_s));
                if(c->momentum.mode==2 && next!=base_next) m->flags|=APP_MOMENTUM_COORDINATING;
            }
            slow_correction=next; sf|=APP_SLOW_UPDATING;
        }
    }
    if (!isfinite(slow_wheel) || !isfinite(slow_correction)) { app_balance_reset(); return false; }
    app_balance_debug.slow_applied_rad=applied_slow;
    app_balance_debug.slow_next_rad=slow_correction;
    app_balance_debug.slow_wheel_rad_s=slow_wheel;
    app_balance_debug.slow_quiet_ms=(float)slow_quiet_ms;
    app_balance_debug.slow_flags=sf;
    if(APP_MOMENTUM_ENABLE) {
        uint32_t *mf=&app_balance_debug.momentum.flags;
        if(sf&APP_SLOW_IDENT) *mf|=APP_MOMENTUM_IDENT;
        if(sf&APP_SLOW_MOTION) *mf|=APP_MOMENTUM_MOTION;
        if(sf&APP_SLOW_SATURATION) *mf|=APP_MOMENTUM_SATURATION;
        if(sf&APP_SLOW_SETTLING) *mf|=APP_MOMENTUM_SETTLING;
        if(sf&APP_SLOW_LIMIT) *mf|=APP_MOMENTUM_RANGE;
        if(moving && (!input->moving_mean_valid || !input->moving_update_allowed || !isfinite(input->moving_mean_rad_s)))
            *mf|=APP_MOMENTUM_SOURCE;
    }
    moving_was_selected=moving;
    return true;
}
#endif

float app_balance_update(const app_balance_input_t *input,
                         uint32_t dt_ms)
{
    const app_balance_tuning_t *c=app_balance_current_tuning();
    if (input == NULL || dt_ms != CONTROL_PERIOD_MS ||
        (c->lqr.mode && (!APP_LQR_ENABLE || !APP_OBSERVER_ENABLE || c->observer.mode!=2 ||
            !APP_RATE_FILTER_ENABLE || rate_filter_mode!=2 || c->filter.cutoff_hz!=8 ||
            (c->lqr.mode!=1 && c->lqr.mode!=2) || (c->lqr.mode==1 && dynamic_mode!=2))) ||
        (dynamic_mode && app_balance_dynamic_blocker() != NULL) ||
        (current_tuning.slow.mode && ((dynamic_mode!=2U && c->lqr.mode!=2) || !APP_SLOW_REFERENCE_ENABLE)) ||
        (c->momentum.mode==2 && (!APP_MOMENTUM_ENABLE || c->slow.mode!=2)) ||
        !isfinite(input->roll_rad) ||
        !isfinite(input->roll_rate_rad_s) ||
        !isfinite(input->reaction_wheel_speed_rad_s)) {
        app_balance_reset();
        return NAN;
    }

    const float dt_s = (float)dt_ms * 0.001f;
    momentum_monitor(input->reaction_wheel_speed_rad_s/RAD_S_PER_RPM,dt_s);
    if(APP_MOMENTUM_ENABLE) {
        if(input->previous_final_clipped) app_balance_debug.momentum.flags|=APP_MOMENTUM_SATURATION;
        if(input->identification_active) app_balance_debug.momentum.flags|=APP_MOMENTUM_IDENT;
    }
    float filtered = input->roll_rate_rad_s;
#if APP_RATE_FILTER_ENABLE
    if (rate_filter_mode) {
        if (filter_initialized) {
            /* H(z)=b*(1+z^-1)/(1-a*z^-1), fc=8 Hz, fs=500 Hz.
             * Seed from current measurement to avoid a startup step. */
            filtered = filter_b * input->roll_rate_rad_s +
                       filter_b * filter_previous_raw +
                       filter_a * filter_previous_output;
        }
        if (!isfinite(filtered)) { app_balance_reset(); return NAN; }
        filter_previous_raw = input->roll_rate_rad_s;
        filter_previous_output = filtered;
        filter_initialized = true;
    }
#endif
    app_balance_debug.rate_filtered_rad_s = filtered;
    app_balance_debug.rate_filter_valid = rate_filter_mode != 0U && filter_initialized;
    /* Encoder measures relative speed; the model uses absolute wheel speed. */
    const float wheel_speed = input->reaction_wheel_speed_rad_s +
                              input->roll_rate_rad_s;
    app_balance_debug.slow_applied_rad=0;
    app_balance_debug.slow_next_rad=0;
    app_balance_debug.slow_wheel_rad_s=0;
    app_balance_debug.slow_candidate_nm=0;
    app_balance_debug.slow_quiet_ms=0;
    app_balance_debug.slow_flags=0;
    app_balance_debug.lqr=(app_lqr_debug_t){0};
    /* Speed loop: zero wheel-speed target -> roll correction. */
    const float roll_trim = pid_update(&app_balance_speed_pid, -wheel_speed, dt_s);
    const float roll_ref = clamp_symmetric(
        c->upright_rad + roll_trim,
        c->roll_reference_limit_rad);

    /* Roll loop: roll error -> body roll-rate reference. */
    const float rate_ref = pid_update(&app_balance_roll_pid,
                                      roll_ref - input->roll_rad, dt_s);
    app_balance_debug.roll_ref_rad = roll_ref;
    app_balance_debug.rate_ref_rad_s = rate_ref;
    app_balance_debug.valid = true;

    /* Actual - reference: wheel torque acts oppositely on the body. Only the
     * gyro feedback branch is optionally filtered, never the rate reference. */
    const float rate_error = (rate_filter_mode == 2U ? filtered : input->roll_rate_rad_s) - rate_ref;
    const float nominal = pid_update(&app_balance_rate_pid, rate_error, dt_s);
    if (!isfinite(roll_trim) || !isfinite(rate_ref) || !isfinite(nominal)) { app_balance_reset(); return NAN; }
    if(APP_MOMENTUM_ENABLE && dynamic_mode!=2 && c->lqr.mode!=2 && nominal!=app_balance_rate_pid.raw_output)
        app_balance_debug.momentum.flags|=APP_MOMENTUM_SATURATION;
    app_balance_debug.nominal_raw_nm = app_balance_rate_pid.raw_output;
    app_balance_debug.nominal_limited_nm = nominal;
    app_balance_debug.nominal_roll_ref_rad = roll_ref;
    app_balance_debug.nominal_rate_ref_rad_s = rate_ref;
    const float applied_slow = c->slow.mode == 2U ? slow_correction : 0.0f;
    float selected=nominal;
#if APP_SLOW_REFERENCE_ENABLE
    float reference=roll_ref, shadow_raw=app_balance_rate_pid.raw_output;
    bool saturated=nominal!=app_balance_rate_pid.raw_output;
#endif
#if APP_DYNAMIC_ENABLE
    if (dynamic_mode) {
        uint32_t flags = APP_DYNAMIC_VALID;
        float slow = filtered;
        if (dynamic_initialized) {
            slow = dynamic_b * (filtered + dynamic_previous_input) +
                   dynamic_a * dynamic_previous_output;
        } else flags |= APP_DYNAMIC_SEEDED;
        dynamic_previous_input = filtered;
        dynamic_previous_output = slow;
        dynamic_initialized = true;

        /* Use a separate cascade with the SAME physical reference limits.
         * A raw delta added outside the cascade would bypass those limits.
         * Nominal PIDs still run unchanged in shadow, and are not re-tuned. */
        const float trim_raw = -(c->dynamic.w / c->dynamic.k) * wheel_speed;
        const float trim = clamp_symmetric(trim_raw, c->loop[0].output_limit);
        /* Apply the state from the PREVIOUS tick. Candidate shadow and ON use
         * identical estimator timing; shadow cannot alter actual references. */
        const float roll_raw = c->upright_rad + applied_slow + trim;
        const float dyn_roll_ref = clamp_symmetric(roll_raw, c->roll_reference_limit_rad);
        const float rate_raw = (c->dynamic.k / c->dynamic.rate_high) *
                               (dyn_roll_ref - input->roll_rad);
        const float dyn_rate_ref = clamp_symmetric(rate_raw, c->loop[1].output_limit);
        const float raw = c->dynamic.rate_high * (filtered - dyn_rate_ref) + (c->dynamic.rate_low-c->dynamic.rate_high) * slow;
        const float candidate = clamp_symmetric(raw, c->loop[2].output_limit);
        const float nominal_raw = app_balance_rate_pid.raw_output;
        const float added = raw - nominal_raw;
        if (!isfinite(wheel_speed) || !isfinite(slow) || !isfinite(nominal_raw) ||
            !isfinite(raw) || !isfinite(added)) { app_balance_reset(); return NAN; }
        if (trim != trim_raw) flags |= APP_DYNAMIC_TRIM_CLIPPED;
        if (dyn_roll_ref != roll_raw) flags |= APP_DYNAMIC_ROLL_CLIPPED;
        if (dyn_rate_ref != rate_raw) flags |= APP_DYNAMIC_RATE_CLIPPED;
        if (candidate != raw) flags |= APP_DYNAMIC_TORQUE_CLIPPED;
        if(APP_MOMENTUM_ENABLE && dynamic_mode==2 && c->lqr.mode!=2 && candidate!=raw)
            app_balance_debug.momentum.flags|=APP_MOMENTUM_SATURATION;
        if (nominal != nominal_raw) flags |= APP_DYNAMIC_NOMINAL_CLIPPED;
        app_balance_debug.rate_slow_rad_s = slow;
        app_balance_debug.nominal_raw_nm = nominal_raw;
        app_balance_debug.dynamic_added_nm = added;
        app_balance_debug.dynamic_shadow_nm = candidate;
        app_balance_debug.dynamic_roll_ref_rad = dyn_roll_ref;
        app_balance_debug.dynamic_rate_ref_rad_s = dyn_rate_ref;
        app_balance_debug.dynamic_flags = flags;

        if (dynamic_mode == 2U) {
            app_balance_debug.roll_ref_rad = dyn_roll_ref;
            app_balance_debug.rate_ref_rad_s = dyn_rate_ref;
            selected=candidate;
#if APP_SLOW_REFERENCE_ENABLE
            reference=dyn_roll_ref;
            float shadow_roll=clamp_symmetric(c->upright_rad+slow_correction+trim,c->roll_reference_limit_rad);
            float shadow_rate_raw=(c->dynamic.k/c->dynamic.rate_high)*(shadow_roll-input->roll_rad);
            float shadow_rate=clamp_symmetric(shadow_rate_raw,c->loop[1].output_limit);
            shadow_raw=c->dynamic.rate_high*(filtered-shadow_rate)+(c->dynamic.rate_low-c->dynamic.rate_high)*slow;
            saturated=(flags&62U) || shadow_roll!=c->upright_rad+slow_correction+trim ||
                shadow_rate!=shadow_rate_raw || fabsf(shadow_raw)>=c->loop[2].output_limit;
#endif
        }
    }
#endif
    if (APP_LQR_ENABLE && c->lqr.mode) {
        app_lqr_debug_t *l=&app_balance_debug.lqr;
        l->flags=APP_LQR_VALID | (c->lqr.mode==2 ? APP_LQR_ON : APP_LQR_SHADOW);
        if (!lqr_initialized) l->flags|=APP_LQR_SEEDED;
        l->previous_nm=lqr_previous;
        l->reference_rad=clamp_symmetric(c->upright_rad+applied_slow,c->roll_reference_limit_rad);
        l->wheel_rad_s=wheel_speed;
        l->legacy_nm=selected;
        l->raw_nm=APP_LQR_MEMORY*lqr_previous + APP_LQR_ANGLE*(input->roll_rad-l->reference_rad)
            + APP_LQR_RATE*filtered + APP_LQR_WHEEL*wheel_speed;
        if (!isfinite(l->raw_nm)) { app_balance_reset(); return NAN; }
        l->limited_nm=clamp_symmetric(l->raw_nm,fminf(c->loop[2].output_limit,MOTOR_TORQUE_LIMIT_NM));
        if (l->limited_nm!=l->raw_nm) l->flags|=APP_LQR_CLIPPED;
        if (l->reference_rad!=c->upright_rad+applied_slow) l->flags|=APP_LQR_REFERENCE_CLIPPED;
        /* Independent memory in both modes. Injection is external and NEVER
         * recirculated; app_identify rejects any total that would clip. */
        lqr_previous=l->limited_nm; lqr_initialized=true;
        if (c->lqr.mode==2) {
            selected=l->limited_nm;
            app_balance_debug.roll_ref_rad=l->reference_rad;
            app_balance_debug.rate_ref_rad_s=0; /* no cascade rate target in LQR */
#if APP_SLOW_REFERENCE_ENABLE
            reference=l->reference_rad;
            float sr=clamp_symmetric(c->upright_rad+slow_correction,c->roll_reference_limit_rad);
            shadow_raw=APP_LQR_MEMORY*l->previous_nm + APP_LQR_ANGLE*(input->roll_rad-sr)
                + APP_LQR_RATE*filtered + APP_LQR_WHEEL*wheel_speed;
            saturated=(l->flags&(APP_LQR_CLIPPED|APP_LQR_REFERENCE_CLIPPED)) ||
                sr!=c->upright_rad+slow_correction || fabsf(shadow_raw)>=c->loop[2].output_limit;
#endif
            if (APP_MOMENTUM_ENABLE && (l->flags&APP_LQR_CLIPPED))
                app_balance_debug.momentum.flags|=APP_MOMENTUM_SATURATION;
        }
    }
#if APP_SLOW_REFERENCE_ENABLE
    if (!slow_reference_update(input,c,dt_s,dt_ms,wheel_speed,filtered,applied_slow,
                               reference,shadow_raw,saturated)) return NAN;
#endif
    return selected;
}
