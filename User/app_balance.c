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
app_lqr_coefficients_t app_balance_lqr_coefficients(const app_balance_tuning_t *c)
{
    float s=c->lqr_response_scale;
    if(c->lqr_feedback_profile==3) {
        return (app_lqr_coefficients_t){
            .memory=s==1 ? APP_LQR_D50_MEMORY:1-s*(1-APP_LQR_D50_MEMORY),
            .angle=APP_LQR_D50_ANGLE*s,.rate=APP_LQR_D50_RATE*s,
            .wheel=(APP_LQR_D50_WHEEL*s)*c->lqr_wheel_scale};
    }
    if(c->lqr_feedback_profile==2) {
        return (app_lqr_coefficients_t){
            .memory=s==1 ? APP_LQR_RF2_MEMORY:1-s*(1-APP_LQR_RF2_MEMORY),
            .angle=APP_LQR_RF2_ANGLE*s,.rate=APP_LQR_RF2_RATE*s,
            .wheel=(APP_LQR_RF2_WHEEL*s)*c->lqr_wheel_scale};
    }
    return (app_lqr_coefficients_t){
        .memory=s==1 ? APP_LQR_MEMORY : 1-s*(1-APP_LQR_MEMORY),
        .angle=(c->lqr_feedback_profile==1 ? APP_LQR_J1_ANGLE:APP_LQR_ANGLE)*s,
        .rate=(c->lqr_feedback_profile==1 ? APP_LQR_J1_RATE:APP_LQR_RATE)*s,
        .wheel=(APP_LQR_WHEEL*s)*c->lqr_wheel_scale};
}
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
static float eq_theta, eq_rate, eq_wheel, eq_residual, eq_candidate, eq_alpha;
static float eq_theta2, eq_rate2, eq_wheel2, eq_wheel_lp;
static uint32_t eq_quiet_ms;
static bool eq_initialized;
static float fast_theta[2], fast_rate[2], fast_wheel[2], fast_alpha, fast_blend;
static float fast_shadow_previous;
static float fast_lead_lp, fast_lead_alpha;
static bool fast_initialized, eq_moving_selected;
static float eq_moving_lp, eq_moving_candidate;
static uint32_t eq_moving_age_ms;

app_fast_parameters_t app_balance_fast_parameters(const app_balance_tuning_t *c)
{
    return (app_fast_parameters_t){
        .gain=c->fast_profile>=2 ? 0.85f : APP_FAST_GAIN,
        .cutoff_hz=c->fast_profile==0 ? APP_FAST_CUTOFF_HZ : 2.0f};
}

static void fast_reset(void)
{
    fast_initialized=false; fast_blend=fast_shadow_previous=0;
    fast_lead_lp=0;
    fast_lead_alpha=-expm1f(-6.28318530718f*APP_FAST_LEAD_HZ*(CONTROL_PERIOD_MS*.001f));
    eq_moving_selected=false; eq_moving_age_ms=0;
    eq_moving_lp=eq_moving_candidate=0;
}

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
    if (rate_filter_mode != 2U) return "RATE_FILTER_ON_REQUIRED";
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
        .momentum = {APP_MOMENTUM_ENABLE ? 1 : 0,0.4f,0.7f,2.0f,0.0001745329252f},
        .equilibrium = {0,0.4f,4.4e-6f,0.01745329252f,0.02617993878f,0.000698131701f},
        .lqr_wheel_scale=1,.lqr_response_scale=1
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
    fast_reset();
    fast_alpha=-expm1f(-6.28318530718f*app_balance_fast_parameters(tuning).cutoff_hz*CONTROL_PERIOD_MS*.001f);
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
    eq_alpha=-expm1f(-2.0f*3.14159265359f*tuning->equilibrium.cutoff_hz*CONTROL_PERIOD_MS*.001f);
    eq_initialized=false;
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
    fast_reset();
    eq_initialized=false;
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
/* Same measured-coordinate momentum observer, faster than the reference path.
 * No torque command subtraction; no direct differentiation of sensor samples. */
static void fast_observe(const app_balance_input_t *in,float wheel,float dt)
{
    app_fast_debug_t *f=&app_balance_debug.fast;
    const app_balance_tuning_t *c=&current_tuning;
    *f=(app_fast_debug_t){0};
    if(!c->fast_mode && !c->equilibrium_moving_mode) return;
    f->flags=APP_FAST_VALID;
    if(!c->fast_mode) return;
    f->flags|=c->fast_mode==2 ? APP_FAST_ON:APP_FAST_SHADOW;
    if(!fast_initialized) {
        fast_theta[0]=fast_theta[1]=in->roll_rad;
        fast_rate[0]=fast_rate[1]=in->roll_rate_rad_s;
        fast_wheel[0]=fast_wheel[1]=wheel;
        fast_initialized=true; f->flags|=APP_FAST_SEEDED;
        fast_lead_lp=in->roll_rad;
        fast_shadow_previous=lqr_previous;
    }
    fast_theta[0]+=fast_alpha*(in->roll_rad-fast_theta[0]);
    fast_theta[1]+=fast_alpha*(fast_theta[0]-fast_theta[1]);
    fast_rate[0]+=fast_alpha*(in->roll_rate_rad_s-fast_rate[0]);
    fast_wheel[0]+=fast_alpha*(wheel-fast_wheel[0]);
    float dq=fast_alpha*(fast_rate[0]-fast_rate[1]);
    float dw=fast_alpha*(fast_wheel[0]-fast_wheel[1]);
    fast_rate[1]+=dq; fast_wheel[1]+=dw;
    f->beta_rad=fast_theta[1]-APP_EQUILIBRIUM_J_OVER_G*dq/dt-
        APP_EQUILIBRIUM_JW_OVER_G*dw/dt;
    if(c->fast_profile==3) {
        /* Lead the filtered momentum estimate. No differentiation of raw
         * sensors and no assumption that absolute roll zero means unloaded.
         * Continue estimating while application blends out during movement. */
        fast_lead_lp+=fast_lead_alpha*(f->beta_rad-fast_lead_lp);
        f->beta_rad+=APP_FAST_LEAD_GAIN*(f->beta_rad-fast_lead_lp);
    }
    bool held=in->moving_reference_selected || in->identification_active;
    if(held) f->flags|=APP_FAST_HELD;
    if(in->moving_reference_selected) f->flags|=APP_FAST_MOVING;
    if(in->identification_active) f->flags|=APP_FAST_IDENT;
    fast_blend=fmaxf(0,fminf(1,fast_blend+(held ? -1:1)*APP_FAST_BLEND_PER_S*dt));
    f->blend=fast_blend;
}

static float fast_at_reference(float reference)
{
    return fast_blend*clamp_symmetric(app_balance_fast_parameters(&current_tuning).gain*APP_FAST_G_NOM*
        (reference-app_balance_debug.fast.beta_rad),APP_FAST_LIMIT_NM);
}

/* Cache the fixed state of one local reference constraint. The ordered float
 * operations in reference_project match the original reference_raw exactly.
 * In particular, retain blend*clip before multiplying by (1-memory). */
typedef struct {
    float angle, memory_delta, fast_gain, blend, upright, beta, old_fast;
    bool fast_on;
} reference_map_t;

static reference_map_t reference_map(float old_offset)
{
    const app_balance_tuning_t *c=&current_tuning;
    app_lqr_coefficients_t gains=app_balance_lqr_coefficients(c);
    reference_map_t map={.angle=gains.angle,.memory_delta=1-gains.memory,
        .fast_on=c->fast_mode==2};
    if(map.fast_on) {
        map.fast_gain=app_balance_fast_parameters(c).gain*APP_FAST_G_NOM;
        map.blend=fast_blend;map.upright=c->upright_rad;
        map.beta=app_balance_debug.fast.beta_rad;
        map.old_fast=map.blend*clamp_symmetric(map.fast_gain*
            (map.upright+old_offset-map.beta),APP_FAST_LIMIT_NM);
    }
    return map;
}

static float reference_project(const reference_map_t *map,float raw,float old_offset,float new_offset)
{
    float result=raw-map->angle*(new_offset-old_offset);
    if(map->fast_on) {
        float next_fast=map->blend*clamp_symmetric(map->fast_gain*
            (map->upright+new_offset-map->beta),APP_FAST_LIMIT_NM);
        result+=map->memory_delta*(next_fast-map->old_fast);
    }
    return result;
}

/* Exact reference dependence including bounded feedforward; memory and
 * measured state remain fixed for this local constraint. */
static float reference_raw(float raw,float old_offset,float new_offset)
{
    reference_map_t map=reference_map(old_offset);
    return reference_project(&map,raw,old_offset,new_offset);
}

static float reference_guard(float raw,float offset,float step,float lower,float upper,float gain)
{
    if(current_tuning.fast_mode!=2) {
        float lo=(raw-fmaxf(upper,raw))/gain;
        float hi=(raw-fminf(lower,raw))/gain;
        return fmaxf(lo,fminf(hi,step));
    }
    const reference_map_t map=reference_map(offset);
    lower=fminf(lower,raw); upper=fmaxf(upper,raw);
    float trial=reference_project(&map,raw,offset,offset+step);
    if(trial>=lower && trial<=upper) return step;
    /* Preserve the original float grid and branch decisions. Re-solving the
     * affine pieces can select a different cell near float rounding plateaus. */
    float lo=0,hi=1;
    for(unsigned i=0;i<16;++i) {
        float mid=.5f*(lo+hi);
        trial=reference_project(&map,raw,offset,offset+mid*step);
        if(trial>=lower && trial<=upper) lo=mid; else hi=mid;
    }
    return lo*step;
}

/* Estimate even while application is gated. All angles are measured-coordinate
 * radians; candidate/applied are OFFSETS from manual trim, beta is absolute.
 * No command-torque subtraction and no raw sensor finite difference. */
static bool equilibrium_observe(const app_balance_input_t *input, float wheel, float dt)
{
    const app_balance_tuning_t *c=&current_tuning;
    app_equilibrium_debug_t *e=&app_balance_debug.equilibrium;
    *e=(app_equilibrium_debug_t){0};
    if (!c->equilibrium.mode) return true;
    e->flags=APP_EQ_VALID | (c->equilibrium.mode==2 ? APP_EQ_ON:APP_EQ_SHADOW);
    if (!eq_initialized) {
        eq_theta=eq_theta2=input->roll_rad;
        eq_rate=eq_rate2=input->roll_rate_rad_s; eq_wheel=eq_wheel2=eq_wheel_lp=wheel;
        eq_candidate=slow_correction;
        eq_residual=0; eq_quiet_ms=0;
        eq_initialized=true; e->flags|=APP_EQ_SEEDED;
    }
    eq_theta+=eq_alpha*(input->roll_rad-eq_theta);
    eq_rate+=eq_alpha*(input->roll_rate_rad_s-eq_rate);
    eq_wheel+=eq_alpha*(wheel-eq_wheel);
    float dq=eq_alpha*(eq_rate-eq_rate2);
    float dw=eq_alpha*(eq_wheel-eq_wheel2);
    eq_theta2+=eq_alpha*(eq_theta-eq_theta2); eq_rate2+=dq; eq_wheel2+=dw;
    e->body_term_rad=APP_EQUILIBRIUM_J_OVER_G*dq/dt;
    e->wheel_term_rad=APP_EQUILIBRIUM_JW_OVER_G*dw/dt;
    e->beta_rad=eq_theta2-e->body_term_rad-e->wheel_term_rad;
    return isfinite(e->beta_rad) && isfinite(eq_residual);
}

/* The estimate tracks load even during body motion. Only residual calibration
 * needs quiet admission. All state is private: SHADOW cannot touch slow history.
 * The torque guard limits the next-reference effect at the measured state;
 * it is NOT a nonlinear recoverability proof or a steering controller. */
static void equilibrium_advance(const app_balance_input_t *input, float dt,
                                float wheel, float filtered, float applied_slow)
{
    const app_balance_tuning_t *c=&current_tuning;
    app_equilibrium_debug_t *e=&app_balance_debug.equilibrium;
    bool source=APP_MOVING_REFERENCE_ENABLE && input->moving_reference_selected;
    bool moving_handover=c->equilibrium_moving_mode!=0;
    if(source && !eq_moving_selected) {
        eq_moving_candidate=eq_candidate; eq_moving_lp=wheel; eq_moving_age_ms=0;
    }
    if(source) {
        eq_moving_lp+=slow_alpha*(wheel-eq_moving_lp);
        if(!input->moving_feedback_valid) eq_moving_age_ms=0;
        else if(eq_moving_age_ms<APP_EQ_MOVING_SETTLE_MS) eq_moving_age_ms+=CONTROL_PERIOD_MS;
    }
    bool stopped_transition=eq_moving_selected && !source;
    eq_moving_selected=source;
    bool motion=fabsf(filtered)>c->slow.rate_gate_rad_s ||
        fabsf(input->roll_rad-c->upright_rad-eq_candidate)>c->slow.angle_gate_rad;
    bool saturated=input->previous_final_clipped ||
        (app_balance_debug.lqr.flags&APP_LQR_CLIPPED);
    if(motion) e->flags|=APP_EQ_MOTION;
    if(saturated) e->flags|=APP_EQ_SATURATION;
    if(source) e->flags|=APP_EQ_SOURCE;
    if(input->identification_active) e->flags|=APP_EQ_IDENT;
    bool quiet=!motion && !saturated && !source && !input->identification_active;
    if(!quiet) { eq_quiet_ms=0; eq_wheel_lp=wheel; }
    else {
        if(eq_quiet_ms<(uint32_t)c->slow.quiet_ms) eq_quiet_ms+=CONTROL_PERIOD_MS;
        eq_wheel_lp+=slow_alpha*(wheel-eq_wheel_lp);
    }
    bool learn=quiet && eq_quiet_ms>=(uint32_t)c->slow.quiet_ms;
    if(!learn) e->flags|=APP_EQ_RESIDUAL_HELD;
    /* Leak only the calibration residual, never beta or the manual trim.
     * No absolute-angle-zero assumption is used to detect load removal. */
    float velocity=learn ? -c->equilibrium.ki*eq_wheel_lp-
        APP_EQUILIBRIUM_RESIDUAL_LEAK_PER_S*eq_residual : 0;
    float previous_residual=eq_residual;
    float proposal=eq_residual+velocity*dt;
    float residual=clamp_symmetric(proposal,c->equilibrium.residual_limit_rad);
    if (proposal!=residual) e->flags|=APP_EQ_RESIDUAL_LIMIT;
    float lo=fmaxf(-c->equilibrium.limit_rad,-c->roll_reference_limit_rad-c->upright_rad);
    float hi=fminf(c->equilibrium.limit_rad,c->roll_reference_limit_rad-c->upright_rad);
    float target=e->beta_rad-c->upright_rad+residual;
    /* Block outward integration at the TOTAL reference bound, including beta. */
    bool outward=(target>hi && velocity>0) || (target<lo && velocity<0);
    if (!outward) eq_residual=residual;
    else e->flags|=APP_EQ_RANGE;
    target=e->beta_rad-c->upright_rad+eq_residual;
    bool move_ready=false;
    if(source && moving_handover) {
        app_fast_debug_t *f=&app_balance_debug.fast;
        f->flags|=c->equilibrium_moving_mode==2 ? APP_FAST_MOVE_ON:APP_FAST_MOVE_SHADOW;
        move_ready=input->moving_feedback_valid && eq_moving_age_ms>=APP_EQ_MOVING_SETTLE_MS &&
            !input->identification_active && !saturated &&
            fabsf(filtered)<=APP_MOVING_RATE_GATE_RAD_S &&
            fabsf(input->roll_rad-c->upright_rad-eq_candidate)<=APP_MOVING_ANGLE_GATE_RAD;
        float mean=eq_moving_lp;
        if(input->moving_mean_valid && input->moving_update_allowed && isfinite(input->moving_mean_rad_s))
            mean=input->moving_mean_rad_s;
        else f->flags|=APP_FAST_MOVE_FALLBACK;
        float vel=move_ready ? clamp_symmetric(-APP_EQ_MOVING_KI*mean,APP_EQ_MOVING_SLEW_RAD_S):0;
        float base=c->equilibrium_moving_mode==2 ? eq_candidate:eq_moving_candidate;
        target=base+vel*dt;
        f->flags|=move_ready ? APP_FAST_MOVE_READY:APP_FAST_MOVE_HELD;
        e->wheel_lp_rad_s=mean;
    }
    float bounded=fmaxf(lo,fminf(hi,target));
    float delta=bounded-eq_candidate;
    float step=clamp_symmetric(delta,c->equilibrium.slew_rad_s*dt);
    if (target!=bounded) e->flags|=APP_EQ_RANGE;
    if (step!=delta) e->flags|=APP_EQ_SLEW;
    /* Bound the torque increment caused by a candidate reference step. The
     * current candidate may already differ in SHADOW; compare at that reference.
     * Permit unwinding an existing clip, never deepen it or cross the opposite
     * torque limit. Encoder headroom bounds outward torque over a short horizon.
     * This algebra uses theta, q, wheel and LQR memory via raw_nm. */
    float angle_gain=app_balance_lqr_coefficients(c).angle;
    float raw=reference_raw(app_balance_debug.lqr.raw_nm,applied_slow,eq_candidate);
    float cap=fminf(c->loop[2].output_limit,MOTOR_TORQUE_LIMIT_NM);
    float wrel=input->reaction_wheel_speed_rad_s;
    float wcap=c->wheel_limit_rpm*RAD_S_PER_RPM;
    float upper=fminf(cap,APP_EQUILIBRIUM_JW_MIN*fmaxf(0,wcap-wrel)/APP_EQUILIBRIUM_RESERVE_HORIZON_S);
    float lower=-fminf(cap,APP_EQUILIBRIUM_JW_MIN*fmaxf(0,wcap+wrel)/APP_EQUILIBRIUM_RESERVE_HORIZON_S);
    if(upper<cap || lower>-cap) e->flags|=APP_EQ_RESERVE;
    /* Include raw itself so freezing is always feasible; a governor must not
     * force a discontinuous jump through the slew limit to repair a violation. */
    float guarded=reference_guard(raw,eq_candidate,step,lower,upper,angle_gain);
    if(guarded!=step) {
        e->flags|=APP_EQ_TORQUE_GUARD;
        /* No hidden residual windup against the torque/headroom governor. */
        if(velocity*(step-guarded)>0) {
            eq_residual=previous_residual;
            e->flags|=APP_EQ_RESIDUAL_HELD;
            target=e->beta_rad-c->upright_rad+eq_residual;
            bounded=fmaxf(lo,fminf(hi,target));
            step=clamp_symmetric(bounded-eq_candidate,c->equilibrium.slew_rad_s*dt);
            guarded=reference_guard(raw,eq_candidate,step,lower,upper,angle_gain);
        }
    }
    if(source && moving_handover) {
        app_fast_debug_t *f=&app_balance_debug.fast;
        float base=c->equilibrium_moving_mode==2 ? eq_candidate:eq_moving_candidate;
        float mr=reference_raw(app_balance_debug.lqr.raw_nm,applied_slow,base);
        float ms=clamp_symmetric(bounded-base,APP_EQ_MOVING_SLEW_RAD_S*dt);
        float mg=reference_guard(mr,base,ms,lower,upper,angle_gain);
        if(mg!=ms) e->flags|=APP_EQ_TORQUE_GUARD;
        if(move_ready && !(e->flags&APP_EQ_SEEDED)) {
            eq_moving_candidate=base+mg;
            f->moving_rate_rad_s=mg/dt;
            if(c->equilibrium_moving_mode==2) {
                eq_candidate=eq_moving_candidate;
                e->flags|=APP_EQ_READY|APP_EQ_UPDATING|APP_EQ_MOVING_UPDATE;
            } else e->flags|=APP_EQ_SETTLING;
        } else e->flags|=APP_EQ_SETTLING;
        f->moving_candidate_rad=eq_moving_candidate;
    } else if(source || input->identification_active || (e->flags&APP_EQ_SEEDED) ||
              (c->equilibrium_moving_mode==2 && stopped_transition)) {
        e->flags|=APP_EQ_SETTLING;
    } else {
        eq_candidate+=guarded;
        e->flags|=APP_EQ_READY|APP_EQ_UPDATING;
    }
    e->residual_rad=eq_residual;
    e->target_rad=target;
    e->candidate_rad=eq_candidate; e->applied_rad=applied_slow;
    if(!source || !moving_handover) e->wheel_lp_rad_s=eq_wheel_lp;
}

/* Exactly one slow state, admitted by the SELECTED controller's reference and
 * limits. A shadow LQR must never freeze or otherwise change legacy feedback. */
static bool slow_reference_update(const app_balance_input_t *input,
    const app_balance_tuning_t *c, float dt_s, uint32_t dt_ms,
    float wheel_speed, float filtered, float applied_slow, float reference,
    float shadow_raw, bool saturated)
{
    if (!c->slow.mode) return true;
    if (!equilibrium_observe(input,wheel_speed,dt_s)) { app_balance_reset(); return false; }
    if(c->equilibrium.mode) equilibrium_advance(input,dt_s,wheel_speed,filtered,applied_slow);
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
        else if (c->equilibrium.mode!=2) {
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
    if (c->equilibrium.mode) {
        app_equilibrium_debug_t *e=&app_balance_debug.equilibrium;
        if(c->equilibrium.mode==2) {
            slow_correction=eq_candidate;
            sf&=~(APP_SLOW_UPDATING|APP_SLOW_SETTLING|APP_SLOW_LIMIT|APP_SLOW_SLEW);
            if(e->flags&APP_EQ_UPDATING) sf|=APP_SLOW_UPDATING;
            if(e->flags&APP_EQ_SETTLING) sf|=APP_SLOW_SETTLING;
            if(e->flags&APP_EQ_RANGE) sf|=APP_SLOW_LIMIT;
            if(e->flags&APP_EQ_SLEW) sf|=APP_SLOW_SLEW;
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

/* Legacy controller is an independent candidate when LQR owns the actuator.
 * Diagnostic failures must not reset selected-controller or reference states. */
typedef struct { float selected, reference, shadow_raw; bool saturated; } legacy_result_t;
static bool legacy_update(const app_balance_input_t *input, const app_balance_tuning_t *c,
                          float dt_s, float filtered, float wheel_speed,
                          float applied_slow, legacy_result_t *out)
{
    if (dynamic_mode && app_balance_dynamic_blocker()!=NULL) return false;
    (void)applied_slow;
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

    /* Actual - reference: wheel torque acts oppositely on the body. Only the
     * gyro feedback branch is optionally filtered, never the rate reference. */
    const float rate_error = (rate_filter_mode == 2U ? filtered : input->roll_rate_rad_s) - rate_ref;
    const float nominal = pid_update(&app_balance_rate_pid, rate_error, dt_s);
    if (!isfinite(roll_trim) || !isfinite(rate_ref) || !isfinite(nominal)) { return false; }
    if(APP_MOMENTUM_ENABLE && dynamic_mode!=2 && c->lqr.mode!=2 && nominal!=app_balance_rate_pid.raw_output)
        app_balance_debug.momentum.flags|=APP_MOMENTUM_SATURATION;
    app_balance_debug.nominal_raw_nm = app_balance_rate_pid.raw_output;
    app_balance_debug.nominal_limited_nm = nominal;
    app_balance_debug.nominal_roll_ref_rad = roll_ref;
    app_balance_debug.nominal_rate_ref_rad_s = rate_ref;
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
            !isfinite(raw) || !isfinite(added)) { return false; }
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
    out->selected=selected;
#if APP_SLOW_REFERENCE_ENABLE
    out->reference=reference; out->shadow_raw=shadow_raw; out->saturated=saturated;
#endif
    return true;
}

static void legacy_reset(void)
{
    pid_reset(&app_balance_speed_pid); pid_reset(&app_balance_roll_pid); pid_reset(&app_balance_rate_pid);
    dynamic_initialized=false;
    app_balance_debug.nominal_raw_nm=0; app_balance_debug.nominal_limited_nm=0;
    app_balance_debug.nominal_roll_ref_rad=0; app_balance_debug.nominal_rate_ref_rad_s=0;
    app_balance_debug.rate_slow_rad_s=0; app_balance_debug.dynamic_added_nm=0;
    app_balance_debug.dynamic_shadow_nm=0; app_balance_debug.dynamic_roll_ref_rad=0;
    app_balance_debug.dynamic_rate_ref_rad_s=0; app_balance_debug.dynamic_flags=0;
}

float app_balance_update(const app_balance_input_t *input,
                         uint32_t dt_ms)
{
    const app_balance_tuning_t *c=app_balance_current_tuning();
    if (input == NULL || dt_ms != CONTROL_PERIOD_MS ||
        !isfinite(c->upright_rad) || !isfinite(c->roll_reference_limit_rad) || c->roll_reference_limit_rad<=0 ||
        !isfinite(c->loop[2].output_limit) || c->loop[2].output_limit<=0 ||
        c->loop[2].output_limit>MOTOR_TORQUE_LIMIT_NM ||
        !isfinite(c->lqr_feedback_profile) ||
        (c->lqr_feedback_profile!=0 && c->lqr_feedback_profile!=1 && c->lqr_feedback_profile!=2 && c->lqr_feedback_profile!=3) ||
        !isfinite(c->fast_mode) || !isfinite(c->equilibrium_moving_mode) ||
        !isfinite(c->fast_profile) || c->fast_profile<0 || c->fast_profile>3 || floorf(c->fast_profile)!=c->fast_profile ||
        c->fast_mode<0 || c->fast_mode>2 || floorf(c->fast_mode)!=c->fast_mode ||
        c->equilibrium_moving_mode<0 || c->equilibrium_moving_mode>2 || floorf(c->equilibrium_moving_mode)!=c->equilibrium_moving_mode ||
        (c->fast_mode && (!APP_FAST_BALANCE_ENABLE || !APP_SLOW_REFERENCE_ENABLE ||
            c->equilibrium.mode!=2 || c->lqr.mode!=2)) ||
        (c->equilibrium_moving_mode && (!APP_EQ_MOVING_ENABLE || !APP_MOVING_REFERENCE_ENABLE || c->equilibrium.mode!=2)) ||
        (c->equilibrium.mode && (!APP_EQUILIBRIUM_ENABLE || !APP_SLOW_REFERENCE_ENABLE ||
            c->lqr.mode!=2 || c->slow.mode!=2 ||
            (c->equilibrium.mode!=1 && c->equilibrium.mode!=2) ||
            (c->equilibrium.mode==2 && c->momentum.mode==2))) ||
        (c->lqr.mode && (!isfinite(c->lqr_wheel_scale) || c->lqr_wheel_scale<1 || c->lqr_wheel_scale>2 ||
            !isfinite(c->lqr_response_scale) || c->lqr_response_scale<1 || c->lqr_response_scale>1.5f ||
            (!APP_LQR_RESPONSE_ENABLE && c->lqr_response_scale!=1) ||
            !APP_LQR_ENABLE || !APP_OBSERVER_ENABLE || c->observer.mode!=2 ||
            !APP_RATE_FILTER_ENABLE || rate_filter_mode!=2 ||
            !isfinite(c->filter.cutoff_hz) || c->filter.cutoff_hz<4 || c->filter.cutoff_hz>12 ||
            (c->lqr.mode!=1 && c->lqr.mode!=2) || (c->lqr.mode==1 && dynamic_mode!=2))) ||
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
    if (!isfinite(wheel_speed)) { app_balance_reset(); return NAN; }
#if APP_SLOW_REFERENCE_ENABLE
    fast_observe(input,wheel_speed,dt_s);
#endif
    app_balance_debug.slow_applied_rad=0;
    app_balance_debug.slow_next_rad=0;
    app_balance_debug.slow_wheel_rad_s=0;
    app_balance_debug.slow_candidate_nm=0;
    app_balance_debug.slow_quiet_ms=0;
    app_balance_debug.slow_flags=0;
    app_balance_debug.lqr=(app_lqr_debug_t){0};
    const float applied_slow = c->slow.mode == 2U ? slow_correction : 0.0f;
    legacy_result_t legacy={0};
    bool legacy_valid=legacy_update(input,c,dt_s,filtered,wheel_speed,applied_slow,&legacy);
    if (!legacy_valid) {
        if (c->lqr.mode!=2) { app_balance_reset(); return NAN; }
        legacy_reset();
    }
    float selected=legacy_valid ? legacy.selected : 0;
    app_balance_debug.valid=true;
#if APP_SLOW_REFERENCE_ENABLE
    float reference=legacy.reference, shadow_raw=legacy.shadow_raw;
    bool saturated=legacy.saturated;
#endif
    if (APP_LQR_ENABLE && c->lqr.mode) {
        app_lqr_coefficients_t gains=app_balance_lqr_coefficients(c);
        app_lqr_debug_t *l=&app_balance_debug.lqr;
        l->flags=APP_LQR_VALID | (c->lqr.mode==2 ? APP_LQR_ON : APP_LQR_SHADOW);
        if (!legacy_valid) l->flags|=APP_LQR_LEGACY_UNAVAILABLE;
        if (!lqr_initialized) l->flags|=APP_LQR_SEEDED;
        l->previous_nm=lqr_previous;
        l->reference_rad=clamp_symmetric(c->upright_rad+applied_slow,c->roll_reference_limit_rad);
        l->wheel_rad_s=wheel_speed;
        l->legacy_nm=selected;
        l->raw_nm=gains.memory*lqr_previous + gains.angle*(input->roll_rad-l->reference_rad)
            + gains.rate*filtered + gains.wheel*wheel_speed;
#if APP_SLOW_REFERENCE_ENABLE
        if(c->fast_mode) {
            app_fast_debug_t *f=&app_balance_debug.fast;
            f->uncompensated_nm=APP_FAST_G_NOM*(l->reference_rad-f->beta_rad);
            f->candidate_nm=fast_at_reference(l->reference_rad);
            if(fabsf(app_balance_fast_parameters(c).gain*f->uncompensated_nm)>APP_FAST_LIMIT_NM) f->flags|=APP_FAST_LIMIT;
            f->applied_nm=c->fast_mode==2 ? f->candidate_nm:0;
            float drive=gains.angle*(input->roll_rad-l->reference_rad)+gains.rate*filtered+gains.wheel*wheel_speed;
            f->shadow_total_nm=clamp_symmetric(gains.memory*fast_shadow_previous+drive+
                (1-gains.memory)*f->candidate_nm,fminf(c->loop[2].output_limit,MOTOR_TORQUE_LIMIT_NM));
            fast_shadow_previous=f->shadow_total_nm;
            if(!isfinite(f->candidate_nm) || !isfinite(f->shadow_total_nm)) { app_balance_reset(); return NAN; }
            /* Normalize by the ACTUAL memory pole: the feedforward target
             * retains its Nm meaning when response_scale changes. */
            if(c->fast_mode==2) l->raw_nm+=(1-gains.memory)*f->applied_nm;
        }
#endif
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
            shadow_raw=gains.memory*l->previous_nm + gains.angle*(input->roll_rad-sr)
                + gains.rate*filtered + gains.wheel*wheel_speed;
#if APP_SLOW_REFERENCE_ENABLE
            if(c->fast_mode==2) shadow_raw+=(1-gains.memory)*fast_at_reference(sr);
#endif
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
