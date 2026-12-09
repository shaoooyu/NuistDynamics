#include "app_moving_bias.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static app_balance_tuning_t c;
static app_moving_bias_input_t rear;
static float prior;
static unsigned ticks;
static void setup(unsigned mode) {
    c=*app_balance_defaults(); c.dynamic.mode=2; c.filter.mode=2;
    c.dynamic.k=112; c.dynamic.rate_low=18; c.dynamic.cutoff_hz=2.5f;
    c.slow.mode=mode; c.slow.ki=2.2e-6f;
    c.slow.limit_rad=.0034906585f; c.slow.slew_rad_s=.000104719755f;
    app_balance_configure(&c); app_moving_bias_reset(); prior=0; ticks=0;
    rear=(app_moving_bias_input_t){.rear_enabled=true,.rear_output_enabled=true,.rear_valid=true,.rear_rpm=30,.target_rpm=30};
}
static float step(float q, bool ident, bool clipped) {
    float t=ticks++*.002f;
    float wheel=20+30*sinf(6.28318530718f*.25f*t);
    rear.wheel_rad_s=wheel; rear.actual_reference_rad=prior;
    rear.guarded=ident || clipped || fabsf(q)>APP_MOVING_RATE_GATE_RAD_S;
    app_moving_bias_update(&rear,&c,2);
    app_balance_input_t in={.roll_rad=0,.roll_rate_rad_s=q,
        .reaction_wheel_speed_rad_s=wheel-q,
        .identification_active=ident,.previous_final_clipped=clipped,
        .moving_reference_selected=!!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED),
        .moving_mean_valid=!!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID),
        .moving_update_allowed=app_moving_bias_update_allowed(),
        .moving_mean_rad_s=app_moving_bias_debug.mean_rad_s};
    float u=app_balance_update(&in,2); assert(isfinite(u));
    if (c.slow.mode==2) assert(app_balance_debug.slow_applied_rad==prior);
    else assert(app_balance_debug.slow_applied_rad==0);
    float next=app_balance_debug.slow_next_rad;
    assert(fabsf(next-prior)<=c.slow.slew_rad_s*.002f+1e-9f);
    assert(fabsf(next)<=c.slow.limit_rad+1e-9f);
    prior=next;
    app_moving_bias_feedback(&app_balance_debug,ident||clipped||
        (in.moving_reference_selected && (app_balance_debug.slow_flags&APP_SLOW_MOTION))||
        (app_balance_debug.slow_flags&APP_SLOW_SATURATION));
    assert(app_moving_bias_debug.proposal_reference_rad==next);
    if (c.slow.mode==2 && (app_moving_bias_debug.flags&APP_BIAS_INTEGRATING))
        assert(fabsf(app_moving_bias_debug.proposal_rate_rad_s-
            app_moving_bias_debug.proposal_delta_rad/.002f)<1e-7f);
    if (app_moving_bias_debug.flags&APP_BIAS_INTEGRATING) {
        assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID);
        assert(app_balance_debug.slow_flags&APP_SLOW_UPDATING);
    }
    return u;
}
static void run(unsigned n) { for(unsigned i=0;i<n;++i) step(.01f,false,false); }
static void freezes_and_transitions(void) {
    setup(2); run(2400); assert(prior==0); // 1 s settling + 4 s history
    run(1100); assert(prior<-.00007f); // q=.57 deg/s exceeds OLD gate
    float saved=prior;
    rear.target_rpm=20; rear.rear_rpm=20;
    step(.01f,false,false); assert(prior==saved);
    assert(app_moving_bias_debug.flags&APP_BIAS_SETTLING);
    run(3400); assert(prior==saved); run(200); assert(prior<saved);
    saved=prior; rear.rear_valid=false; run(4000); assert(prior==saved);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_ON);
    rear.rear_valid=true; run(3600); assert(prior<saved);
    saved=prior; step(.05f,false,false); assert(prior==saved);
    assert(app_moving_bias_debug.flags&APP_BIAS_GUARDED);
    run(2900); assert(prior==saved); run(200); assert(prior<saved);
    saved=prior; step(.01f,true,false); assert(prior==saved);
    run(3100); saved=prior; step(.01f,false,true); assert(prior==saved);
    run(3100); saved=prior;
    rear.rear_rpm=30; // target still20: reject tracking error
    step(.01f,false,false); assert(prior==saved);
    assert(app_moving_bias_debug.flags&APP_BIAS_TRACKING);
    assert(app_moving_bias_debug.flags&APP_BIAS_TRACKING_HOLD);
    assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID); // history survives hold
    rear.rear_rpm=20; run(3100); saved=prior;
    rear.rear_enabled=false; rear.rear_output_enabled=false;
    run(2000); assert(prior==saved); // coast, not stationary
    rear.rear_valid=false; run(1000); assert(prior==saved); // stale coast feedback
    rear.rear_valid=true; rear.rear_rpm=0;
    for(unsigned i=0;i<499;++i) step(0,false,false);
    assert(prior==saved); assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED);
    step(0,false,false); assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED));
    // Original stationary quiet admission restarts; shared state preserved.
    for(unsigned i=0;i<950;++i) step(0,false,false);
    assert(prior==saved);
    for(unsigned i=0;i<300;++i) step(0,false,false);
    assert(prior!=saved);
    app_balance_reset(); app_moving_bias_reset();
    assert(app_balance_debug.slow_next_rad==0);
}
static void no_double_integration_and_shadow(void) {
    setup(2); rear.rear_rpm=rear.target_rpm=30;
    run(3500);
    float before=prior, mean=app_moving_bias_debug.mean_rad_s;
    step(.01f,false,false);
    // Sole integral must advance once, not once in each module.
    assert(fabsf((prior-before)-(-c.slow.ki*mean*.002f))<1e-9f);
    static float baseline[5000];
    setup(0); for(unsigned i=0;i<5000;++i) baseline[i]=step(.01f,false,false);
    setup(1); for(unsigned i=0;i<5000;++i) {
        assert(step(.01f,false,false)==baseline[i]);
        assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_ON));
        assert(app_moving_bias_debug.proposal_delta_rad==0);
    }
    assert(prior<0);
    setup(2); for(unsigned i=0;i<5000;++i) {
        float u=step(.01f,false,false);
        assert(fabsf(u-baseline[i]+c.dynamic.k*app_balance_debug.slow_applied_rad)<1e-5f);
    }
    setup(2); run(150000); assert(prior<=-.99f*c.slow.limit_rad);
    assert(app_balance_debug.slow_flags&APP_SLOW_LIMIT);
}
static void speed_ripple_and_age(void) {
    setup(2); rear.target_rpm=20;
    unsigned valid=0,held_valid=0; uint32_t reset_count=0;
    for (unsigned i=0;i<15000;++i) {
        rear.rear_rpm=20+6*sinf(6.28318530718f*.5f*i*.002f);
        step(.01f,false,false);
        uint32_t f=app_moving_bias_debug.flags;
        if (i==5000) reset_count=app_moving_bias_debug.resets;
        if(i>5000) assert(app_moving_bias_debug.resets==reset_count);
        if(f&APP_BIAS_CYCLE_VALID) {
            ++valid;
            if(f&APP_BIAS_TRACKING_HOLD) {
                ++held_valid; assert(!(f&APP_BIAS_INTEGRATING));
            }
        }
    }
    assert(valid>10000 && held_valid>1000 && prior<0);
    setup(2);rear.target_rpm=20;rear.rear_rpm=5;
    run(20000); // two turns would need24s, older than allowed10s
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID));
    assert(app_moving_bias_debug.flags&APP_BIAS_WINDOW_OLD);
    assert(app_moving_bias_debug.window_s<=10.05f);
    assert(prior==0);
    rear.rear_rpm=20;run(4000);
    assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID);
    assert(app_moving_bias_debug.window_s<=10);
    assert(prior<0);
    rear.rear_rpm=-20;step(.01f,false,false);
    assert(app_moving_bias_debug.flags&APP_BIAS_SPEED_RANGE);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID));
    rear.target_rpm=-20;run(4000);
    assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID);
}
static void faulted_stop_and_zero_target(void) {
    setup(2);run(4000);float saved=prior;
    rear.rear_fault=true; step(0,false,false);
    assert(prior==saved && (app_moving_bias_debug.flags&APP_BIAS_REAR_FAULT));
    // A drive fault never grants moving adaptation, nor falsely proves stop.
    rear.rear_enabled=false;rear.rear_rpm=0;run(1000);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED); // output still on
    rear.rear_output_enabled=false;rear.rear_valid=false;run(1000);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED); // stale observation
    rear.rear_valid=true;
    for(unsigned i=0;i<499;++i)step(0,false,false);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED);
    step(0,false,false);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED));
    assert(app_moving_bias_debug.flags&APP_BIAS_REAR_FAULT); // fault not cleared
    assert(prior==saved);
    for(unsigned i=0;i<1200;++i)step(0,false,false);
    assert(prior!=saved); // stationary S1 resumes after its own quiet admission
    setup(2);run(4000);rear.target_rpm=0;rear.rear_rpm=0;
    for(unsigned i=0;i<1000;++i)step(0,false,false);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED));
    assert(rear.rear_output_enabled); // target zero with speed loop enabled
    rear.target_rpm=20;rear.rear_rpm=20;step(0,false,false);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID));
}
int main(void) {
    freezes_and_transitions(); no_double_integration_and_shadow();
    speed_ripple_and_age();faulted_stop_and_zero_target();
    puts("Moving reference ON: shared state, source transitions, guards, shadow identity and bounds PASS");
}
