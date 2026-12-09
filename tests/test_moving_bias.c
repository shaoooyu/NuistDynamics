#include "app_moving_bias.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static app_balance_tuning_t tuning(void) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.dynamic.mode=2; c.filter.mode=2; c.slow.mode=2;
    c.slow.ki=2.2e-6f; c.slow.limit_rad=.0034906585f;
    c.slow.slew_rad_s=.000104719755f;
    return c;
}
#if APP_MOVING_BIAS_SHADOW_ENABLE
static void harmonic(float rpm,float bias) {
    app_balance_tuning_t c=tuning(); app_moving_bias_reset();
    app_moving_bias_input_t in={.rear_enabled=true,.rear_valid=true,.rear_rpm=rpm,.target_rpm=rpm};
    float max_error=0; unsigned valid=0;
    /* Include negative travel and a long run to detect cumulative phase drift.
     * 15 rpm establishes the history-capacity boundary (8-second window). */
    for(unsigned i=0;i<300000;++i) {
        float t=i*.002f,phase=6.28318530718f*fabsf(rpm)/60*t;
        in.wheel_rad_s=bias+30*sinf(.5f*phase)+12*cosf(phase)+5*sinf(1.5f*phase);
        app_moving_bias_update(&in,&c,2);
        const app_moving_bias_debug_t *b=&app_moving_bias_debug;
        assert(!(b->flags&APP_BIAS_OVERFLOW));
        if(b->flags&APP_BIAS_CYCLE_VALID) {
            ++valid; float error=fabsf(b->mean_rad_s-bias);
            if(error>max_error)max_error=error;
            assert(fabsf(b->window_s-120/fabsf(rpm))<.002f);
            assert(b->covered_turns==2);
            /* The ordinary proposal gate is closed throughout, but estimation survives. */
            assert(!(b->flags&APP_BIAS_INTEGRATING));
            assert(b->flags&APP_BIAS_GATE_CLOSED);
        }
    }
    assert(valid>290000); assert(max_error<.04f);
    printf("rpm %.0f: max harmonic rejection error %.6f rad/s\n",rpm,max_error);
}
static void validity_and_limits(void) {
    app_balance_tuning_t c=tuning();
    app_moving_bias_input_t in={.rear_enabled=true,.rear_valid=true,.rear_rpm=30,.target_rpm=30,
        .wheel_rad_s=-40,.actual_reference_rad=.001f,.proposal_allowed=true};
    app_moving_bias_reset();
    for(unsigned i=0;i<4000;++i) app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID);
    assert(app_moving_bias_debug.flags&APP_BIAS_INTEGRATING);
    assert(app_moving_bias_debug.proposal_reference_rad>.001f);
    uint32_t resets=app_moving_bias_debug.resets;
    in.target_rpm=20;
    app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_SETTLING);
    assert(!isfinite(app_moving_bias_debug.mean_rad_s));
    assert(app_moving_bias_debug.resets>resets);
    assert(app_moving_bias_debug.proposal_delta_rad==0);
    in.rear_rpm=20;
    for(unsigned i=0;i<4000;++i) app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID);
    in.rear_valid=false;app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_REAR_INVALID);
    assert(!isfinite(app_moving_bias_debug.mean_rad_s));
    in.rear_valid=true;in.rear_rpm=-20;
    app_moving_bias_update(&in,&c,2);assert(app_moving_bias_debug.flags&APP_BIAS_SPEED_RANGE);
    in.rear_enabled=false;app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_REAR_OFF);
    assert(app_moving_bias_debug.proposal_delta_rad==0);
    in.rear_enabled=true;in.rear_rpm=20;in.guarded=true;
    app_moving_bias_update(&in,&c,2);assert(app_moving_bias_debug.flags&APP_BIAS_GUARDED);
    in.guarded=false;in.wheel_rad_s=-1000;
    for(unsigned i=0;i<20000;++i) app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_SLEW);
    assert(app_moving_bias_debug.flags&APP_BIAS_LIMIT);
    assert(app_moving_bias_debug.proposal_reference_rad==c.slow.limit_rad);
    app_moving_bias_update(&in,&c,4);
    assert(app_moving_bias_debug.flags&APP_BIAS_BAD_TIME);
    in.wheel_rad_s=NAN;app_moving_bias_update(&in,&c,2);
    assert(app_moving_bias_debug.flags&APP_BIAS_BAD_INPUT);
}
#endif
static void unchanged_balance_output(void) {
    app_balance_tuning_t c=tuning(); float expected[5000];
    for(unsigned pass=0;pass<2;++pass) {
        app_balance_configure(&c); app_moving_bias_reset();
        for(unsigned i=0;i<5000;++i) {
            app_balance_input_t in={.roll_rad=.002f*sinf(i*.001f),.roll_rate_rad_s=.001f*cosf(i*.001f),
                .reaction_wheel_speed_rad_s=10+15*sinf(i*.002f)};
            float torque=app_balance_update(&in,2);
            if(!pass)expected[i]=torque;
            else {
                assert(memcmp(&torque,&expected[i],sizeof(float))==0);
                app_moving_bias_input_t b={.rear_enabled=true,.rear_valid=true,.rear_rpm=30,.target_rpm=30,
                    .wheel_rad_s=in.reaction_wheel_speed_rad_s,.actual_reference_rad=app_balance_debug.slow_applied_rad,
                    .proposal_allowed=true};
                app_moving_bias_update(&b,&c,2);
            }
        }
    }
}
int main(void) {
#if APP_MOVING_BIAS_SHADOW_ENABLE
    harmonic(15,20);harmonic(20,-30);harmonic(30,8);harmonic(-40,-10);harmonic(60,0);
    validity_and_limits();
#else
    app_moving_bias_reset();app_moving_bias_update(NULL,NULL,2);
    assert(app_moving_bias_debug.flags==0);
#endif
    unchanged_balance_output();puts("Moving bias shadow PASS");return 0;
}
