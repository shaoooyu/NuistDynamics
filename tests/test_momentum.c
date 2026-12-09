#include "app_balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static app_balance_tuning_t c;
static app_balance_input_t in;
static void setup(unsigned mode, float rpm)
{
    c=*app_balance_defaults(); c.dynamic.mode=2; c.filter.mode=2;
    c.slow.mode=2; c.slow.ki=2.2e-6f;
    c.slow.slew_rad_s=.006f/57.2957795131f;
    c.slow.limit_rad=.2f/57.2957795131f;
    c.momentum.mode=(float)mode;
    app_balance_configure(&c);
    in=(app_balance_input_t){.reaction_wheel_speed_rad_s=rpm*RAD_S_PER_RPM};
}
static float step(void)
{
    /* Track the requested angle to isolate the slow loop, not a plant model. */
    in.roll_rad=app_balance_debug.slow_next_rad-c.dynamic.w/c.dynamic.k*
        (in.reaction_wheel_speed_rad_s+in.roll_rate_rad_s);
    float u=app_balance_update(&in,CONTROL_PERIOD_MS);
    assert(isfinite(u)); return u;
}
static void run(unsigned ticks) { while(ticks--) (void)step(); }
int main(void)
{
    static float baseline[8000], reference[8000];
    setup(0,2400);
    for(unsigned n=0;n<8000;++n) { baseline[n]=step(); reference[n]=app_balance_debug.slow_next_rad; }
    setup(1,2400);
    for(unsigned n=0;n<8000;++n) {
        assert(step()==baseline[n]); assert(app_balance_debug.slow_next_rad==reference[n]);
        if(n<2499) assert(app_balance_debug.momentum.gain==1);
    }
    app_momentum_debug_t m=app_balance_debug.momentum;
    assert(m.flags&APP_MOMENTUM_READY); assert(m.gain==2);
    assert(m.candidate_rate_rad_s<m.applied_rate_rad_s);
    assert(fabsf(m.positive_margin_rpm-600)<.01f);
    assert(fabsf(m.negative_margin_rpm-5400)<.01f);
    assert(isnan(m.outward_horizon_s));
    assert(!(m.flags&APP_MOMENTUM_COORDINATING));

    /* ON is exactly legacy below the pressure threshold. */
    setup(0,200); for(unsigned n=0;n<8000;++n) { baseline[n]=step(); reference[n]=app_balance_debug.slow_next_rad; }
    setup(2,200); for(unsigned n=0;n<8000;++n) {
        assert(step()==baseline[n]); assert(app_balance_debug.slow_next_rad==reference[n]);
    }
    for(int sign=-1;sign<=1;sign+=2) {
        setup(2,sign*2400);
        for(unsigned n=0;n<20000;++n) {
            float previous=app_balance_debug.slow_next_rad; step();
            assert(fabsf(app_balance_debug.slow_next_rad-previous)<=c.momentum.slew_max_rad_s*.002f+1e-9f);
            assert(fabsf(app_balance_debug.slow_next_rad)<=c.slow.limit_rad);
        }
        assert(fabsf(app_balance_debug.slow_next_rad+sign*c.slow.limit_rad)<1e-7f);
        assert(app_balance_debug.momentum.flags&APP_MOMENTUM_RANGE);
        assert(app_balance_debug.momentum.applied_rate_rad_s==0);
        /* Reverse the measured wheel speed: old mean must not boost the wrong sign. */
        in.reaction_wheel_speed_rad_s=-in.reaction_wheel_speed_rad_s;
        step(); assert(app_balance_debug.momentum.gain==1);
        assert(app_balance_debug.momentum.flags&APP_MOMENTUM_SIGN);
        run(6000);
        assert(fabsf(app_balance_debug.slow_next_rad)<c.slow.limit_rad*.9f);
    }

    /* External guards always win, even at high wheel speed. */
    setup(2,2400); run(4000); assert(app_balance_debug.momentum.flags&APP_MOMENTUM_COORDINATING);
    float held=app_balance_debug.slow_next_rad;
    in.identification_active=true; run(100);
    assert(app_balance_debug.slow_next_rad==held);
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_IDENT);
    assert(app_balance_debug.momentum.candidate_rate_rad_s==0);
    in.identification_active=false; in.previous_final_clipped=true; run(100);
    assert(app_balance_debug.slow_next_rad==held);
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_SATURATION);
    in.previous_final_clipped=false; in.roll_rate_rad_s=.1f; run(500);
    assert(app_balance_debug.slow_next_rad==held);
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_MOTION);
    in.roll_rate_rad_s=0; run(4000);
    in.moving_reference_selected=true; in.moving_mean_valid=false;
    held=app_balance_debug.slow_next_rad; run(100);
    assert(app_balance_debug.slow_next_rad==held);
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_SOURCE);
    in.moving_mean_valid=true; in.moving_update_allowed=true;
    in.moving_mean_rad_s=2000*RAD_S_PER_RPM; step();
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_COORDINATING);
    in.moving_mean_rad_s=-2000*RAD_S_PER_RPM; step();
    assert(app_balance_debug.momentum.gain==1);
    assert(app_balance_debug.momentum.flags&APP_MOMENTUM_SIGN);

    /* Monitor trend is seeded, sign symmetric and independent of slow gates. */
    for(int sign=-1;sign<=1;sign+=2) {
        setup(1,sign*1000); in.identification_active=true;
        for(unsigned n=0;n<20000;++n) {
            in.reaction_wheel_speed_rad_s=sign*(1000+20*n*.002f)*RAD_S_PER_RPM; step();
        }
        m=app_balance_debug.momentum;
        assert(fabsf(m.trend_rpm_s-sign*20)<.2f);
        assert(m.flags&APP_MOMENTUM_OUTWARD);
        assert(fabsf(m.outward_horizon_s-60)<1);
        assert(m.applied_rate_rad_s==0);
    }
    app_balance_reset(); assert(app_balance_debug.momentum.flags==0);
    step(); assert(!(app_balance_debug.momentum.flags&APP_MOMENTUM_READY));
    in.roll_rad=NAN; assert(isnan(app_balance_update(&in,2)));
    assert(app_balance_debug.momentum.flags==0);
    puts("Momentum: exact shadow/below-threshold identity, signed margins/trend, admission, reversal, shared antiwindup and reset PASS");
}
