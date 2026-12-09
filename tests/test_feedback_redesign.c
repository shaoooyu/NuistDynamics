#include "app_balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.slow.mode=0;c.momentum.mode=0;
    for(unsigned profile=2;profile<=3;++profile) {
    c.lqr_feedback_profile=(float)profile;c.lqr_response_scale=1;c.lqr_wheel_scale=1;
    app_lqr_coefficients_t base=app_balance_lqr_coefficients(&c);
    if(profile==2)assert(base.memory==APP_LQR_RF2_MEMORY && base.angle==APP_LQR_RF2_ANGLE &&
        base.rate==APP_LQR_RF2_RATE && base.wheel==APP_LQR_RF2_WHEEL);
    else assert(base.memory==APP_LQR_D50_MEMORY && base.angle==APP_LQR_D50_ANGLE &&
        base.rate==APP_LQR_D50_RATE && base.wheel==APP_LQR_D50_WHEEL);
    for(unsigned rs=0;rs<3;++rs)for(unsigned ws=0;ws<3;++ws) {
        c.lqr_response_scale=1+.25f*rs;c.lqr_wheel_scale=1+.5f*ws;
        app_lqr_coefficients_t g=app_balance_lqr_coefficients(&c);
        assert(fabsf(g.angle/(1-g.memory)-base.angle/(1-base.memory))<.001f);
        assert(fabsf(g.rate/(1-g.memory)-base.rate/(1-base.memory))<.001f);
        assert(fabsf(g.wheel/(1-g.memory)-c.lqr_wheel_scale*base.wheel/(1-base.memory))<1e-6f);
        app_balance_configure(&c);float previous=0;
        for(unsigned n=0;n<10000;++n) {
            app_balance_input_t in={.roll_rad=c.upright_rad+.02f*sinf(n*.013f),
                .roll_rate_rad_s=.15f*cosf(n*.019f),.reaction_wheel_speed_rad_s=100*sinf(n*.004f)};
            float out=app_balance_update(&in,2);const app_lqr_debug_t *l=&app_balance_debug.lqr;
            float expected=g.memory*previous+g.angle*(in.roll_rad-l->reference_rad)+g.rate*app_balance_debug.rate_filtered_rad_s+g.wheel*l->wheel_rad_s;
            assert(isfinite(out) && fabsf(out)<=c.loop[2].output_limit);
            assert(fabsf(l->raw_nm-expected)<2e-6f);
            assert(l->previous_nm==previous);previous=l->limited_nm;
        }
    }
    }
    puts("RF2/D50: independent four gains, normalized scaling, recurrence and bounded memory PASS");
}
