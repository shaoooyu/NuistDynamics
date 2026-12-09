/* Deterministic comparison against pre-refactor kernel; synthetic inputs,
 * not a plant simulation or a hardware stability assertion. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_balance.h"
int main(int argc,char **argv) {
    assert(argc==2); FILE *out=fopen(argv[1],"wb"); assert(out);
    app_balance_init();
    for(unsigned scenario=0;scenario<8;++scenario) {
        app_balance_tuning_t c=*app_balance_defaults();
        c.observer.mode=2;c.filter.mode=2;c.upright_rad=-.007f;
        c.dynamic.mode=scenario ? 2:0;
        c.lqr.mode=scenario<2 ? 0:scenario==2 ? 1:2;
        c.slow.mode=scenario ? 2:0;
        c.momentum.mode=scenario ? 1:0;
        c.equilibrium.mode=scenario>=4 ? 2:0;
        c.fast_mode=scenario>=5 ? 2:0;
        c.fast_profile=scenario>=5 ? scenario-5:0;
        c.equilibrium_moving_mode=scenario>=5 ? 2:0;
        c.lqr_wheel_scale=1.5f;
        app_balance_configure(&c);
        for(unsigned n=0;n<10000;++n) {
            app_balance_input_t in={
                .roll_rad=c.upright_rad+.004f*sinf(n*.002f),
                .roll_rate_rad_s=.004f*cosf(n*.002f),
                .reaction_wheel_speed_rad_s=40*sinf(n*.001f),
                .previous_final_clipped=n>2000 && n<2050,
                .identification_active=n>3000 && n<3200,
                .moving_reference_selected=n>5000 && n<8000,
                .moving_feedback_valid=n>5000 && n<8000,
                .moving_mean_valid=n>6000 && n<8000,
                .moving_update_allowed=n>6000 && n<8000,
                .moving_mean_rad_s=4
            };
            if(n>4000 && n<4020)in.roll_rate_rad_s=.3f;
            float torque=app_balance_update(&in,2);assert(isfinite(torque));
            assert(fwrite(&torque,sizeof(torque),1,out)==1);
            assert(fwrite(&app_balance_debug,sizeof(app_balance_debug),1,out)==1);
        }
    }
    assert(fclose(out)==0);
}
