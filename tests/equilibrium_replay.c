/* Host adapter only: exercise the actual firmware kernel in an external plant. */
#include "app_balance.h"
#include <math.h>
static bool previous_clip;
void equilibrium_replay_config(unsigned mode) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
    c.slow.mode=2;c.slow.ki=2.2e-6f;c.slow.limit_rad=.003490658504f;
    c.slow.slew_rad_s=.000104719755f;c.momentum.mode=mode==2 ? 1:2;
    c.equilibrium.mode=(float)mode;
    app_balance_configure(&c);previous_clip=false;
}
void equilibrium_replay_step(float angle,float rate,float relative_wheel,float *out) {
    app_balance_input_t in={.roll_rad=angle,.roll_rate_rad_s=rate,
        .reaction_wheel_speed_rad_s=relative_wheel,.previous_final_clipped=previous_clip};
    out[0]=app_balance_update(&in,2);previous_clip=fabsf(out[0])>=1.6f;
    out[1]=app_balance_debug.slow_applied_rad;
    out[2]=app_balance_debug.equilibrium.beta_rad;
    out[3]=app_balance_debug.equilibrium.residual_rad;
    out[4]=(float)app_balance_debug.equilibrium.flags;
}
