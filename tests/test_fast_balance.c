#include "app_balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static app_balance_tuning_t config(void) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
    c.slow.mode=2;c.momentum.mode=1;c.equilibrium.mode=2;c.lqr_wheel_scale=1.5f;
    return c;
}
static float clip(float x,float lim) {return fmaxf(-lim,fminf(lim,x));}
int main(void) {
    app_balance_tuning_t c=config();app_balance_input_t in={0};
    if(!APP_FAST_BALANCE_ENABLE || !APP_EQ_MOVING_ENABLE) {
        if(!APP_FAST_BALANCE_ENABLE)c.fast_mode=1;else c.equilibrium_moving_mode=1;
        app_balance_configure(&c);assert(isnan(app_balance_update(&in,2)));return 0;
    }
    static float baseline[12000],references[12000];
    /* Both shadows must leave actual torque and reference exactly untouched,
     * including move/stop, corrupt rear telemetry, ident and saturation gates. */
    for(unsigned response=0;response<(APP_LQR_RESPONSE_ENABLE ? 2U:1U);++response)
    for(unsigned profile=0;profile<4;++profile) for(unsigned mode=0;mode<=1;++mode) {
        c=config();c.lqr_response_scale=1+.5f*response;c.fast_profile=(float)profile;c.fast_mode=c.equilibrium_moving_mode=(float)mode;app_balance_configure(&c);
        for(unsigned n=0;n<12000;++n) {
            in=(app_balance_input_t){.roll_rad=.001f*sinf(n*.003f),.roll_rate_rad_s=.003f*cosf(n*.003f),
                .reaction_wheel_speed_rad_s=20*sinf(n*.002f),.moving_reference_selected=n>3500 && n<8000,
                .moving_feedback_valid=!(n>5000 && n<5100),.identification_active=n>9000 && n<9500};
            float u=app_balance_update(&in,2);assert(isfinite(u));
            if(!mode){baseline[n]=u;references[n]=app_balance_debug.slow_next_rad;}
            else assert(u==baseline[n] && app_balance_debug.slow_next_rad==references[n]);
        }
    }
    /* Known equilibrium from angular-momentum conservation. Fast observer
     * must cancel motor-induced motion without confusing it with a load. */
    c=config();c.fast_mode=1;app_balance_configure(&c);
    for(unsigned n=0;n<10000;++n) {
        float t=n*.002f,amp=.0001f,w=2,q=amp*w*cosf(w*t);
        float omega=20-amp*(1+APP_EQUILIBRIUM_J_OVER_G*w*w)/(APP_EQUILIBRIUM_JW_OVER_G*w)*cosf(w*t);
        in=(app_balance_input_t){.roll_rad=.001f+amp*sinf(w*t),.roll_rate_rad_s=q,.reaction_wheel_speed_rad_s=omega-q};
        assert(isfinite(app_balance_update(&in,2)));
        if(n>8000)assert(fabsf(app_balance_debug.fast.beta_rad-.001f)<1e-6f);
        assert(app_balance_debug.fast.applied_nm==0);
    }
    /* Exact bounded feedforward dependence in both directions, including the
     * clip knee; governor must never deepen a present torque violation. */
    for(unsigned feedback=0;feedback<4;++feedback)
    for(unsigned profile=0;profile<4;++profile) for(unsigned response=0;response<3;++response) {
    if(!APP_LQR_RESPONSE_ENABLE && response)continue;
    c=config();c.fast_mode=2;c.fast_profile=(float)profile;c.lqr_feedback_profile=(float)feedback;
    c.lqr_response_scale=1+.25f*response;
    app_balance_configure(&c);
    app_lqr_coefficients_t gains=app_balance_lqr_coefficients(&c);
    for(unsigned n=0;n<6000;++n) {
        in=(app_balance_input_t){.roll_rad=.025f*sinf(n*.004f),.roll_rate_rad_s=.10f*cosf(n*.004f),
            .reaction_wheel_speed_rad_s=280*sinf(n*.006f)};
        float u=app_balance_update(&in,2);assert(isfinite(u) && fabsf(u)<=1.6f);
        const app_fast_debug_t *f=&app_balance_debug.fast;
        assert(fabsf(f->applied_nm)<=APP_FAST_LIMIT_NM);
        float old=c.upright_rad+app_balance_debug.slow_applied_rad;
        float next=c.upright_rad+app_balance_debug.slow_next_rad;
        float gain=app_balance_fast_parameters(&c).gain;
        float delta=(1-gains.memory)*f->blend*(clip(gain*APP_FAST_G_NOM*(next-f->beta_rad),APP_FAST_LIMIT_NM)-
            clip(gain*APP_FAST_G_NOM*(old-f->beta_rad),APP_FAST_LIMIT_NM));
        float raw=app_balance_debug.lqr.raw_nm;
        float next_raw=raw-gains.angle*(next-old)+delta;
        assert(next_raw<=fmaxf(raw,1.6f)+2e-6f && next_raw>=fminf(raw,-1.6f)-2e-6f);
        assert(fabsf(f->shadow_total_nm-u)<2e-6f);
    }
    }
    /* Startup/reset equivalence, not stale filter or private shadow memory. */
    app_balance_reset();in=(app_balance_input_t){.roll_rad=.001f};
    float first=app_balance_update(&in,2),firstff=app_balance_debug.fast.applied_nm;
    app_balance_configure(&c);assert(first==app_balance_update(&in,2));
    assert(firstff==app_balance_debug.fast.applied_nm);
    in.identification_active=true;
    for(unsigned n=0;n<300;++n)app_balance_update(&in,2);
    assert(app_balance_debug.fast.blend==0 && app_balance_debug.fast.applied_nm==0);
    assert(app_balance_debug.fast.flags&APP_FAST_IDENT);
    /* Moving fallback works beyond the old phase estimator's speed window.
     * No phase mean is fabricated; stale feedback freezes immediately. */
    c=config();c.equilibrium_moving_mode=2;app_balance_configure(&c);
    in=(app_balance_input_t){.reaction_wheel_speed_rad_s=10,.moving_reference_selected=true,.moving_feedback_valid=true};
    for(unsigned n=0;n<2500;++n) {
        float prev=app_balance_debug.slow_next_rad;
        in.roll_rad=c.upright_rad+prev;
        assert(isfinite(app_balance_update(&in,2)));
        assert(fabsf(app_balance_debug.slow_next_rad-prev)<=APP_EQ_MOVING_SLEW_RAD_S*.002f+1e-9f);
        if(n<999)assert(app_balance_debug.slow_next_rad==0);
    }
    assert(app_balance_debug.slow_next_rad<-.00005f);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_MOVING_UPDATE);
    assert(app_balance_debug.fast.flags&APP_FAST_MOVE_FALLBACK);
    float held=app_balance_debug.slow_next_rad;
    in.moving_feedback_valid=false;
    for(unsigned n=0;n<1000;++n) {app_balance_update(&in,2);assert(app_balance_debug.slow_next_rad==held);}
    in.moving_feedback_valid=true;in.moving_mean_valid=in.moving_update_allowed=true;in.moving_mean_rad_s=-10;
    for(unsigned n=0;n<2000;++n) {in.roll_rad=app_balance_debug.slow_next_rad;app_balance_update(&in,2);}
    assert(app_balance_debug.slow_next_rad>held);
    assert(!(app_balance_debug.fast.flags&APP_FAST_MOVE_FALLBACK));
    in.moving_reference_selected=false;held=app_balance_debug.slow_next_rad;
    app_balance_update(&in,2);assert(app_balance_debug.slow_next_rad==held);
    app_balance_update(&in,2);assert(app_balance_debug.equilibrium.flags&APP_EQ_UPDATING);
    c.fast_mode=2;c.lqr_response_scale=1.5f;app_balance_configure(&c);
    assert(APP_LQR_RESPONSE_ENABLE ? isfinite(app_balance_update(&in,2)) : isnan(app_balance_update(&in,2)));
    const float invalid[]={-1,.5f,4,NAN,INFINITY};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
        c=config();c.fast_profile=invalid[i];app_balance_configure(&c);
        assert(isnan(app_balance_update(&in,2)));
    }
    puts("Fast: shadow identity, momentum cancellation, bounded exact governor, reset, ident; moving fallback/health/stop handover PASS");
}
