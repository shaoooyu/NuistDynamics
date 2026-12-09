#include "app_balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static app_balance_tuning_t config(void) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2; c.observer.mode=2; c.filter.mode=2; c.dynamic.mode=2;
    c.slow.mode=2; c.slow.ki=2.2e-6f; c.slow.limit_rad=.0034906585f;
    c.slow.slew_rad_s=.000104719755f; c.momentum.mode=1;
    return c;
}
int main(void) {
    app_balance_tuning_t c=config();
    app_balance_input_t in={0};
    if (!APP_EQUILIBRIUM_ENABLE) {
        c.equilibrium.mode=1; app_balance_configure(&c);
        assert(isnan(app_balance_update(&in,2)));
        c.equilibrium.mode=0; app_balance_configure(&c);
        assert(isfinite(app_balance_update(&in,2))); return 0;
    }
    /* Shadow cannot affect actual torque, memory, slow state or coordination,
     * including blocked ticks and source changes. */
    static float torques[16000],slow[16000]; static uint32_t flags[16000];
    c.momentum.mode=2;
    for(unsigned mode=0;mode<=1;++mode) {
        c.equilibrium.mode=(float)mode; app_balance_configure(&c);
        for(unsigned n=0;n<16000;++n) {
            in=(app_balance_input_t){.roll_rad=.0007f*sinf(n*.002f),
                .roll_rate_rad_s=.002f*cosf(n*.01f),.reaction_wheel_speed_rad_s=150+90*sinf(n*.001f),
                .identification_active=n>3000 && n<4000,.previous_final_clipped=n>7000 && n<7100,
                .moving_reference_selected=n>11000 && n<12000};
            float y=app_balance_update(&in,2); assert(isfinite(y));
            if(!mode) {torques[n]=y;slow[n]=app_balance_debug.slow_next_rad;flags[n]=app_balance_debug.slow_flags;}
            else assert(y==torques[n] && slow[n]==app_balance_debug.slow_next_rad && flags[n]==app_balance_debug.slow_flags);
        }
    }
    /* Analytic angular-momentum trajectory with known constant equilibrium.
     * Large motor motion must cancel, not appear as a changing external load. */
    c=config();c.equilibrium.mode=1;app_balance_configure(&c);
    const float beta=.001f,amp=.0001f,w=2.0f;
    for(unsigned n=0;n<20000;++n) {
        float t=n*.002f,q=amp*w*cosf(w*t);
        float omega=20-amp*(1+APP_EQUILIBRIUM_J_OVER_G*w*w)/(APP_EQUILIBRIUM_JW_OVER_G*w)*cosf(w*t);
        in=(app_balance_input_t){.roll_rad=beta+amp*sinf(w*t),.roll_rate_rad_s=q,.reaction_wheel_speed_rad_s=omega-q};
        assert(isfinite(app_balance_update(&in,2)));
        if(n>15000) assert(fabsf(app_balance_debug.equilibrium.beta_rad-beta)<1e-6f);
    }
    /* ON: seed without a reference step; ident/source freeze application.
     * Saturation now holds residual learning, not every reference update. */
    c=config();c.equilibrium.mode=2;app_balance_configure(&c);
    in=(app_balance_input_t){.reaction_wheel_speed_rad_s=100};
    for(unsigned n=0;n<3000;++n) {
        float prev=app_balance_debug.slow_next_rad;
        assert(isfinite(app_balance_update(&in,2)));
        assert(app_balance_debug.slow_applied_rad==prev);
        assert(fabsf(app_balance_debug.slow_next_rad-prev)<=c.equilibrium.slew_rad_s*.002f+1e-9f);
        assert(fabsf(app_balance_debug.equilibrium.residual_rad)<=c.equilibrium.residual_limit_rad);
        if(n<999) assert(app_balance_debug.slow_next_rad==0);
    }
    assert(app_balance_debug.slow_next_rad<0);
    float held=app_balance_debug.slow_next_rad,oldbeta=app_balance_debug.equilibrium.beta_rad;
    in.identification_active=true;in.roll_rad=.001f;
    for(unsigned n=0;n<1000;++n) {
        assert(isfinite(app_balance_update(&in,2)));
        assert(app_balance_debug.slow_next_rad==held);
        assert(app_balance_debug.equilibrium.flags&APP_EQ_IDENT);
        assert(!(app_balance_debug.equilibrium.flags&APP_EQ_UPDATING));
    }
    assert(app_balance_debug.equilibrium.beta_rad!=oldbeta);
    in.identification_active=false;in.previous_final_clipped=true;
    float residual=app_balance_debug.equilibrium.residual_rad;
    app_balance_update(&in,2);
    assert(app_balance_debug.equilibrium.residual_rad==residual);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_RESIDUAL_HELD);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_SATURATION);
    held=app_balance_debug.slow_next_rad;
    in.previous_final_clipped=false;in.moving_reference_selected=true;
    in.moving_mean_valid=in.moving_update_allowed=true;in.moving_mean_rad_s=100;
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    assert(app_balance_debug.slow_next_rad==held);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_SOURCE);
    assert(!(app_balance_debug.equilibrium.flags&APP_EQ_UPDATING));
    assert(isnan(app_balance_update(&in,1)));
    assert(app_balance_debug.equilibrium.flags==0);
    in=(app_balance_input_t){0};app_balance_update(&in,2);
    assert(app_balance_debug.slow_applied_rad==0);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_SEEDED);
    /* Range antiwindup must bound residual by the available TOTAL reference,
     * not merely by the independent (larger) residual limit. */
    c=config();c.equilibrium.mode=2;c.equilibrium.limit_rad=.0002f;
    app_balance_configure(&c);in=(app_balance_input_t){.reaction_wheel_speed_rad_s=100};
    for(unsigned n=0;n<20000;++n) assert(isfinite(app_balance_update(&in,2)));
    assert(fabsf(app_balance_debug.equilibrium.residual_rad)<=.0002001f);
    assert(fabsf(app_balance_debug.slow_next_rad)<=.0002001f);
    assert(app_balance_debug.slow_next_rad<-.00019f);
    /* Persistent motion cannot deadlock estimate-driven reference tracking. */
    c=config();c.equilibrium.mode=2;app_balance_configure(&c);
    bool tracked=false;
    for(unsigned n=0;n<1500;++n) {
        in=(app_balance_input_t){.roll_rad=.006f,.roll_rate_rad_s=.006f};
        app_balance_update(&in,2);
        uint32_t f=app_balance_debug.equilibrium.flags;
        if((f&APP_EQ_MOTION) && (f&APP_EQ_UPDATING) && app_balance_debug.slow_next_rad>.001f) tracked=true;
        assert(app_balance_debug.equilibrium.residual_rad==0);
    }
    assert(tracked);
    /* Near positive wheel limit, accelerating positive must not push the
     * reference farther negative and deepen an outward torque clip. */
    app_balance_configure(&c);bool guarded=false,reserve=false;
    for(unsigned n=0;n<1000;++n) {
        float prev=app_balance_debug.slow_next_rad;
        in=(app_balance_input_t){.reaction_wheel_speed_rad_s=290+.02f*n};
        assert(isfinite(app_balance_update(&in,2)));
        uint32_t f=app_balance_debug.equilibrium.flags;
        guarded|=(f&APP_EQ_TORQUE_GUARD)!=0;reserve|=(f&APP_EQ_RESERVE)!=0;
        if(app_balance_debug.lqr.raw_nm>=1.6f)
            assert(app_balance_debug.slow_next_rad>=prev-1e-8f);
    }
    assert(guarded && reserve);
    /* Changing response gain must change the reference-to-torque conversion
     * in the governor too. Test its contract across both torque directions. */
    c=config();c.equilibrium.mode=2;c.lqr_response_scale=1.5f;
    app_balance_configure(&c);
    for(unsigned n=0;n<2500;++n) {
        in=(app_balance_input_t){.roll_rad=.01f*sinf(n*.007f),
            .roll_rate_rad_s=.03f*cosf(n*.007f),.reaction_wheel_speed_rad_s=280*sinf(n*.009f)};
        assert(isfinite(app_balance_update(&in,2)));
        float raw=app_balance_debug.lqr.raw_nm;
        float next_raw=raw-4.814332377644679f*1.5f*(app_balance_debug.slow_next_rad-app_balance_debug.slow_applied_rad);
        assert(next_raw<=fmaxf(1.6f,raw)+2e-6f);
        assert(next_raw>=fminf(-1.6f,raw)-2e-6f);
    }
    /* A coordinate offset must not become an artificial release-to-zero. */
    static float refs[2500],u0[2500];
    for(unsigned shifted=0;shifted<2;++shifted) {
        c=config();c.equilibrium.mode=2;c.upright_rad=shifted*.004f;app_balance_configure(&c);
        for(unsigned n=0;n<2500;++n) {
            in=(app_balance_input_t){.roll_rad=c.upright_rad+.0002f*sinf(n*.004f),
                .roll_rate_rad_s=.0004f*cosf(n*.004f),.reaction_wheel_speed_rad_s=20};
            float u=app_balance_update(&in,2);
            if(!shifted) {refs[n]=app_balance_debug.slow_next_rad;u0[n]=u;}
            else {assert(fabsf(refs[n]-app_balance_debug.slow_next_rad)<1e-7f);assert(fabsf(u-u0[n])<2e-5f);}
        }
    }
    puts("Equilibrium v2: shadow identity, momentum cancellation, motion tracking, guards, coordinate offset, reset PASS");
    return 0;
}
