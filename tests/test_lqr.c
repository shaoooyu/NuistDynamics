#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_balance.h"
#include "config.h"

#if APP_LQR_ENABLE
static void near(float a,double b,double tol) { assert(isfinite(a)); if(fabs(a-b)>tol) { fprintf(stderr,"%g != %g\n",a,b); assert(0); } }
#endif
static app_balance_tuning_t config(void) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.dynamic.mode=2; c.dynamic.k=112; c.dynamic.rate_low=18; c.dynamic.cutoff_hz=2.5f;
    c.filter.mode=2; c.observer.mode=2; c.upright_rad=-.0078539816f;
    c.slow.mode=2; c.momentum.mode=2;
    return c;
}
int main(void) {
    app_balance_init(); app_balance_tuning_t c=config();
    app_balance_input_t in={.roll_rad=c.upright_rad};
    c.lqr.mode=2; app_balance_configure(&c);
#if !APP_LQR_ENABLE
    assert(isnan(app_balance_update(&in,2))); puts("LQR compiled-out rejects ON"); return 0;
#else
    /* Shadow must leave outputs AND shared slow/momentum histories identical,
     * including impacts and identification holds. Candidate memory is private. */
    static float output[8000],slow[8000];
    static uint32_t flags[8000];
    c.lqr_response_scale=APP_LQR_RESPONSE_ENABLE ? 1.5f : 1;
    for(unsigned mode=0;mode<2;++mode) {
        c.lqr.mode=(float)mode; app_balance_configure(&c);
        float previous=0;
        for(unsigned n=0;n<8000;++n) {
            in=(app_balance_input_t){.roll_rad=c.upright_rad+.0001f*sinf(n*.003f),
                .roll_rate_rad_s=n>3000 && n<3100 ? .15f : .0001f,
                .reaction_wheel_speed_rad_s=3, .identification_active=n>5000 && n<5500};
            float y=app_balance_update(&in,2);
            if(!mode) {output[n]=y;slow[n]=app_balance_debug.slow_next_rad;flags[n]=app_balance_debug.slow_flags;}
            else {
                assert(y==output[n] && slow[n]==app_balance_debug.slow_next_rad && flags[n]==app_balance_debug.slow_flags);
                assert(app_balance_debug.lqr.previous_nm==previous);
                previous=app_balance_debug.lqr.limited_nm;
                assert(app_balance_debug.lqr.legacy_nm==y);
            }
        }
        assert(slow[7999]<0);
    }
    /* DC limit and frequency response computed independently from the
     * screened discrete transfer function, not from firmware macros. */
    c.lqr.mode=2; c.slow.mode=0; c.momentum.mode=0;
    const double frequencies[]={.55,.7,3,10,20,40,80},pi=3.141592653589793;
    const float cutoffs[]={4,6,8,10,12};
    for(unsigned cutoff=0;cutoff<5;++cutoff) {
    c.filter.cutoff_hz=cutoffs[cutoff];
    for(unsigned response=0;response<2;++response) {
    c.lqr_response_scale=response ? 1.5f : 1;
#if !APP_LQR_RESPONSE_ENABLE
    if(response) {app_balance_configure(&c);assert(isnan(app_balance_update(&in,2)));continue;}
#endif
    for(unsigned f=0;f<7;++f) {
        app_balance_configure(&c); double re=0,im=0;
        for(unsigned n=0;n<15000;++n) {
            double ph=2*pi*frequencies[f]*n*.002;
            in=(app_balance_input_t){.roll_rad=c.upright_rad,.roll_rate_rad_s=.001f*(float)cos(ph)};
            in.reaction_wheel_speed_rad_s=-in.roll_rate_rad_s; /* isolate gyro path */
            float y=app_balance_update(&in,2);
            assert(y==app_balance_debug.lqr.limited_nm);
            if(n>=5000) { re+=y*cos(ph)/5000; im-=y*sin(ph)/5000; }
        }
        double w=2*pi*frequencies[f]*.002;
        double memory=1-c.lqr_response_scale*(1-.9624025050933873);
        double rate=1.1485699847787554*c.lqr_response_scale;
        double x=tan(w/2)/tan(pi*c.filter.cutoff_hz*.002),a=1-memory*cos(w),b=memory*sin(w);
        double d=(1+x*x)*(a*a+b*b);
        near((float)re,.001*rate*(a-x*b)/d,3e-7);
        near((float)im,-.001*rate*(b+x*a)/d,3e-7);
    }
    }
    }
    const float bad_cutoffs[]={0,3.99f,12.01f,NAN,INFINITY};
    c.lqr_response_scale=1;
    for(unsigned i=0;i<5;++i) {
        c.filter.cutoff_hz=bad_cutoffs[i];app_balance_configure(&c);
        assert(isnan(app_balance_update(&in,2)));
    }
    c.filter.cutoff_hz=8;
    c.lqr_response_scale=1;
    /* LQR has ONE absolute wheel term, no hidden legacy W/K reference. */
    app_balance_configure(&c);
    in=(app_balance_input_t){.roll_rad=c.upright_rad,.reaction_wheel_speed_rad_s=10};
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.037909583737,2e-6);
#if APP_LQR_RESPONSE_ENABLE
    c.lqr_response_scale=1.5f;app_balance_configure(&c);
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.037909583737,2e-6);
    /* All scales must keep the angle DC gain, not only the wheel term. */
    in=(app_balance_input_t){.roll_rad=c.upright_rad+.0001f};
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.012805f,3e-5);
#endif
    c.lqr_response_scale=NAN;app_balance_configure(&c);assert(isnan(app_balance_update(&in,2)));
    c.lqr_response_scale=1.6f;app_balance_configure(&c);assert(isnan(app_balance_update(&in,2)));
    c.lqr_response_scale=1;
    in=(app_balance_input_t){.roll_rad=c.upright_rad,.reaction_wheel_speed_rad_s=10};
    c.lqr_wheel_scale=2;app_balance_configure(&c);
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.075819167474,4e-6);
    c.lqr_wheel_scale=NAN;app_balance_configure(&c);
    assert(isnan(app_balance_update(&in,2)));
    c.lqr_wheel_scale=3;app_balance_configure(&c);
    assert(isnan(app_balance_update(&in,2)));
    c.lqr_wheel_scale=1;
    c.dynamic.w=.5f; c.dynamic.k=20; c.dynamic.rate_low=99;
    app_balance_configure(&c);
    for(unsigned n=0;n<2000;++n) app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.037909583737,2e-6);
    /* A failed legacy diagnostic cannot reset LQR memory, shared reference
     * history or selected torque. Compare the entire trajectory bit for bit. */
    c=config(); c.lqr.mode=2;
    for(unsigned pass=0;pass<2;++pass) {
        app_balance_configure(&c);
        for(unsigned n=0;n<8000;++n) {
            in=(app_balance_input_t){.roll_rad=c.upright_rad+.0001f*sinf(n*.003f),
                .roll_rate_rad_s=.0001f,.reaction_wheel_speed_rad_s=3};
            if(pass && n==1234) app_balance_rate_pid.derivative=NAN;
            float y=app_balance_update(&in,2);
            if(!pass) {output[n]=y;slow[n]=app_balance_debug.slow_next_rad;flags[n]=app_balance_debug.slow_flags;}
            else {
                assert(y==output[n] && slow[n]==app_balance_debug.slow_next_rad && flags[n]==app_balance_debug.slow_flags);
                assert(!!(app_balance_debug.lqr.flags&APP_LQR_LEGACY_UNAVAILABLE)==(n==1234));
            }
        }
    }
    c.lqr.mode=1;app_balance_configure(&c);app_balance_rate_pid.derivative=NAN;
    assert(isnan(app_balance_update(&in,2))); /* Here legacy owns the actuator. */
    c.lqr.mode=2;c.loop[2].output_limit=NAN;app_balance_configure(&c);
    assert(isnan(app_balance_update(&in,2))); /* Shared protection is mandatory. */
    c=config();c.lqr.mode=2;c.slow.mode=0;c.momentum.mode=0;
    /* Windup prevention, independent clip memory, immediate reversal, reset. */
    c.loop[2].output_limit=.2f; app_balance_configure(&c);
    in=(app_balance_input_t){.roll_rad=c.upright_rad+.1f};
    for(unsigned n=0;n<500;++n) near(app_balance_update(&in,2),.2,1e-7);
    assert(app_balance_debug.lqr.flags&APP_LQR_CLIPPED);
    in.roll_rad=c.upright_rad-.1f; near(app_balance_update(&in,2),-.2,1e-7);
    app_balance_reset(); in.roll_rad=c.upright_rad;
    near(app_balance_update(&in,2),0,1e-7); assert(app_balance_debug.lqr.flags&APP_LQR_SEEDED);
    assert(app_balance_debug.lqr.previous_nm==0);
    assert(isnan(app_balance_update(&in,4))); in.roll_rad=NAN;
    assert(isnan(app_balance_update(&in,2)) && !app_balance_debug.valid);
    /* Shared slow path also operates when the legacy branch is OFF. */
    c=config(); c.dynamic.mode=0; c.lqr.mode=2; app_balance_configure(&c);
    in=(app_balance_input_t){.roll_rad=c.upright_rad,.reaction_wheel_speed_rad_s=3};
    for(unsigned n=0;n<4000;++n) assert(isfinite(app_balance_update(&in,2)));
    assert(app_balance_debug.slow_next_rad<0 && (app_balance_debug.slow_flags&APP_SLOW_UPDATING));
    float before=app_balance_debug.slow_next_rad;
    in.identification_active=true; app_balance_update(&in,2);
    assert(app_balance_debug.slow_next_rad==before && (app_balance_debug.slow_flags&APP_SLOW_IDENT));
    c=config();c.lqr_feedback_profile=1;
    for(unsigned mode=0;mode<=1;++mode) {
        c.lqr.mode=(float)mode;app_balance_configure(&c);
        for(unsigned n=0;n<8000;++n) {
            in=(app_balance_input_t){.roll_rad=.001f*sinf(n*.003f),.roll_rate_rad_s=.002f,
                .reaction_wheel_speed_rad_s=10,.identification_active=n>5000 && n<5500};
            float y=app_balance_update(&in,2);
            if(!mode){output[n]=y;slow[n]=app_balance_debug.slow_next_rad;}
            else assert(y==output[n] && slow[n]==app_balance_debug.slow_next_rad);
        }
    }
    /* Feedback profile changes actual gains, never the stored legacy K/W. */
    c=config();c.lqr.mode=2;c.slow.mode=0;c.momentum.mode=0;c.lqr_feedback_profile=1;
    c.lqr_wheel_scale=1.75f;app_balance_configure(&c);
    in=(app_balance_input_t){.roll_rad=c.upright_rad+.0001f};
    for(unsigned n=0;n<2000;++n)app_balance_update(&in,2);
    near(app_balance_debug.lqr.limited_nm,.0140855,3e-5);
    const float bad_profiles[]={-1,.5f,4,NAN,INFINITY};
    for(unsigned i=0;i<5;++i) {
        c.lqr_feedback_profile=bad_profiles[i];app_balance_configure(&c);
        assert(isnan(app_balance_update(&in,2)));
    }
    puts("LQR: shadow identity, private memory, frequency response, wheel sign, saturation recovery, shared slow state PASS");
    return 0;
#endif
}
