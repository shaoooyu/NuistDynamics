#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_balance.h"
#include "config.h"

static const app_balance_tuning_t tuning = {
    .loop={{.kp=.000035f,.output_limit=.05235988f},
           {.kp=12.24f,.output_limit=.5f}, {.kp=8.5f,.output_limit=1.6f}},
    .upright_rad=.001f, .roll_reference_limit_rad=.05235988f
};

#if APP_DYNAMIC_ENABLE && APP_RATE_FILTER_ENABLE
static void near(float a, float b, float tolerance) { assert(fabsf(a-b)<tolerance); }
#endif

int main(void)
{
    app_balance_init();
    assert(app_balance_dynamic_mode()==APP_DYNAMIC_DEFAULT_MODE);
    assert(app_balance_set_dynamic(0));
    app_balance_configure(&tuning);
    assert(!app_balance_set_dynamic(3));
    assert(app_balance_set_rate_filter(0));
    assert(!app_balance_set_dynamic(1));
#if APP_DYNAMIC_ENABLE && APP_RATE_FILTER_ENABLE
    assert(app_balance_set_rate_filter(2));
    assert(app_balance_dynamic_blocker()==NULL);
    app_balance_input_t in={.roll_rad=.0013f,.roll_rate_rad_s=.01f,.reaction_wheel_speed_rad_s=4};
    float nominal[1000];
    for (unsigned n=0;n<1000;++n) {
        in.roll_rate_rad_s=.012f*sinf((float)n*.03f);
        nominal[n]=app_balance_update(&in,2);
    }
    assert(app_balance_set_dynamic(1));
    assert(!app_balance_set_rate_filter(0));
    assert(!app_balance_set_rate_filter(1));
    float previous=0, previous_slow=0;
    for (unsigned n=0;n<1000;++n) {
        in.roll_rate_rad_s=.012f*sinf((float)n*.03f);
        float actual=app_balance_update(&in,2);
        assert(actual==nominal[n]); /* bit-identical shadow transparency */
        float q=app_balance_debug.rate_filtered_rad_s;
        float slow=n ? APP_DYNAMIC_B*(q+previous)+APP_DYNAMIC_A*previous_slow : q;
        assert(app_balance_debug.rate_slow_rad_s==slow);
        const float expected=100*(in.roll_rad-tuning.upright_rad)+8*q+2.5f*slow+
            .0036414f*(in.reaction_wheel_speed_rad_s+in.roll_rate_rad_s);
        near(app_balance_debug.dynamic_shadow_nm,expected,2e-7f);
        near(app_balance_debug.nominal_raw_nm+app_balance_debug.dynamic_added_nm,expected,2e-7f);
        previous=q; previous_slow=slow;
    }
    assert(app_balance_set_dynamic(2));
    float torque=app_balance_update(&in,2);
    assert(torque==app_balance_debug.dynamic_shadow_nm);
    assert(app_balance_debug.dynamic_flags & APP_DYNAMIC_SEEDED);
    assert(app_balance_debug.roll_ref_rad==app_balance_debug.dynamic_roll_ref_rad);
    assert(app_balance_current_tuning()->loop[0].kp==tuning.loop[0].kp);
    assert(isnan(app_balance_update(&in,4)));
    assert(!app_balance_debug.dynamic_flags);
    app_balance_update(&in,2);
    assert(app_balance_debug.dynamic_flags & APP_DYNAMIC_SEEDED);
    in.roll_rate_rad_s=NAN; assert(isnan(app_balance_update(&in,2)));
    assert(!app_balance_debug.valid);

    /* Keep absolute wheel speed zero to isolate the rate path. Fourier
     * projection checks magnitude AND phase against two prewarped filters. */
    const double pi=3.141592653589793;
    const double frequencies[]={.55,.7,1.5,8,22};
    for (unsigned j=0;j<5;++j) {
        const double f=frequencies[j];
        app_balance_reset(); double re=0, im=0;
        for (unsigned n=0;n<15000;++n) {
            double ph=2*pi*f*n*.002;
            in.roll_rad=tuning.upright_rad;
            in.roll_rate_rad_s=(float)(.01*cos(ph));
            in.reaction_wheel_speed_rad_s=-in.roll_rate_rad_s;
            float y=app_balance_update(&in,2);
            if (n>=5000) { re+=y*cos(ph)*2/10000; im-=y*sin(ph)*2/10000; }
        }
        const double x=tan(pi*f/500)/tan(pi*8/500);
        const double z=tan(pi*f/500)/tan(pi*1.5/500);
        const double shelf_re=8+2.5/(1+z*z), shelf_im=-2.5*z/(1+z*z);
        const double expected_re=.01*(shelf_re+x*shelf_im)/(1+x*x);
        const double expected_im=.01*(shelf_im-x*shelf_re)/(1+x*x);
        assert(fabs(re-expected_re)<2e-6 && fabs(im-expected_im)<2e-6);
    }
    /* Reference clamps and TOTAL torque clamp apply after the extra path. */
    app_balance_tuning_t limited=tuning;
    limited.loop[0].output_limit=.001f;
    limited.roll_reference_limit_rad=.001f;
    limited.loop[1].output_limit=.002f;
    limited.loop[2].output_limit=.1f;
    app_balance_configure(&limited);
    in=(app_balance_input_t){.roll_rad=-.02f,.roll_rate_rad_s=1,.reaction_wheel_speed_rad_s=-1000};
    assert(app_balance_update(&in,2)==.1f);
    assert((app_balance_debug.dynamic_flags & 30U)==30U);
    assert(fabsf(app_balance_debug.roll_ref_rad)<=.001f);
    assert(fabsf(app_balance_debug.rate_ref_rad_s)<=.002f);
    near(app_balance_debug.dynamic_shadow_nm,.1f,1e-7f);
    limited.loop[2].ki=.001f; app_balance_configure(&limited);
    assert(app_balance_dynamic_blocker()!=NULL);
    assert(isnan(app_balance_update(&in,2)));
    assert(!app_balance_set_dynamic(1));
    assert(app_balance_set_dynamic(0));
    assert(isfinite(app_balance_update(&in,2))); /* legacy PID remains available */
#else
    assert(!app_balance_set_dynamic(1)); assert(!app_balance_set_dynamic(2));
#endif
    assert(app_balance_set_dynamic(0));
    puts("Dynamic feedback: transparency, exact target, phase/magnitude, limits and lifecycle passed");
    return 0;
}
