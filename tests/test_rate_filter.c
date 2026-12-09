#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_balance.h"
#include "config.h"

static app_balance_tuning_t tuning = {
    .loop={{.kp=.1f,.output_limit=1},{.kp=2,.output_limit=1},{.kp=1,.output_limit=1}},
    .roll_reference_limit_rad=1
};

int main(void)
{
    app_balance_init();
    assert(app_balance_rate_filter_mode()==APP_RATE_FILTER_DEFAULT_MODE);
    app_balance_configure(&tuning);
    assert(!app_balance_set_rate_filter(3));
    assert(app_balance_set_rate_filter(0));
    app_balance_input_t in={.roll_rad=.01f,.roll_rate_rad_s=.04f,.reaction_wheel_speed_rad_s=.02f};
    float bypass=app_balance_update(&in,2);
    assert(fabsf(bypass-(.04f+2*.01f+.2f*(.02f+.04f)))<1e-6f);
#if APP_RATE_FILTER_ENABLE
    assert(app_balance_set_rate_filter(1));
    assert(app_balance_update(&in,2)==bypass);
    in.roll_rate_rad_s=-.04f;
    float shadow=app_balance_update(&in,2);
    float ff=app_balance_debug.rate_filtered_rad_s;
    assert(app_balance_debug.rate_filter_valid && ff>0);
    assert(fabsf(shadow-(-.04f+2*.01f+.2f*(.02f-.04f)))<1e-6f);
    assert(app_balance_set_rate_filter(2));
    in.roll_rate_rad_s=.04f;(void)app_balance_update(&in,2);
    in.roll_rate_rad_s=-.04f;
    float active=app_balance_update(&in,2);
    assert(fabsf(active-(ff+2*.01f+.2f*(.02f-.04f)))<1e-6f);
    assert(isnan(app_balance_update(&in,4)));
    assert(!app_balance_debug.valid && !app_balance_debug.rate_filter_valid);
    (void)app_balance_update(&in,2);
    assert(app_balance_debug.rate_filtered_rad_s==in.roll_rate_rad_s);
    in.roll_rate_rad_s=NAN;assert(isnan(app_balance_update(&in,2)));
    for (unsigned test=0;test<3;++test) {
        const double frequencies[]={.5,8,23.4};double f=frequencies[test];
        app_balance_reset();double re=0,im=0;
        in.roll_rad=0;in.reaction_wheel_speed_rad_s=0;
        for (unsigned n=0;n<15000;++n) {
            double ph=2*3.141592653589793*f*n*.002;
            in.roll_rate_rad_s=(float)(.05*sin(ph));
            assert(isfinite(app_balance_update(&in,2)));
            if (n>=5000) {
                re+=app_balance_debug.rate_filtered_rad_s*cos(ph)*2/10000;
                im-=app_balance_debug.rate_filtered_rad_s*sin(ph)*2/10000;
            }
        }
        double ratio=tan(3.141592653589793*f/500)/tan(3.141592653589793*8/500);
        double expected=.05/sqrt(1+ratio*ratio);
        assert(fabs(hypot(re,im)-expected)<2e-6);
        assert(fabs(atan2(im,re)-(-3.141592653589793/2-atan(ratio)))<2e-4);
    }
#else
    assert(!app_balance_set_rate_filter(1));assert(!app_balance_set_rate_filter(2));
#endif
    assert(app_balance_set_rate_filter(0));
    app_balance_reset();in.roll_rate_rad_s=.04f;
    (void)app_balance_update(&in,2);assert(!app_balance_debug.rate_filter_valid);
    puts("Rate filter: lifecycle, shadow transparency, correct branch and frequency response passed");
    return 0;
}
