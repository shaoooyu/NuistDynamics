/* Physical identity and response tests for the optional estimate lead. */
#include "../User/app_balance.c"
#include <assert.h>
#include <stdio.h>

int main(void) {
    float half[2]={0};
    for(unsigned variant=0;variant<2;++variant) {
        app_balance_tuning_t c=*app_balance_defaults();c.fast_mode=1;c.fast_profile=2+variant;
        app_balance_configure(&c);
        app_balance_input_t in={0};fast_observe(&in,20,.002f);
        for(unsigned n=1;n<=2000;++n) {
            in.roll_rad=.01f;
            fast_observe(&in,20,.002f);
            float beta=app_balance_debug.fast.beta_rad;
            assert(isfinite(beta) && beta>=0 && beta<=.010001f);
            if(!half[variant] && beta>=.005f)half[variant]=n*.002f;
        }
        assert(fabsf(app_balance_debug.fast.beta_rad-.01f)<2e-7f);
        /* Equivalent momentum input cancels actual body motion. */
        app_balance_configure(&c);
        for(unsigned n=0;n<10000;++n) {
            float t=n*.002f,amp=.0001f,w=2,q=amp*w*cosf(w*t);
            float omega=20-amp*(1+APP_EQUILIBRIUM_J_OVER_G*w*w)/(APP_EQUILIBRIUM_JW_OVER_G*w)*cosf(w*t);
            in=(app_balance_input_t){.roll_rad=.001f+amp*sinf(w*t),.roll_rate_rad_s=q};
            fast_observe(&in,omega,.002f);
            if(n>8000)assert(fabsf(app_balance_debug.fast.beta_rad-.001f)<1e-6f);
        }
        /* Nonzero initial angle/momentum must seed without a lead kick. */
        app_balance_configure(&c);
        in=(app_balance_input_t){.roll_rad=.02f,.roll_rate_rad_s=.01f};
        fast_observe(&in,-100,.002f);
        assert(app_balance_debug.fast.beta_rad==in.roll_rad);
        /* Identification fades application to zero even with active lead. */
        in.identification_active=true;
        for(unsigned n=0;n<300;++n)fast_observe(&in,-100,.002f);
        assert(fast_blend==0 && fast_at_reference(.03f)==0);
    }
    assert(half[1]<half[0] && half[0]-half[1]>=.01f);
    printf("Fast lead: DC, momentum cancellation, bounded step, seeded reset, ident gates; t50 %.3f -> %.3f s PASS\n",half[0],half[1]);
}
