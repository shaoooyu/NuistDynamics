#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_balance.h"
#include "config.h"
#if APP_DYNAMIC_ENABLE && APP_RATE_FILTER_ENABLE
static float clip(float x,float l) { return fmaxf(-l,fminf(l,x)); }
#endif
static void near(float a,float b,float t) { if(fabsf(a-b)>t) { fprintf(stderr,"%.9g != %.9g tol %.9g\n",a,b,t); assert(0); } }
static void pid_behavior(void) {
    pid_controller_t p; pid_init(&p,0,1,0,1); pid_advanced(&p,.2f,0,7,.002f);
    for(unsigned n=0;n<1000;++n) pid_update(&p,1,.002f);
    near(p.integral,.2f,1e-6f); assert(p.raw_output<=.2f);
    pid_init(&p,2,1,0,1); for(unsigned n=0;n<100;++n) assert(pid_update(&p,1,.002f)==1);
    assert(p.integral==0); /* local antiwindup */
    pid_init(&p,0,0,1,10000); assert(pid_update(&p,1,.002f)==0); near(pid_update(&p,2,.002f),500,1e-4f);
    pid_reset(&p); assert(pid_update(&p,-10,.002f)==0); near(pid_update(&p,-9,.002f),500,1e-4f);
    pid_reset(&p); pid_advanced(&p,0,8,4,.002f); assert(pid_update(&p,0,.002f)==0);
    float filtered=pid_update(&p,1,.002f); assert(filtered>0 && filtered<50);
    assert(isnan(pid_update(&p,NAN,.002f))); assert(!p.has_previous_error);
    assert(isnan(pid_update(&p,1,0))); pid_reset(&p); assert(p.integral==0 && p.derivative==0);
}
int main(void) {
    pid_behavior(); app_balance_init(); app_balance_tuning_t c=*app_balance_current_tuning();
    app_balance_input_t in={0};
#if APP_DYNAMIC_ENABLE && APP_RATE_FILTER_ENABLE
    c.filter.mode=2; c.dynamic.mode=0;
    c.loop[0].ki=.00001f; c.loop[1].kd=.001f; c.loop[2].ki=.1f; c.loop[2].kd=.001f; c.loop[2].d_cutoff_hz=20;
    float off[1000],raw[1000]; app_balance_configure(&c);
    for(unsigned n=0;n<1000;++n) { in=(app_balance_input_t){.roll_rad=.01f*sinf(n*.03f),.roll_rate_rad_s=.03f*cosf(n*.03f),.reaction_wheel_speed_rad_s=2}; off[n]=app_balance_update(&in,2); raw[n]=app_balance_debug.nominal_raw_nm; }
    c.dynamic.mode=1; app_balance_configure(&c);
    for(unsigned n=0;n<1000;++n) { in=(app_balance_input_t){.roll_rad=.01f*sinf(n*.03f),.roll_rate_rad_s=.03f*cosf(n*.03f),.reaction_wheel_speed_rad_s=2}; assert(app_balance_update(&in,2)==off[n]); assert(app_balance_debug.nominal_raw_nm==raw[n]); }
    /* Independent legacy D0 reference, including all cascade limits. */
    c.dynamic.mode=2; app_balance_configure(&c); float qold=0,qprev=0,bold=0;
    for(unsigned n=0;n<2000;++n) {
        in=(app_balance_input_t){.roll_rad=.09f*sinf(n*.03f),.roll_rate_rad_s=.3f*cosf(n*.023f),.reaction_wheel_speed_rad_s=1000*sinf(n*.013f)};
        float q=n ? .04789820313f*(in.roll_rate_rad_s+qprev)+.90420359374f*qold : in.roll_rate_rad_s;
        float slow=n ? .009337054754f*(q+qold)+.981325890493f*bold : q;
        float ref=clip(c.upright_rad+clip(-.0036414f/100*(in.reaction_wheel_speed_rad_s+in.roll_rate_rad_s),c.loop[0].output_limit),c.roll_reference_limit_rad);
        float rate=clip(12.5f*(ref-in.roll_rad),c.loop[1].output_limit);
        float expected=clip(8*(q-rate)+2.5f*slow,c.loop[2].output_limit);
        near(app_balance_update(&in,2),expected,8e-6f);
        qprev=in.roll_rate_rad_s; qold=q; bold=slow;
    }
    /* C frequency response from independently evaluated transfer function. */
    c.dynamic.rate_low=12.5f; c.dynamic.cutoff_hz=2.5f; c.upright_rad=0;
    const double pi=3.141592653589793,fs[]={.55,.7,1.5,2.5,8,22};
    for(unsigned j=0;j<6;++j) {
        app_balance_configure(&c); double re=0,im=0;
        for(unsigned n=0;n<15000;++n) { double ph=2*pi*fs[j]*n*.002;
            in=(app_balance_input_t){.roll_rate_rad_s=(float)(.01*cos(ph))}; in.reaction_wheel_speed_rad_s=-in.roll_rate_rad_s;
            float y=app_balance_update(&in,2); if(n>=5000) { re+=y*cos(ph)*2/10000; im-=y*sin(ph)*2/10000; }
        }
        double x=tan(pi*fs[j]/500)/tan(pi*8/500),z=tan(pi*fs[j]/500)/tan(pi*2.5/500);
        double a=8+4.5/(1+z*z),b=-4.5*z/(1+z*z);
        near((float)re,(float)(.01*(a+x*b)/(1+x*x)),3e-6f); near((float)im,(float)(.01*(b-x*a)/(1+x*x)),3e-6f);
    }
    c.dynamic.rate_low=c.dynamic.rate_high; app_balance_configure(&c);
    in=(app_balance_input_t){.roll_rate_rad_s=.01f};
    float y=app_balance_update(&in,2); near(y,8*(.01f-app_balance_debug.dynamic_rate_ref_rad_s),1e-6f);
#endif
    app_balance_configure(&c); assert(isnan(app_balance_update(&in,0))); assert(isnan(app_balance_update(&in,4)));
    in.roll_rad=NAN; assert(isnan(app_balance_update(&in,2))); assert(!app_balance_debug.valid);
    puts("Kernel: PID history/sign/filter/antiwindup, OFF/SHADOW identity, D0 equivalence and C frequency response passed");
}
