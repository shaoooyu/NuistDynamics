/* Offline harness. Each run invokes the production balance kernel at 500 Hz.
 * Plant, disturbance and ideal sensor assumptions live outside the controller. */
#include "app_balance.h"
#include <math.h>
#include <string.h>

void equilibrium_scenario(const double *a,const double *b,const double *e,
                          const double *cfg,const double *sc,double *out,double *trace) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
    c.slow.mode=2;c.slow.ki=2.2e-6f;c.slow.limit_rad=.003490658504f;
    c.slow.slew_rad_s=.000104719755f;c.momentum.mode=cfg[0]==2 ? 1:2;
    c.equilibrium.mode=(float)cfg[0];c.equilibrium.cutoff_hz=(float)cfg[1];
    c.equilibrium.ki=(float)cfg[2];c.equilibrium.limit_rad=(float)(cfg[3]*.0174532925199433);
    c.equilibrium.slew_rad_s=(float)(cfg[4]*.0174532925199433);
    c.equilibrium.residual_limit_rad=(float)(cfg[5]*.0174532925199433);
    c.lqr_wheel_scale=(float)cfg[6];
    app_balance_configure(&c);
    const double dt=.002,deg=57.2957795130823;
    double x[8]={0},next[8],held=0,held_sq=0,held_first=0,held_last=0;
    double start=5,fall_start=start+sc[3]+sc[4],end=fall_start+sc[5];
    double lastbad=end;unsigned held_n=0;bool clipped=false;
    memset(out,0,16*sizeof(double));out[8]=-1;
    x[2]=x[7]=sc[1]*.10471975511966;
    for(unsigned k=0;k<(unsigned)(sc[6]/dt);++k) {
        double t=k*dt,rpm=(x[2]-x[1])/.10471975511966;
        app_balance_input_t in={.roll_rad=(float)(x[0]+sc[0]/deg),.roll_rate_rad_s=(float)x[1],
            .reaction_wheel_speed_rad_s=(float)x[7],.previous_final_clipped=clipped};
        double u=app_balance_update(&in,2);clipped=fabs(u)>=1.599999;
        out[0]=fmax(out[0],fabs(rpm));out[1]=fmax(out[1],fabs(x[0])*deg);
        out[2]+=dt*clipped;
        out[9]+=dt*((app_balance_debug.equilibrium.flags&32768)!=0);
        out[10]+=dt*((app_balance_debug.equilibrium.flags&64)!=0);
        out[11]=fmax(out[11],fabs(app_balance_debug.slow_next_rad)*deg);
        if(!isfinite(u) || fabs(rpm)>=3000 || fabs(x[0])*deg>=15) {out[8]=t;break;}
        if(t>=fall_start-fmin(3.,sc[4]) && t<fall_start) {
            if(!held_n) held_first=rpm;
            held_last=rpm;held+=rpm;held_sq+=rpm*rpm;++held_n;
        }
        if(t>=end && (fabs(rpm)>100 || fabs(x[0])*deg>.05 || fabs(x[5])*deg>.3)) lastbad=t;
        if(t>=sc[6]-5) {out[12]+=x[0]*deg*dt/5;out[13]+=fabs(rpm)*dt/5;}
        if(trace && k%50==0) {
            double *r=trace+(k/50)*8;
            r[0]=t;r[1]=x[0]*deg;r[2]=rpm;r[3]=u;
            r[4]=app_balance_debug.slow_applied_rad*deg;
            r[5]=app_balance_debug.equilibrium.beta_rad*deg;
            r[6]=app_balance_debug.equilibrium.residual_rad*deg;
            r[7]=app_balance_debug.equilibrium.flags;
        }
        double wave=fmax(0.,fmin(1.,fmin((t-start)/sc[3],(end-t)/sc[5])));
        double ue=u;
        if(sc[7]) {
            double iq=u/.032,ai=fabs(iq);
            ue=copysign(.032*(ai<=15 ? ai:15+.922*(ai-15)),iq)-.0235*tanh((x[2]-x[1])/.5);
        }
        for(unsigned i=0;i<8;++i) {
            next[i]=b[i]*ue+e[i]*sc[2]*wave;
            for(unsigned j=0;j<8;++j) next[i]+=a[i*8+j]*x[j];
        }
        memcpy(x,next,sizeof(x));x[6]=u;
    }
    out[3]=held_n ? fabs(held/held_n):NAN;
    out[4]=held_n>1 ? (held_last-held_first)/((held_n-1)*dt):NAN;
    out[5]=out[8]<0 && lastbad<=sc[6]-5 ? fmax(0,lastbad-end):NAN;
    out[6]=x[0]*deg;out[7]=(x[2]-x[1])/.10471975511966;
    out[14]=held_n ? sqrt(held_sq/held_n):NAN;
}
