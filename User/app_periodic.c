#include "app_periodic.h"
#include "config.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define N 10U
/* DC + within-cycle linear drift + four harmonics. Normal equations are
 * accumulated at50Hz and solved in place once per two shaft revolutions.
 * Two RHSs share the matrix. No heap, no ring buffer, bounded phase. */
static struct {
    float normal[N][N+2], angle[8], rate[8], bank20[8];
    /* Keep the executable predictor separate from the next fitted model.
     * rate[] is tested on the following window before it may drive ON. */
    float validated_rate[8];
    float phase, progress, target, previous_output;
    float residual_sum, rate_sum, cross_sum, predicted_sum;
    uint32_t elapsed_ms, settle_ms, samples, cycles, window_ms;
    unsigned mode;
    bool target_valid, valid, ready, bank_valid;
} state;
app_periodic_debug_t app_periodic_debug;

static float bound(float x,float lo,float hi) { return fmaxf(lo,fminf(hi,x)); }
static void clear_window(void) {
    memset(state.normal,0,sizeof(state.normal));
    state.progress=0;state.samples=state.elapsed_ms=state.window_ms=0;
    state.residual_sum=state.rate_sum=state.cross_sum=state.predicted_sum=0;
}
void app_periodic_reset(void) {
    memset(&state,0,sizeof(state));
    app_periodic_debug=(app_periodic_debug_t){0};
}
static void basis(float phase,float *h) {
    float s=sinf(phase),c=cosf(phase),sk=s,ck=c;
    for(unsigned k=0;k<4;++k) {
        h[2*k]=sk;h[2*k+1]=ck;
        float next=sk*c+ck*s;ck=ck*c-sk*s;sk=next;
    }
}
static float predict(const float *c,const float *h) {
    float out=0;for(unsigned i=0;i<8;++i) out+=c[i]*h[i];return out;
}
static bool solve(void) {
    if(state.samples<50U) return false;
    for(unsigned i=0;i<N;++i) {
        unsigned pivot=i;
        for(unsigned j=i+1;j<N;++j)
            if(fabsf(state.normal[j][i])>fabsf(state.normal[pivot][i])) pivot=j;
        if(fabsf(state.normal[pivot][i])<state.samples*1e-6f) return false;
        if(pivot!=i) for(unsigned k=i;k<N+2;++k) {
            float a=state.normal[i][k];state.normal[i][k]=state.normal[pivot][k];state.normal[pivot][k]=a;
        }
        float divisor=state.normal[i][i];
        for(unsigned k=i;k<N+2;++k) state.normal[i][k]/=divisor;
        for(unsigned j=0;j<N;++j) if(j!=i) {
            float scale=state.normal[j][i];
            for(unsigned k=i;k<N+2;++k) state.normal[j][k]-=scale*state.normal[i][k];
        }
    }
    float angle_bound=0,rate_bound=0;
    for(unsigned k=0;k<4;++k) {
        float a=state.normal[2+2*k][N],b=state.normal[3+2*k][N];
        float q=state.normal[2+2*k][N+1],r=state.normal[3+2*k][N+1];
        if(!isfinite(a)||!isfinite(b)||!isfinite(q)||!isfinite(r)) return false;
        angle_bound+=hypotf(a,b);rate_bound+=hypotf(q,r);
    }
    if(angle_bound>.0130899694f || rate_bound>.034906585f) return false;
    for(unsigned i=0;i<8;++i) { state.angle[i]=state.normal[i+2][N];state.rate[i]=state.normal[i+2][N+1]; }
    return true;
}
float app_periodic_update(const app_periodic_tuning_t *c,const app_periodic_input_t *in,uint32_t dt_ms) {
    if(!APP_PERIODIC_ENABLE || (c && c->mode==0)) { app_periodic_reset();return 0; }
    if(!c || !in || dt_ms!=CONTROL_PERIOD_MS || !isfinite(c->mode) ||
        (c->mode!=1 && c->mode!=2) || !isfinite(c->damping) || c->damping<0 || c->damping>6 ||
        !isfinite(c->limit_nm) || c->limit_nm<0 || c->limit_nm>.05f ||
        !isfinite(in->rear_rpm) || !isfinite(in->target_rpm) || !isfinite(in->angle_rad) ||
        !isfinite(in->rate_raw_rad_s) || !isfinite(in->rate_filtered_rad_s) ||
        !isfinite(in->base_nm) || !isfinite(in->torque_limit_nm) || in->torque_limit_nm<=0) {
        app_periodic_reset();app_periodic_debug.flags=APP_PERIODIC_BAD_INPUT;return 0;
    }
    unsigned mode=(unsigned)c->mode;
    if(state.mode!=mode) { app_periodic_reset();state.mode=mode; }
    /* First version supports forward20/30 only; no unvalidated speed map. */
    bool supported=fabsf(in->target_rpm-20)<.05f || fabsf(in->target_rpm-30)<.05f;
    if(!in->eligible || !supported || in->rear_rpm<2 || in->rear_rpm>60 ||
       fabsf(in->rate_raw_rad_s)>.034906585f || fabsf(in->rate_filtered_rad_s)>.034906585f) {
        app_periodic_reset();state.mode=mode;
        app_periodic_debug.flags=APP_PERIODIC_ENABLED|APP_PERIODIC_GATED|
            (mode==2 ? APP_PERIODIC_ON:0U);return 0;
    }
    float dt=dt_ms*.001f, step=PI*in->rear_rpm/60*dt;
    state.phase+=step;if(state.phase>=2*PI) state.phase-=2*PI;
    if(!state.target_valid || fabsf(state.target-in->target_rpm)>.05f) {
        clear_window();state.target=in->target_rpm;state.target_valid=true;
        state.valid=state.ready=false;state.cycles=0;state.settle_ms=1000;
        /* Reset actual action at a mode/target boundary; phase and20rpm
         * angle bank survive trusted20->30 motion for shadow prediction. */
        state.previous_output=0;
    }
    uint32_t flags=APP_PERIODIC_ENABLED|APP_PERIODIC_LEARNING;
    float h[8];basis(state.phase,h);
    if(state.settle_ms) state.settle_ms=state.settle_ms>dt_ms ? state.settle_ms-dt_ms:0;
    else {
        state.window_ms+=dt_ms;
        if(state.window_ms>10000U) {
            clear_window();state.valid=state.ready=false;state.previous_output=0;
        }
        state.progress+=step;state.elapsed_ms+=dt_ms;
        if(state.elapsed_ms>=20U) {
            state.elapsed_ms=0;
            float features[N]={1,state.progress/(2*PI)-.5f};
            memcpy(features+2,h,sizeof(h));
            float q=in->rate_filtered_rad_s;
            if(state.valid) {
                float pred=predict(state.rate,h),error=q-pred;
                state.residual_sum+=error*error;state.rate_sum+=q*q;
                state.cross_sum+=pred*q;state.predicted_sum+=pred*pred;
            }
            for(unsigned i=0;i<N;++i) {
                for(unsigned j=0;j<N;++j) state.normal[i][j]+=features[i]*features[j];
                state.normal[i][N]+=features[i]*in->angle_rad;
                state.normal[i][N+1]+=features[i]*q;
            }
            ++state.samples;
            if(state.progress>=2*PI) {
                float ratio=state.valid && state.rate_sum>1e-8f ? sqrtf(state.residual_sum/state.rate_sum):1;
                float correlation=state.cross_sum/sqrtf(fmaxf(1e-20f,state.rate_sum*state.predicted_sum));
                bool ready=state.valid && state.rate_sum/state.samples>3.0461742e-8f && ratio<=.75f && correlation>=.7f;
                /* The residuals above validate the OLD coefficients. solve()
                 * replaces rate[] with a fit of this window; that new fit has
                 * not seen its validation window yet. Never authorize it with
                 * the old model's score. */
                if(ready) memcpy(state.validated_rate,state.rate,sizeof(state.rate));
                bool valid=solve();state.ready=valid && ready;state.valid=valid;++state.cycles;
                app_periodic_debug.prediction_error_ratio=ratio;
                if(valid && fabsf(state.target-20)<.05f) { memcpy(state.bank20,state.angle,sizeof(state.angle));state.bank_valid=true; }
                clear_window();
            }
        }
    }
    float angle=state.valid ? predict(state.angle,h):0;
    float q=state.ready ? predict(state.validated_rate,h) :
        (state.valid ? predict(state.rate,h):0);
    float transfer=0;
    if(state.bank_valid && fabsf(state.target-30)<.05f) {
        float shifted[8];basis(state.phase-.63704517698f,shifted);
        transfer=.9294578f*predict(state.bank20,shifted);flags|=APP_PERIODIC_TRANSFER;
    }
    if(state.valid) flags|=APP_PERIODIC_VALID;
    if(state.ready) flags|=APP_PERIODIC_READY;
    float candidate=0;
    if(state.ready && !state.settle_ms &&
       fabsf(in->rear_rpm-in->target_rpm)<=fmaxf(4,.25f*in->target_rpm)) {
        /* Additional damping may never oppose either measured rate. This
         * projection is intentionally NOT an inverse-plant compensation. */
        float cap=fminf(c->limit_nm,c->damping*fminf(fabsf(in->rate_raw_rad_s),fabsf(in->rate_filtered_rad_s)));
        float desired=c->damping*q;
        if(desired*in->rate_raw_rad_s<=0 || desired*in->rate_filtered_rad_s<=0) {desired=0;flags|=APP_PERIODIC_PROJECTED;}
        float limited=bound(desired,-cap,cap);
        if(limited!=desired) flags|=APP_PERIODIC_LIMIT;
        candidate=bound(limited,state.previous_output-.05f*dt,state.previous_output+.05f*dt);
        /* Projection takes precedence over slew on reversal/gate closure. */
        candidate=bound(candidate,-cap,cap);
        if(candidate*in->rate_raw_rad_s<0 || candidate*in->rate_filtered_rad_s<0) {candidate=0;flags|=APP_PERIODIC_PROJECTED;}
        float headroom=candidate>=0 ? in->torque_limit_nm-in->base_nm : in->torque_limit_nm+in->base_nm;
        float final=bound(candidate,-fmaxf(0,headroom),fmaxf(0,headroom));
        if(final!=candidate) flags|=APP_PERIODIC_LIMIT;
        candidate=final;
    } else flags|=APP_PERIODIC_GATED;
    state.previous_output=candidate; // identical candidate dynamics in shadow/ON
    float applied=mode==2 ? candidate:0;
    if(mode==2) flags|=APP_PERIODIC_ON;
    app_periodic_debug.phase_rad=state.phase;app_periodic_debug.angle_rad=angle;
    app_periodic_debug.rate_rad_s=q;app_periodic_debug.transfer_angle_rad=transfer;
    app_periodic_debug.candidate_nm=candidate;app_periodic_debug.applied_nm=applied;
    app_periodic_debug.flags=flags;app_periodic_debug.cycles=state.cycles;
    return applied;
}
