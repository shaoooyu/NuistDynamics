/* Private governor adversarial float inputs; no firmware test hooks. */
#include "../User/app_balance.c"
#include <assert.h>
#include <stdio.h>
#include <stdint.h>

static uint32_t random_state=0x12859121;
static float uniform(float lo,float hi) {
    random_state=1664525U*random_state+1013904223U;
    return lo+(hi-lo)*(float)(random_state>>8)/16777216.0f;
}
static float original_raw(float raw,float old_offset,float new_offset) {
    const app_balance_tuning_t *c=&current_tuning;
    app_lqr_coefficients_t gains=app_balance_lqr_coefficients(c);
    float result=raw-gains.angle*(new_offset-old_offset);
    if(c->fast_mode==2)result+=(1-gains.memory)*
        (fast_at_reference(c->upright_rad+new_offset)-fast_at_reference(c->upright_rad+old_offset));
    return result;
}
static float previous(float raw,float offset,float step,float lower,float upper) {
    lower=fminf(lower,raw);upper=fmaxf(upper,raw);
    float trial=original_raw(raw,offset,offset+step);
    if(trial>=lower && trial<=upper)return step;
    float lo=0,hi=1;
    for(unsigned i=0;i<16;++i) {
        float mid=(lo+hi)*.5f;
        trial=original_raw(raw,offset,offset+mid*step);
        if(trial>=lower && trial<=upper)lo=mid;else hi=mid;
    }
    return lo*step;
}
int main(void) {
    unsigned constrained=0;float max_difference=0;
    for(unsigned n=0;n<300000;++n) {
        current_tuning=*app_balance_defaults();
        current_tuning.fast_mode=2;current_tuning.fast_profile=n%3;
        current_tuning.lqr_feedback_profile=n%4;
        current_tuning.lqr_response_scale=1+.25f*(n%3);
        current_tuning.upright_rad=uniform(-.03f,.03f);
        fast_blend=n%7==0 ? 0:n%7==1 ? 1:uniform(0,1);
        app_balance_debug.fast.beta_rad=uniform(-.04f,.04f);
        float offset=uniform(-.06f,.06f), step=uniform(-.01f,.01f);
        if(n%5==0)step*=.00001f;
        if(n%13==0)step=0;
        if(n%11==0) {
            float knee=APP_FAST_LIMIT_NM/(app_balance_fast_parameters(&current_tuning).gain*APP_FAST_G_NOM);
            offset=app_balance_debug.fast.beta_rad-current_tuning.upright_rad+(n%2 ? knee:-knee);
            if(n%3)offset=nextafterf(offset,n%3==1 ? INFINITY:-INFINITY);
        }
        float raw=uniform(-2,2),lo=uniform(-1.6f,0),hi=uniform(0,1.6f);
        if(n%2==0) {
            float endpoint=reference_raw(raw,offset,offset+step);
            float bound=raw+(endpoint-raw)*uniform(0,1);
            lo=fminf(raw,bound);hi=fmaxf(raw,bound);
        }
        float result=reference_guard(raw,offset,step,lo,hi,app_balance_lqr_coefficients(&current_tuning).angle);
        float old=previous(raw,offset,step,lo,hi);
        assert(isfinite(result) && result>=fminf(0,step) && result<=fmaxf(0,step));
        float trial=reference_raw(raw,offset,offset+result);
        assert(trial>=fminf(lo,raw) && trial<=fmaxf(hi,raw));
        float difference=fabsf(result-old);max_difference=fmaxf(max_difference,difference);
        if(result!=old)fprintf(stderr,"n=%u raw=%g offset=%g step=%g bounds=%g,%g result=%.9g old=%.9g\n",n,raw,offset,step,lo,hi,result,old);
        assert(result==old);
        if(old!=step)++constrained;
    }
    printf("reference guard: 300000 cases, %u constrained, max delta %.9g rad\n",constrained,max_difference);
}
