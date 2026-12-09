#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_observer.h"
#include "config.h"

#define DEG 0.01745329252f
static app_observer_tuning_t tuning(unsigned mode)
{
    app_observer_tuning_t t = {
        (float)mode, .6f, .5f*DEG, .35f*DEG, 0, .05f*DEG, .3f*DEG, 2000
    };
    return t;
}
static void near(float a, float b, float tol)
{
    assert(isfinite(a) && isfinite(b) && fabsf(a-b)<=tol);
}
static void hold_and_release(void)
{
    /* Both signs of a 5.3 s hold below the old 0.3 deg/s gate. Packets keep
     * arriving; 0.66 deg raw update must not cause an estimate step. */
    for (int sign=-1; sign<=1; sign+=2) {
        app_observer_tuning_t t=tuning(2); app_observer_configure(&t);
        float raw=-.4f*DEG, q=sign*.125f*DEG, y=raw;
        near(app_observer_update(&t,raw,q,0,false,false,2),raw,1e-8f);
        for (unsigned n=1;n<=2650;++n) {
            float next=app_observer_update(&t,raw,q,n,false,false,2);
            near(next-y,q*.002f,1e-8f); y=next;
            assert(app_observer_debug.correction_rad==0);
            assert(app_observer_debug.flags & APP_OBSERVER_STALE_ANGLE);
            assert(!(app_observer_debug.flags & (APP_OBSERVER_MOTION|APP_OBSERVER_UNCERTAIN)));
        }
        near(y,raw+q*5.3f,2e-6f);
        float next=app_observer_update(&t,raw+q*5.302f,q,2651,false,false,2);
        assert(fabsf(next-y-q*.002f)<=t.slew_rad_s*.002f+1e-8f);
        assert(app_observer_debug.flags & APP_OBSERVER_ANGLE_UPDATED);
        assert(!(app_observer_debug.flags & APP_OBSERVER_STALE_ANGLE));
    }
}
static void corrections_and_guards(void)
{
    app_observer_tuning_t t=tuning(2); app_observer_configure(&t);
    app_observer_update(&t,0,0,1,false,false,2);
    /* Mismatch: bounded innovation and slew, but no raw projection. */
    float y=app_observer_update(&t,.8f*DEG,0,2,false,false,2);
    near(y,t.slew_rad_s*.002f,1e-8f);
    assert(app_observer_debug.flags & APP_OBSERVER_INNOVATION_CLIPPED);
    assert(app_observer_debug.flags & APP_OBSERVER_CORRECTION_SLEW);
    near(y,app_observer_debug.predicted_rad+app_observer_debug.correction_rad,1e-9f);
    /* Same packet is not assimilated again, even if passed a different raw. */
    y=app_observer_update(&t,0,0,2,false,false,2);
    assert(app_observer_debug.correction_rad==0 && !(app_observer_debug.flags & APP_OBSERVER_FRESH));
    assert(isnan(app_observer_update(&t,2*DEG,0,3,false,false,2)));
    assert((app_observer_debug.flags & (APP_OBSERVER_LIMIT|APP_OBSERVER_UNCERTAIN)) ==
           (APP_OBSERVER_LIMIT|APP_OBSERVER_UNCERTAIN));
    assert(fabsf(app_observer_debug.estimate_rad-y)<=t.slew_rad_s*.002f+1e-8f);
    assert(isnan(app_observer_update(&t,0,0,4,false,false,2)));
    app_observer_reset();
    near(app_observer_update(&t,0,0,5,false,false,2),0,1e-8f);

    /* Long true rest is admissible. Small drift raises a warning, but does not
     * interrupt prediction or control. Same behavior in both observer modes. */
    for (unsigned mode=1; mode<=2; ++mode) {
        t=tuning(mode); app_observer_configure(&t);
        for(unsigned n=0;n<15000;++n)
            near(app_observer_update(&t,0,0,n,false,false,2),0,1e-8f);
        assert(!(app_observer_debug.flags & APP_OBSERVER_UNCERTAIN));
        unsigned warn_at=0;
        for(unsigned n=1;n<=5000;++n) {
            /* Injection inhibits the held prior; isolate the timeout timer. */
            float v=app_observer_update(&t,0,.05f*DEG,n+15000,true,false,2);
            if(mode==1) near(v,0,1e-8f);
            if(app_observer_debug.flags & APP_OBSERVER_UNCERTAIN) {
                warn_at=n;
                assert(isfinite(v));
                break;
            }
        }
        assert(warn_at>=4198 && warn_at<=4202);
        assert(app_observer_debug.flags & APP_OBSERVER_PREDICTION_TIMEOUT);
    }
    t=tuning(0); near(app_observer_update(&t,.02f,0,0,false,false,2),.02f,1e-8f);
    assert(app_observer_debug.flags==0);
}
static void timeout_continuity_and_recovery(void)
{
    for(unsigned mode=1;mode<=2;++mode) {
        for(int sign=-1;sign<=1;sign+=2) {
            app_observer_tuning_t t=tuning(mode);
            t.bias_ki=1; t.quiet_ms=0;
            app_observer_configure(&t);
            app_observer_update(&t,0,0,0,false,false,2);
            float last=0, q=sign*.01f*DEG;
            /* Drift exceeds the weak return's slew: timeout must still warn,
             * and all output changes still equal prediction + correction. */
            for(unsigned n=1;n<=15000;++n) {
                float y=app_observer_update(&t,0,q,n,false,false,2);
                assert(isfinite(y));
                near(app_observer_debug.estimate_rad-last,
                     q*.002f+app_observer_debug.correction_rad,1e-8f);
                last=app_observer_debug.estimate_rad;
                if(mode==1) near(y,0,1e-8f);
                else near(y,last,1e-8f);
                assert(app_observer_debug.bias_rad_s==0);
            }
            assert(app_observer_debug.flags & APP_OBSERVER_PREDICTION_TIMEOUT);
            assert(!(app_observer_debug.flags & APP_OBSERVER_LIMIT));
            /* Fresh angles return close to raw, not the drifted estimate.
             * Correction must converge smoothly; warning/bias freeze latch. */
            for(unsigned n=15001;n<=20000;++n) {
                float raw=(n&1) ? 1e-7f : -1e-7f;
                float y=app_observer_update(&t,raw,0,n,false,false,2);
                assert(isfinite(y));
                assert(fabsf(app_observer_debug.estimate_rad-last)<=t.slew_rad_s*.002f+1e-8f);
                last=app_observer_debug.estimate_rad;
                assert(app_observer_debug.flags & APP_OBSERVER_PREDICTION_TIMEOUT);
                assert(!(app_observer_debug.flags & APP_OBSERVER_BIAS_UPDATE));
                assert(app_observer_debug.bias_rad_s==0 && app_observer_debug.quiet_ms==0);
            }
            near(last,0,1e-6f);
            /* Warning never disables the independent hard guard. */
            float y=app_observer_update(&t,sign*2*DEG,0,20001,false,false,2);
            assert(app_observer_debug.flags & APP_OBSERVER_LIMIT);
            if(mode==2) assert(isnan(y));
            else near(y,sign*2*DEG,1e-8f);
            app_observer_reset();
            near(app_observer_update(&t,0,0,20002,false,false,2),0,1e-8f);
            assert(!(app_observer_debug.flags & (APP_OBSERVER_UNCERTAIN|APP_OBSERVER_PREDICTION_TIMEOUT)));
        }
    }
}
static void held_prior_and_gates(void)
{
    for(unsigned mode=1;mode<=2;++mode) for(int sign=-1;sign<=1;sign+=2) {
        app_observer_tuning_t t=tuning(mode);t.bias_ki=1;
        app_observer_configure(&t);
        float q=sign*.0016f*DEG,last=0;
        app_observer_update(&t,0,q,0,false,false,2);
        for(unsigned n=1;n<=90000;++n) {
            float y=app_observer_update(&t,0,q,n,false,false,2);
            assert(isfinite(y));
            near(app_observer_debug.estimate_rad-last,
                 q*.002f+app_observer_debug.correction_rad,2e-9f);
            last=app_observer_debug.estimate_rad;
            if(mode==1) near(y,0,1e-9f); else near(y,last,1e-9f);
            if(n<4000) assert(app_observer_debug.correction_rad==0);
            else assert(app_observer_debug.flags & APP_OBSERVER_HELD_CORRECTION);
            assert(fabsf(app_observer_debug.correction_rad)<=APP_OBSERVER_HELD_SLEW_RAD_S*.002f+1e-10f);
            assert(!(app_observer_debug.flags & (APP_OBSERVER_ANGLE_UPDATED|APP_OBSERVER_BIAS_UPDATE)));
            assert(app_observer_debug.bias_rad_s==0);
        }
        /* 180 s pure integration would reach 0.288 deg. This prior keeps the
         * synthetic constant-bias case within 0.015 deg without clamping. */
        assert(fabsf(last)<.015f*DEG && sign*last>.01f*DEG);
        app_observer_update(&t,0,q,90000,false,false,2); /* Same packet. */
        assert(app_observer_debug.correction_rad==0);
        for(unsigned gate=0;gate<3;++gate) {
            unsigned seq=91000+gate*2000;
            app_observer_update(&t,0,gate==0 ? DEG : q,seq,gate==1,gate==2,2);
            assert(!(app_observer_debug.flags & APP_OBSERVER_HELD_CORRECTION));
            assert(app_observer_debug.correction_rad==0);
            for(unsigned n=1;n<1000;++n) {
                app_observer_update(&t,0,q,seq+n,false,false,2);
                assert(app_observer_debug.correction_rad==0);
            }
            app_observer_update(&t,0,q,seq+1000,false,false,2);
            assert(app_observer_debug.flags & APP_OBSERVER_HELD_CORRECTION);
        }
        /* A genuine changed angle cancels the prior and restarts its grace. */
        app_observer_update(&t,.1f*DEG,0,100001,false,false,2);
        assert(app_observer_debug.flags & APP_OBSERVER_ANGLE_UPDATED);
        assert(!(app_observer_debug.flags & APP_OBSERVER_HELD_CORRECTION));
        for(unsigned n=1;n<4000;++n) {
            app_observer_update(&t,.1f*DEG,0,100001+n,false,false,2);
            assert(app_observer_debug.correction_rad==0);
        }
        app_observer_reset();
        app_observer_update(&t,0,q,1,false,false,2);
        assert(!(app_observer_debug.flags & APP_OBSERVER_HELD_CORRECTION));
    }
    /* Respect a tighter user correction speed, rather than overriding it. */
    app_observer_tuning_t t=tuning(2);t.slew_rad_s=.0001f*DEG;
    app_observer_configure(&t);
    for(unsigned n=0;n<10000;++n) {
        app_observer_update(&t,0,.0016f*DEG,n,false,false,2);
        assert(fabsf(app_observer_debug.correction_rad)<=t.slew_rad_s*.002f+1e-12f);
    }
}
static void continuous_and_bias(void)
{
    app_observer_tuning_t t=tuning(2); app_observer_configure(&t);
    for(unsigned n=0;n<5000;++n) {
        float raw=.1f*DEG*n*.002f;
        near(app_observer_update(&t,raw,.1f*DEG,n,false,false,2),raw,2e-7f);
    }
    /* Bias learns only from changed observations. Dither models fresh angle
     * observations, never treating slow motion under a held angle as bias. */
    t=tuning(2); t.bias_ki=1; t.quiet_ms=500;
    app_observer_configure(&t);
    for(unsigned n=0;n<20000;++n) {
        float raw=(n&1) ? 1e-7f : -1e-7f;
        assert(isfinite(app_observer_update(&t,raw,.0005f,n,false,false,2)));
        if(n<240) assert(app_observer_debug.bias_rad_s==0);
    }
    near(app_observer_debug.bias_rad_s,.0005f,.00002f);
    float bias=app_observer_debug.bias_rad_s;
    app_observer_update(&t,1e-7f,.0005f,20001,false,false,2);
    assert(app_observer_debug.bias_rad_s==bias);
    app_observer_update(&t,-1e-7f,.0005f,20002,true,false,2);
    assert(app_observer_debug.bias_rad_s==bias);
    app_observer_update(&t,1e-7f,.0005f,20003,false,true,2);
    assert(app_observer_debug.bias_rad_s==bias);
}
int main(void)
{
    hold_and_release(); corrections_and_guards(); continuous_and_bias();
    timeout_continuity_and_recovery();
    held_prior_and_gates();
    app_observer_tuning_t t=tuning(2);
    assert(isnan(app_observer_update(&t,NAN,0,0,false,false,2)));
    assert(isnan(app_observer_update(&t,0,INFINITY,0,false,false,2)));
    assert(isnan(app_observer_update(&t,0,0,0,false,false,0)));
    puts("Observer hold-v4: short holds, bounded weak return, gates, recovery and guards passed");
    return 0;
}
