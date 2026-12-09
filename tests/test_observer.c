#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "app_observer.h"
#include "config.h"

static app_observer_tuning_t tuning(unsigned mode)
{
    app_observer_tuning_t t = {
        (float)mode, 0.6f, 0.05f, 0.5f, 0.0f, 0.02f, 0.01f, 500.0f
    };
    return t;
}

static void near(float a, float b, float tol)
{
    assert(isfinite(a) && isfinite(b) && fabsf(a-b) <= tol);
}

int main(void)
{
    app_observer_tuning_t t = tuning(0);
    app_observer_configure(&t);
    for (unsigned n=0; n<20; ++n)
        near(app_observer_update(&t, 0.01f*sinf(n*.2f), .3f, n, false, false, 2),
             0.01f*sinf(n*.2f), 1e-7f);
#if !APP_OBSERVER_ENABLE
    t=tuning(2);
    near(app_observer_update(&t,.2f,1,2,false,false,2),.2f,1e-7f);
    assert(app_observer_debug.flags==0);
    return 0;
#endif

    t = tuning(1); app_observer_configure(&t);
    for (unsigned n=0; n<100; ++n) {
        float raw = .02f*sinf(n*.08f);
        near(app_observer_update(&t, raw, .3f*cosf(n*.08f), n, false, false, 2), raw, 1e-7f);
    }
    assert((app_observer_debug.flags & APP_OBSERVER_VALID) != 0U);
    assert((app_observer_debug.flags & APP_OBSERVER_ON) == 0U);

    t = tuning(2); app_observer_configure(&t);
    float first = app_observer_update(&t, .1f, 0.0f, 1, false, false, 2);
    near(first, .1f, 1e-7f);
#if APP_OBSERVER_ENABLE
    /* A stale CH040 angle must not repeatedly pull the estimate back. */
    float stale = app_observer_update(&t, .1f, 1.0f, 1, false, false, 2);
    assert(stale > .1f);
    assert(app_observer_debug.flags & APP_OBSERVER_STALE_ANGLE);
    float fresh = app_observer_update(&t, .1f, 0.0f, 2, false, false, 2);
    near(fresh, stale, 1e-8f); /* a new packet is not a new angle */
    assert(app_observer_debug.flags & APP_OBSERVER_ON);

    t.correction_limit_rad=.02f; t.slew_rad_s=.01f; app_observer_configure(&t);
    (void)app_observer_update(&t, 0.0f, 0.0f, 1, false, false, 2);
    t.correction_limit_rad=.005f;
    float corrected=app_observer_update(&t, .01f, 0.0f, 2, false, false, 2);
    near(corrected,t.slew_rad_s*.002f,1e-8f);
    near(corrected,app_observer_debug.predicted_rad+app_observer_debug.correction_rad,1e-8f);
    assert(app_observer_debug.flags & APP_OBSERVER_INNOVATION_CLIPPED);
    assert(app_observer_debug.flags & APP_OBSERVER_CORRECTION_SLEW);
    /* Positive gyro bias is learned positively, only after a quiet interval. */
    t=tuning(2); t.bias_ki=1; app_observer_configure(&t);
    for(unsigned n=0;n<240;++n) {
        app_observer_update(&t,(n&1) ? 1e-7f : -1e-7f,.001f,n,false,false,2);
        assert(app_observer_debug.bias_rad_s==0);
    }
    for(unsigned n=240;n<20000;++n) app_observer_update(&t,(n&1) ? 1e-7f : -1e-7f,.001f,n,false,false,2);
    assert(app_observer_debug.bias_rad_s>.0009f && app_observer_debug.bias_rad_s<.0011f);
    float bias=app_observer_debug.bias_rad_s;
    app_observer_update(&t,0,.001f,20001,true,false,2);
    assert(app_observer_debug.bias_rad_s==bias && !(app_observer_debug.flags & APP_OBSERVER_BIAS_UPDATE));
#else
    for (unsigned n=0; n<10; ++n)
        near(app_observer_update(&t, .2f, 1.0f, n+2, false, false, 2), .2f, 1e-7f);
#endif
    assert(isnan(app_observer_update(NULL, 0.0f, 0.0f, 0, false, false, 2)));
    puts("Observer: OFF/SHADOW identity, stale-angle prediction, ON correction and limits passed");
    return 0;
}
