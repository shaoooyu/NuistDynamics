#include "app_balance.h"
#include "config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    app_balance_tuning_t c = *app_balance_defaults();
    c.filter.mode = 2;
    c.dynamic.mode = 2;
    app_balance_input_t input = {.reaction_wheel_speed_rad_s = 10};
    input.roll_rad = -c.dynamic.w / c.dynamic.k * 10;
    float baseline[1500];
    app_balance_configure(&c);
    for (unsigned i = 0; i < 1500; ++i)
        baseline[i] = app_balance_update(&input, CONTROL_PERIOD_MS);

    c.slow.mode = 1;
    app_balance_configure(&c);
    for (unsigned i = 0; i < 1500; ++i) {
        assert(app_balance_update(&input, CONTROL_PERIOD_MS) == baseline[i]);
        assert(app_balance_debug.slow_applied_rad == 0);
        if ((i + 1) * CONTROL_PERIOD_MS < c.slow.quiet_ms)
            assert(app_balance_debug.slow_next_rad == 0);
    }
    float correction = app_balance_debug.slow_next_rad;
    assert(correction < 0);
    input.identification_active = true;
    for (unsigned i = 0; i < 100; ++i) {
        assert(isfinite(app_balance_update(&input, CONTROL_PERIOD_MS)));
        assert(app_balance_debug.slow_next_rad == correction);
        assert(app_balance_debug.slow_flags & APP_SLOW_IDENT);
    }
    input.identification_active = false;
    input.previous_final_clipped = true;
    assert(isfinite(app_balance_update(&input, CONTROL_PERIOD_MS)));
    assert(app_balance_debug.slow_next_rad == correction);
    assert(app_balance_debug.slow_flags & APP_SLOW_SATURATION);
    input.previous_final_clipped = false;
    input.roll_rate_rad_s = 1;
    for (unsigned i = 0; i < 100; ++i)
        assert(isfinite(app_balance_update(&input, CONTROL_PERIOD_MS)));
    assert(app_balance_debug.slow_next_rad == correction);
    assert(app_balance_debug.slow_flags & APP_SLOW_MOTION);
    input.roll_rate_rad_s = 0;

    c.slow.mode = 2;
    app_balance_configure(&c);
    float previous = 0;
    for (unsigned i = 0; i < 150000; ++i) {
        assert(isfinite(app_balance_update(&input, CONTROL_PERIOD_MS)));
        assert(app_balance_debug.slow_applied_rad == previous);
        float next = app_balance_debug.slow_next_rad;
        assert(fabsf(next) <= c.slow.limit_rad);
        assert(fabsf(next - previous) <= c.slow.slew_rad_s * .002f + 1e-9f);
        previous = next;
    }
    assert(previous < -c.slow.limit_rad * .99f);
    assert(app_balance_debug.slow_flags & APP_SLOW_LIMIT);
    app_balance_reset();
    assert(isfinite(app_balance_update(&input, CONTROL_PERIOD_MS)));
    assert(app_balance_debug.slow_applied_rad == 0 && app_balance_debug.slow_next_rad == 0);
    puts("Slow reference: shadow identity, quiet delay, freeze gates, slew/range limits and reset passed");
    return 0;
}
