/* Host-only entry point: real estimator and balance kernel, measured inputs.
 * This replays admission, not the unmeasured response of a changed vehicle. */
#include "app_moving_bias.h"
#include "config.h"
#include <math.h>
#include <stdint.h>
#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif
typedef struct {
    float mean_rad_s,reference_rad,torque_nm,window_s,covered_turns;
    uint32_t flags,resets,slow_flags;
} replay_result_t;
static bool running;
static app_balance_tuning_t c;
EXPORT void replay_reset(void) {
    c=*app_balance_defaults(); c.dynamic.mode=2;c.filter.mode=2;c.slow.mode=2;
    c.dynamic.k=112;c.dynamic.w=.0036414f;c.dynamic.rate_high=8;
    c.dynamic.rate_low=18;c.dynamic.cutoff_hz=2.5f;c.filter.cutoff_hz=8;
    c.upright_rad=-.00959931128f;
    c.slow.ki=2.2e-6f;c.slow.limit_rad=.0034906585f;c.slow.slew_rad_s=.000104719755f;
    app_balance_configure(&c);app_moving_bias_reset();running=false;
}
EXPORT void replay_step(const float *v,replay_result_t *out) {
    /* balance, rear command, output, speed valid, rear fault, rpm, target,
     * selected roll, raw rate, relative wheel rad/s. All samples are2ms. */
    bool on=v[0]!=0;
    if(on!=running) {app_balance_reset();app_moving_bias_reset();running=on;}
    float u=0;
    if(on) {
        app_moving_bias_input_t in={.rear_enabled=v[1]!=0,.rear_output_enabled=v[2]!=0,
            .rear_valid=v[3]!=0,.rear_fault=v[4]!=0,.rear_rpm=v[5],.target_rpm=v[6],
            .wheel_rad_s=v[9]+v[8],.actual_reference_rad=app_balance_debug.slow_next_rad,
            .guarded=fabsf(v[8])>APP_MOVING_RATE_GATE_RAD_S ||
                (app_balance_debug.valid && fabsf(v[7]-app_balance_debug.dynamic_roll_ref_rad)>APP_MOVING_ANGLE_GATE_RAD)};
        app_moving_bias_update(&in,&c,2);
        app_balance_input_t b={.roll_rad=v[7],.roll_rate_rad_s=v[8],.reaction_wheel_speed_rad_s=v[9],
            .moving_reference_selected=!!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED),
            .moving_mean_valid=!!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID),
            .moving_update_allowed=app_moving_bias_update_allowed(),.moving_mean_rad_s=app_moving_bias_debug.mean_rad_s};
        u=app_balance_update(&b,2);
        app_moving_bias_feedback(&app_balance_debug,
            (b.moving_reference_selected && (app_balance_debug.slow_flags&APP_SLOW_MOTION)) ||
            (app_balance_debug.slow_flags&APP_SLOW_SATURATION));
    }
    *out=(replay_result_t){app_moving_bias_debug.mean_rad_s,app_balance_debug.slow_next_rad,u,
        app_moving_bias_debug.window_s,app_moving_bias_debug.covered_turns,
        app_moving_bias_debug.flags,app_moving_bias_debug.resets,app_balance_debug.slow_flags};
}
