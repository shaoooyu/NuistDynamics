#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include <stdint.h>

typedef struct {
    float roll_rad;
    float roll_rate_rad_s;
    /* Internal algorithm unit is rad/s; driver and communication units are rpm. */
    float reaction_wheel_speed_rad_s;
} app_balance_input_t;

/* Balance calculation only. No rear-wheel motion, steering, run permission,
 * HAL, drivers or I/O. Lifecycle is managed by app_control. */
void app_balance_init(void);
void app_balance_reset(void);
/* Algorithm and tuning parameters are undecided. The return value is the
 * reaction-wheel torque command. dt_ms is the elapsed control period in ms. */
float app_balance_update(const app_balance_input_t *input,
                         float target_roll_rad, uint32_t dt_ms);

#endif
