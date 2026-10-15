#include "app_balance.h"

void app_balance_init(void)
{
    /* Algorithm state will be added after the plant and controller are chosen. */
}

void app_balance_reset(void)
{
    /* Reset PID/LQR state here. */
}

float app_balance_update(const app_balance_input_t *input,
                         float target_roll_rad, uint32_t dt_ms)
{
    (void)input;
    (void)target_roll_rad;
    (void)dt_ms;

    /* Flow-only placeholder. No controller is selected yet. */
    return 0.0f;
}
