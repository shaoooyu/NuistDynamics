#include "driver_motor.h"

#include "main.h"

static driver_motor_config_t motor_config[DRIVER_MOTOR_COUNT];
volatile driver_motor_feedback_t
    driver_motor_feedback[DRIVER_MOTOR_COUNT];
static bool initialized;

bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT])
{
    if (config == NULL) {
        return false;
    }

    for (uint32_t i = 0U; i < DRIVER_MOTOR_COUNT; ++i) {
        motor_config[i] = config[i];
        driver_motor_feedback[i] = (driver_motor_feedback_t){0};
    }

    initialized = true;
    /* Configure filters and start FDCAN reception here later. */
    return true;
}

bool driver_motor_enable(driver_motor_id_t id, bool enable)
{
    (void)enable;
    return initialized && id < DRIVER_MOTOR_COUNT;
}

bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm)
{
    (void)torque_nm;
    return initialized && id < DRIVER_MOTOR_COUNT;
}

bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm)
{
    (void)speed_rpm;
    return initialized && id < DRIVER_MOTOR_COUNT;
}
