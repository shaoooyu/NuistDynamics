#include "driver_imu.h"

#include "main.h"

volatile driver_imu_data_t driver_imu_data;
static bool initialized;

bool driver_imu_init(void)
{
    driver_imu_data = (driver_imu_data_t){0};
    initialized = true;
    /* Start the CH100 DMA/interrupt reception here later. */
    return true;
}

bool driver_imu_reset(void)
{
    if (!initialized) {
        return false;
    }

    /* Drive the CH100 reset pin and clear parser state here later. */
    driver_imu_data.valid = false;
    return true;
}
