#ifndef DRIVER_IMU_H
#define DRIVER_IMU_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float roll_rad;
    float roll_rate_rad_s;
    /* Body frame: X forward, Y left, Z up; units: m/s^2.
     * Accelerometer specific force, not gravity-compensated acceleration.
     * At rest and upright: approximately (0, 0, +9.81).
     * Driver converts CH100 units and mounting orientation to this frame. */
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    uint32_t timestamp_ms;
    bool valid;
} driver_imu_data_t;

extern volatile driver_imu_data_t driver_imu_data;

/* Owns USART2 DMA reception and PA1 reset. */
bool driver_imu_init(void);
/* USART2/DMA receive handling will update driver_imu_data. */
bool driver_imu_reset(void);

/* These hooks are called by the single HAL UART callback implementation in
 * hal_callbacks.c.  They intentionally do not expose a HAL type in this header. */
void driver_imu_rx_event(uint16_t size);
void driver_imu_rx_error(void);
void driver_imu_rx_abort_complete(void);

#endif
