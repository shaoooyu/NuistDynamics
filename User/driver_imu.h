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
     * Driver converts CH040 RFU axes (X right, Y forward, Z up) to this
     * frame. If the board is mounted differently, configure CH040 with its
     * CONFIG IMU URFR command before using this driver. */
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    uint32_t timestamp_ms;
    bool valid;
} driver_imu_data_t;

extern volatile driver_imu_data_t driver_imu_data;

/* Owns USART2 DMA reception and PA1 reset. */
bool driver_imu_init(void);
/* Reset the sensor, discard a partial frame and restart USART2 reception. */
bool driver_imu_reset(void);

/* Manual provisioning only: call after driver_imu_init(), before starting
 * control, with interrupts enabled and USART2 matching the sensor's CURRENT
 * baud (this board is now 921600). Blocks for several seconds; each command
 * has a bounded timeout. Requires the CH040 ASCII command interface.
 * Sets 921600 baud / HI91 at 500 Hz, saves with SAVECONFIG, hardware-resets
 * the sensor and verifies CRC-valid reception at approximately 500 frames/s.
 * No automatic startup call or persistent "already configured" flag.
 * After success, set CubeMX USART2 baud to 921600 and remove the one-time call.
 * On failure, settings may already be saved; false does NOT imply rollback. */
bool driver_imu_configure_once(void);

/* These hooks are called by the single HAL UART callback implementation in
 * hal_callbacks.c.  They intentionally do not expose a HAL type in this header. */
void driver_imu_rx_event(uint16_t size);
void driver_imu_rx_error(void);
void driver_imu_rx_abort_complete(void);

#endif
