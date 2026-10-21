#ifndef BIKE_CONFIG_H
#define BIKE_CONFIG_H

/* Timing matches the current CubeMX setup. Hardware/protocol values are filled
 * after the actual motor, CH040 and wireless specifications are confirmed. */
/* Match this value to the TIM7 period when changing the timer setup. */
#define CONTROL_PERIOD_MS       1U
/* Live UI snapshots: 20 Hz; unchanged regions are not retransmitted. */
#define UI_PERIOD_MS           50U
#define IMU_TIMEOUT_MS         20U
#define MOTOR_TIMEOUT_MS       50U
#define COMMAND_TIMEOUT_MS    200U

/* Enable the application skeleton. Drivers and algorithms still contain stubs. */
#ifndef APP_CONTROL_ENABLE
#define APP_CONTROL_ENABLE      1U
#endif

/* Debug byte transport: 3 = wireless (default), 1 = wired DAPLink.
 * Only the selected UART starts debug DMA reception. Rebuild to switch. */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART          3U
#endif

/* Conversion used only when passing reaction-wheel feedback to the balance
 * algorithm, whose internal angular-speed unit is rad/s. */
#define RAD_S_PER_RPM            0.1047197551f

#endif
