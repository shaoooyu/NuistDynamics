#ifndef BIKE_CONFIG_H
#define BIKE_CONFIG_H

/* Timing matches the current CubeMX setup. Hardware/protocol values are filled
 * after the actual motor, CH040 and wireless specifications are confirmed. */
/* Match this value to the TIM7 period when changing the timer setup. */
#define CONTROL_PERIOD_MS       2U
/* Live UI snapshots: 20 Hz; unchanged regions are not retransmitted. */
#define UI_PERIOD_MS           50U
#define IMU_TIMEOUT_MS         20U
#define MOTOR_TIMEOUT_MS       50U
#define COMMAND_TIMEOUT_MS    200U

/* Enable the application skeleton. Drivers and algorithms still contain stubs. */
#ifndef APP_CONTROL_ENABLE
#define APP_CONTROL_ENABLE      1U
#endif

/* Run current limit; INIT calibration uses its own current limits. */
#ifndef MOTOR_RUN_ILIMIT_MA
#define MOTOR_RUN_ILIMIT_MA       2000U
#endif

/* Standalone FOC test: boot prepares automatically; g requests a pulse.
 * Default remains the bench test. See FOC_CURRENT_TEST.md for build modes. */
#ifndef APP_FOC_CURRENT_TEST
#define APP_FOC_CURRENT_TEST     1U
#endif
#define FOC_TEST_CURRENT_MA      2000
#define FOC_TEST_DURATION_MS     3000U

/* Debug byte transport: 3 = wireless (default), 1 = wired DAPLink.
 * Only the selected UART starts debug DMA reception. Rebuild to switch. */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART          3U
#endif

/* Finite capture: 68 bytes/sample (512 = 34 KiB).
 * At 500 Hz: i/c ~1.024 s; l ~10.24 s with divider 10.
 * Long mode is unfiltered trend snapshots, not noise/PSD acquisition. */
#ifndef APP_DEBUG_SAMPLES
#define APP_DEBUG_SAMPLES       512U
#endif
#ifndef APP_DEBUG_LONG_DIVIDER
#define APP_DEBUG_LONG_DIVIDER  10U
#endif

/* Conversion used only when passing reaction-wheel feedback to the balance
 * algorithm, whose internal angular-speed unit is rad/s. */
#define RAD_S_PER_RPM            0.1047197551f

#endif
