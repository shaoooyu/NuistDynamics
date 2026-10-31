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

/* Initial vehicle tuning: 10 kg, 0.3 m CoM, direct drive; NOT validated ratings.
 * Roll is relative to the calibrated upright trim; speed is encoder motor rpm.
 * Hard trips submit zero torque + disable, not active braking. */
#define ARMING_TIMEOUT_MS           2000U
#define BALANCE_ARM_ROLL_RAD       0.0872664626f /* 5 deg */
#define BALANCE_FALL_ROLL_RAD       0.2617993878f /* 15 deg; shutdown, not recoverability */
#define WHEEL_ARM_SPEED_RPM         100.0f
#define WHEEL_TRIP_SPEED_RPM        3000.0f /* Provisional; flywheel not speed-qualified. */

/* Protocol v4 over classic extended CAN. */
#ifndef MOTOR_RUN_ILIMIT_MA
/* Vehicle run limit; independent of the 4 A calibration profile. */
#define MOTOR_RUN_ILIMIT_MA      50000U
#endif
#ifndef MOTOR_IQ_MA_PER_NM
/* X6215 KV330, 2026-10-26: Kt ~= 0.032 N*m/A, hence 1000/Kt mA/N*m.
 * Repeated +/-4 A tests; J=0.006632096 kg*m^2 includes the flywheel only.
 * Initial low-speed calibration: see experiments/2026-10-26_torque/repeatability.
 * The 50000 mA limit extrapolates to +/-1.6 N*m; verify above 4 A. */
#define MOTOR_IQ_MA_PER_NM       31250.0f
#endif
#ifndef MOTOR_IQ_SLEW_MA_S
/* Protocol v4: 0 applies the current reference directly, without a slew ramp.
 * The FOC current regulator and current/fault limits remain active. */
#define MOTOR_IQ_SLEW_MA_S             0U
#endif
#define MOTOR_TORQUE_LIMIT_NM ((float)MOTOR_RUN_ILIMIT_MA / MOTOR_IQ_MA_PER_NM)
/* Same axis mapping for commanded wheel torque and measured wheel speed. */
#ifndef MOTOR_REACTION_SIGN
#define MOTOR_REACTION_SIGN 1
#endif
#if MOTOR_REACTION_SIGN != 1 && MOTOR_REACTION_SIGN != -1
#error "MOTOR_REACTION_SIGN must be +1 or -1"
#endif
#define MOTOR_ACK_TIMEOUT_MS 20U
/* v22d enables its power stage 20 ms after the first accepted target. */
#define MOTOR_START_TIMEOUT_MS 50U
#define MOTOR_STOP_TIMEOUT_MS 200U

/* Enable the balance application; host communication and rear drive are pending. */
#ifndef APP_CONTROL_ENABLE
#define APP_CONTROL_ENABLE      1U
#endif

/* Select here: 1 = standalone FOC test, 0 = balance application. */
#ifndef APP_FOC_CURRENT_TEST
#define APP_FOC_CURRENT_TEST     0U
#endif
/* Torque calibration profiles: +/-3 A short, +/-4 A short/long. Selection
 * never starts output. Default profile 1 is +3 A for 500 ms. */
#ifndef FOC_TEST_ILIMIT_MA
#define FOC_TEST_ILIMIT_MA          4000U /* Independent of the vehicle run limit. */
#endif
#define FOC_TEST_CURRENT_MA          3000
#define FOC_TEST_HIGH_CURRENT_MA     4000
#define FOC_TEST_DURATION_MS          500U
#define FOC_TEST_LONG_DURATION_MS    1000U
#define FOC_TEST_BASELINE_MS          300U
#define FOC_TEST_COAST_MS            2000U /* Powered zero-Iq observation. */
#define FOC_TEST_SLEW_MA_S              0U /* Same reference step as proven test. */
#define FOC_TEST_START_RPM_X10         50  /* <=5 rpm before any target stream. */
#define FOC_TEST_TRIP_RPM_X10        3000  /* 300 rpm, provisional bench bound. */
#define FOC_TEST_SAMPLES            2048U /* 28 bytes/sample = 56 KiB. */

/* Debug byte transport: 3 = wireless (default), 1 = wired DAPLink.
 * Only the selected UART starts debug DMA reception. Rebuild to switch. */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART          3U
#endif

/* Finite capture: 84 bytes/sample (512 = 42 KiB).
 * At 500 Hz: capture imu/control ~1.024 s; capture long ~10.24 s.
 * Long mode is unfiltered trend snapshots, not noise/PSD acquisition. */
#ifndef APP_DEBUG_SAMPLES
#define APP_DEBUG_SAMPLES       512U
#endif
#ifndef APP_DEBUG_LONG_DIVIDER
#define APP_DEBUG_LONG_DIVIDER  10U
#endif

/* Continuous CSV rates at the current 2 ms control period. Shared RAM buffer. */
#define APP_DEBUG_STREAM_100_DIVIDER 5U
#define APP_DEBUG_STREAM_250_DIVIDER 2U
#define APP_DEBUG_STREAM_500_DIVIDER 1U

/* Conversion used only when passing reaction-wheel feedback to the balance
 * algorithm, whose internal angular-speed unit is rad/s. */
#define RAD_S_PER_RPM            0.1047197551f

#endif
