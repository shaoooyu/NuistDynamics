#ifndef BIKE_CONFIG_H
#define BIKE_CONFIG_H

/* Timing matches the current CubeMX setup. Hardware/protocol values are filled
 * after the actual motor, CH040 and wireless specifications are confirmed. */
/* Match this value to the TIM7 period when changing the timer setup. */
#define CONTROL_PERIOD_MS       2U
/* 8 Hz bilinear/prewarped gyro-feedback low-pass. Mode: 0 bypass,
 * 1 shadow (record only), 2 active. Runtime changes require stopped output.
 * Mode is NOT stored in Flash; reset restores this default. */
#ifndef APP_RATE_FILTER_ENABLE
#define APP_RATE_FILTER_ENABLE 1U
#endif
#ifndef APP_RATE_FILTER_DEFAULT_MODE
#define APP_RATE_FILTER_DEFAULT_MODE 0U
#endif
#if (APP_RATE_FILTER_ENABLE != 0U && APP_RATE_FILTER_ENABLE != 1U) || APP_RATE_FILTER_DEFAULT_MODE > 2U
#error "Invalid rate filter configuration"
#endif
#if !APP_RATE_FILTER_ENABLE && APP_RATE_FILTER_DEFAULT_MODE != 0U
#error "Disabled rate filter requires bypass default"
#endif
#if CONTROL_PERIOD_MS != 2U
#error "Recalculate rate filter coefficients when changing control period"
#endif
/* Fixed K100 / W36.414e-4 candidate with a 1.5 Hz rate shelf after LP8.
 * 0 off: saved PID; 1 shadow: compute candidate only; 2 on: use candidate.
 * Nonzero mode requires LP8 on and positive pure-P saved gains. No Flash write. */
#ifndef APP_DYNAMIC_ENABLE
#define APP_DYNAMIC_ENABLE 1U
#endif
#ifndef APP_DYNAMIC_DEFAULT_MODE
#define APP_DYNAMIC_DEFAULT_MODE 0U
#endif
#if (APP_DYNAMIC_ENABLE != 0U && APP_DYNAMIC_ENABLE != 1U) || APP_DYNAMIC_DEFAULT_MODE > 2U
#error "Invalid dynamic feedback configuration"
#endif
#if !APP_DYNAMIC_ENABLE && APP_DYNAMIC_DEFAULT_MODE != 0U
#error "Disabled dynamic feedback requires off default"
#endif
#if APP_DYNAMIC_DEFAULT_MODE != 0U && (!APP_RATE_FILTER_ENABLE || APP_RATE_FILTER_DEFAULT_MODE != 2U)
#error "Dynamic default requires active LP8 default"
#endif
/* Version 1 constants: change the version/host contract if changing these. */
#define APP_DYNAMIC_VERSION 1U
#define APP_DYNAMIC_K 100.0f
#define APP_DYNAMIC_W 0.0036414f
#define APP_DYNAMIC_RATE_HIGH 8.0f
#define APP_DYNAMIC_RATE_ADD 2.5f
#define APP_DYNAMIC_B 0.009337054754f
#define APP_DYNAMIC_A 0.981325890493f
/* Live UI snapshots: 20 Hz; unchanged regions are not retransmitted. */
#define UI_PERIOD_MS           50U
#define IMU_TIMEOUT_MS         20U
#define MOTOR_TIMEOUT_MS       50U
#define COMMAND_TIMEOUT_MS    200U

/* Provisional command/trip limits, not an identified mechanical model.
 * Roll is relative to the calibrated upright trim; speed is encoder motor rpm.
 * Hard trips submit zero torque + disable, not active braking. */
#define ARMING_TIMEOUT_MS           2000U
#define BALANCE_ARM_ROLL_RAD       0.0872664626f /* 5 deg */
#define BALANCE_FALL_ROLL_RAD       0.2617993878f /* 15 deg; shutdown, not recoverability */
#define WHEEL_ARM_SPEED_RPM         100.0f
#define WHEEL_TRIP_SPEED_RPM        2000.0f /* Provisional; flywheel not speed-qualified. */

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

/* Small-excitation identification mode.  Keep at 1 while collecting data;
 * set to 0 for a competition build to disable injection and identification
 * capture at compile time.  Normal balance control is unaffected. */
#ifndef APP_IDENTIFICATION_ENABLE
#define APP_IDENTIFICATION_ENABLE 1U
#endif
#if APP_IDENTIFICATION_ENABLE != 0U && APP_IDENTIFICATION_ENABLE != 1U
#error "APP_IDENTIFICATION_ENABLE must be 0 or 1"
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

/* Debug byte transport: 3 = wireless, 1 = wired DAPLink (default).
 * Only the selected UART starts debug DMA reception. Rebuild to switch. */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART          1U
#endif

/* Shared capture storage: 144 bytes/sample (512 = 72 KiB).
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
