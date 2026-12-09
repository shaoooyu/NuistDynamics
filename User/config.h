#ifndef BIKE_CONFIG_H
#define BIKE_CONFIG_H

/* Timing matches the current CubeMX setup. Hardware/protocol values are filled
 * after the actual motor, CH040 and wireless specifications are confirmed. */
/* Match this value to the TIM7 period when changing the timer setup. */
#define CONTROL_PERIOD_MS       2U
#ifndef APP_CONTROL_PHASE_SYNC
#define APP_CONTROL_PHASE_SYNC 0U
#endif
/* Factory fallback modes only. Cutoffs and modes are runtime configuration v5,
 * persisted together. Nonzero dynamic mode requires active feedback filtering. */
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
/* Execution permission: 0 PID, 1 PID + dynamic comparison, 2 dynamic + PID comparison.
 * Full PID I/D remains available in all three modes. */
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
/* Metadata contract; coefficients come exclusively from applied configuration. */
#define APP_DYNAMIC_VERSION 2U
#ifndef APP_EQUILIBRIUM_ENABLE
#define APP_EQUILIBRIUM_ENABLE 1
#endif
#if APP_EQUILIBRIUM_ENABLE != 0 && APP_EQUILIBRIUM_ENABLE != 1
#error "APP_EQUILIBRIUM_ENABLE must be 0 or 1"
#endif
/* Command-equivalent ratios from the 2026-11-27 two-frequency model.
 * Not a physical COM-height calibration. Modes default OFF, including migration. */
#define APP_EQUILIBRIUM_ALGORITHM "momentum_equilibrium_v3"
#define APP_EQUILIBRIUM_J_OVER_G 0.052483054085f
#define APP_EQUILIBRIUM_JW_OVER_G 0.000143251770164f
/* Residual leak is s^-1; wheel reserve uses a conservative equivalent inertia.
 * These are engineering constraints, not a certified physical envelope. */
#define APP_EQUILIBRIUM_RESIDUAL_LEAK_PER_S 0.10f
#define APP_EQUILIBRIUM_JW_MIN 0.00835f
#define APP_EQUILIBRIUM_RESERVE_HORIZON_S 0.5f

#ifndef APP_FAST_BALANCE_ENABLE
#define APP_FAST_BALANCE_ENABLE 1
#endif
#ifndef APP_EQ_MOVING_ENABLE
#define APP_EQ_MOVING_ENABLE 1
#endif
#if (APP_FAST_BALANCE_ENABLE != 0 && APP_FAST_BALANCE_ENABLE != 1) || (APP_EQ_MOVING_ENABLE != 0 && APP_EQ_MOVING_ENABLE != 1)
#error "Fast balance and moving reference switches must be 0 or 1"
#endif
#define APP_FAST_CUTOFF_HZ 1.6f
#define APP_FAST_G_NOM 59.9354934f
#define APP_FAST_GAIN 0.65f
#define APP_FAST_LIMIT_NM 0.60f
#define APP_FAST_BLEND_PER_S 2.0f
#define APP_FAST_ALGORITHM "momentum_fast_v3"
/* Profile 3 only: unity-DC lead on the momentum estimate, not raw gyro.
 * H(z)=1+0.5*(1-LP4Hz(z)); finite high-frequency boost, same 0.60 Nm cap. */
#define APP_FAST_LEAD_GAIN 0.5f
#define APP_FAST_LEAD_HZ 4.0f
#define APP_EQ_MOVING_KI 4.4e-6f
#define APP_EQ_MOVING_SLEW_RAD_S 0.000872664626f /* 0.05 deg/s */
#define APP_EQ_MOVING_SETTLE_MS 2000U

/* Candidate 172 incremental LQR, 500 Hz. Runtime OFF/SHADOW/ON; boot OFF.
 * These are discrete gains, not the legacy K/R/W parameterization. */
#ifndef APP_LQR_ENABLE
#define APP_LQR_ENABLE 1U
#endif
#if APP_LQR_ENABLE != 0U && APP_LQR_ENABLE != 1U
#error "APP_LQR_ENABLE must be 0 or 1"
#endif
#define APP_LQR_ALGORITHM "incremental_feedback_v2"
#define APP_LQR_MEMORY 0.9624025050933873f
#define APP_LQR_ANGLE 4.814332377644679f
#define APP_LQR_RATE 1.1485699847787554f
#define APP_LQR_WHEEL 0.00014253052374603898f
/* Joint-design candidate J1: +10% angle / +15% rate. Screened with
 * wheel_scale=1.75, response=1, equilibrium.fc=.5 Hz, fast.profile=2.
 * These are a gain variant, not a newly solved Riccati optimum. */
#define APP_LQR_J1_ANGLE 5.295765615409147f
#define APP_LQR_J1_RATE 1.3208554824955686f
/* RF2: independent four-coefficient state-feedback redesign, NOT a new DARE
 * optimum. R04 boundary interpolation, screened with wheel/response=1,
 * LP8, equilibrium=.5 Hz, fast profile2. Keep legacy profiles unchanged. */
#define APP_LQR_RF2_MEMORY 0.9628702410149612f
#define APP_LQR_RF2_ANGLE 5.224317089550924f
#define APP_LQR_RF2_RATE 1.5048087124904521f
#define APP_LQR_RF2_WHEEL 0.00030365417299043436f
/* D116 halfway toward J1: four-coefficient candidate, wheel/response=1,
 * LP8, equilibrium=.5 Hz, fast profile2. Not a new DARE optimum. */
#define APP_LQR_D50_MEMORY 0.9654175046545351f
#define APP_LQR_D50_ANGLE 4.8363523031844124f
#define APP_LQR_D50_RATE 1.4795050718450469f
#define APP_LQR_D50_WHEEL 0.0003342611605364439f

/* Runtime response scaling preserves DC state-feedback gains. Default scale=1.
 * Disable this switch to reject any non-unit response setting. */
#ifndef APP_LQR_RESPONSE_ENABLE
#define APP_LQR_RESPONSE_ENABLE 1U
#endif
#if APP_LQR_RESPONSE_ENABLE != 0U && APP_LQR_RESPONSE_ENABLE != 1U
#error "APP_LQR_RESPONSE_ENABLE must be 0 or 1"
#endif
/* Slow reference: runtime off/shadow/on, factory OFF, zero-speed target.
 * ON requires dynamic ON or LQR ON. Compile-out rejects nonzero saved modes. */
#ifndef APP_SLOW_REFERENCE_ENABLE
#define APP_SLOW_REFERENCE_ENABLE 1U
#endif
#if APP_SLOW_REFERENCE_ENABLE != 0U && APP_SLOW_REFERENCE_ENABLE != 1U
#error "APP_SLOW_REFERENCE_ENABLE must be 0 or 1"
#endif
/* Momentum monitoring and existing-reference coordination; no torque injection.
 * Runtime mode defaults to SHADOW. Encoder margins use the configured trip,
 * not a measured torque envelope or a certified recoverability boundary. */
#ifndef APP_MOMENTUM_ENABLE
#define APP_MOMENTUM_ENABLE 1U
#endif
#if APP_MOMENTUM_ENABLE != 0U && APP_MOMENTUM_ENABLE != 1U
#error "APP_MOMENTUM_ENABLE must be 0 or 1"
#endif
#define APP_MOMENTUM_ALGORITHM "reserve_reference_v1"
#define APP_MOMENTUM_CUTOFF_HZ 0.1f
#define APP_MOMENTUM_SETTLE_MS 5000U
/* Moving bias estimator; legacy macro name retained. No saved-config changes.
 * Disable to remove its history buffer and 10 Hz auxiliary telemetry. */
#ifndef APP_MOVING_BIAS_SHADOW_ENABLE
#define APP_MOVING_BIAS_SHADOW_ENABLE 1U
#endif
#if APP_MOVING_BIAS_SHADOW_ENABLE != 0U && APP_MOVING_BIAS_SHADOW_ENABLE != 1U
#error "APP_MOVING_BIAS_SHADOW_ENABLE must be 0 or 1"
#endif
/* 1: select two-turn mean in the existing slow off/shadow/on path while moving.
 * 0: retain original S1 and diagnostic-only bias estimator. */
#ifndef APP_MOVING_REFERENCE_ENABLE
#define APP_MOVING_REFERENCE_ENABLE (APP_MOVING_BIAS_SHADOW_ENABLE && APP_SLOW_REFERENCE_ENABLE)
#endif
#if APP_MOVING_REFERENCE_ENABLE != 0U && APP_MOVING_REFERENCE_ENABLE != 1U
#error "APP_MOVING_REFERENCE_ENABLE must be 0 or 1"
#endif
#if APP_MOVING_REFERENCE_ENABLE && (!APP_MOVING_BIAS_SHADOW_ENABLE || !APP_SLOW_REFERENCE_ENABLE)
#error "Moving reference requires estimator and slow reference"
#endif
/* Provisional disturbance admission, not measured robustness boundaries. */
#define APP_MOVING_RATE_GATE_RAD_S 0.03490658504f /* 2 deg/s */
#define APP_MOVING_ANGLE_GATE_RAD 0.01308996939f /* 0.75 deg */
/* Observer factory OFF; ON selects the angle. Gyro and raw protections remain;
 * the selected observer angle is also checked against the fall threshold. */
#ifndef APP_OBSERVER_ENABLE
#define APP_OBSERVER_ENABLE 1U
#endif
#if APP_OBSERVER_ENABLE != 0U && APP_OBSERVER_ENABLE != 1U
#error "APP_OBSERVER_ENABLE must be 0 or 1"
#endif
/* Hold-aware v4 adds a delayed, rate-limited weak return to a held angle.
 * This is a low-frequency prior, NOT a new independent angle observation.
 * Short holds keep gyro prediction; the raw projection remains forbidden.
 * >0.02 deg disagreement for 8 s raises a latched warning and
 * freezes bias learning; prediction/correction remain continuous. Only >1 deg
 * disagreement/nonfinite estimates reject ON; NEVER project onto raw.
 * These engineering thresholds are not statistical estimation error bounds. */
#define APP_OBSERVER_ALGORITHM "gyro_hold_v4"
#define APP_OBSERVER_HELD_GRACE_MS 8000U
#define APP_OBSERVER_HELD_CUTOFF_HZ 0.02f
#define APP_OBSERVER_HELD_SLEW_RAD_S 0.0000523598776f /* 0.003 deg/s */
#define APP_OBSERVER_PREDICTION_MAX_MS 8000U
#define APP_OBSERVER_PREDICTION_EVIDENCE_RAD 0.00034906585f /* 0.02 deg */
#define APP_OBSERVER_REJECT_DEVIATION_RAD 0.01745329252f /* 1 deg */
/* Live UI snapshots: 20 Hz; unchanged regions are not retransmitted. */
#define UI_PERIOD_MS           50U
#define IMU_TIMEOUT_MS         20U
#define MOTOR_TIMEOUT_MS       50U
#define COMMAND_TIMEOUT_MS    200U

/* Provisional command/trip limits, not an identified mechanical model.
 * Roll is relative to the calibrated upright trim; speed is encoder motor rpm.
 * A healthy flywheel speed trip brakes the live current session; other faults disable. */
#define ARMING_TIMEOUT_MS           2000U
#define BALANCE_ARM_ROLL_RAD       0.0872664626f /* 5 deg */
#define BALANCE_FALL_ROLL_RAD       0.2617993878f /* 15 deg; shutdown, not recoverability */
#define WHEEL_ARM_SPEED_RPM         100.0f
#define WHEEL_TRIP_SPEED_RPM        3000.0f
/* Opposing current at half the run limit; soften the final 300 rpm. */
#define MOTOR_BRAKE_ILIMIT_MA       (MOTOR_RUN_ILIMIT_MA / 2U)
/* Build opposing current: 0 -> 25 A in 0.5 s. Retire motoring current faster. */
#define MOTOR_BRAKE_IQ_SLEW_MA_S     50000U
#define MOTOR_BRAKE_RELEASE_MA_S    250000U
#define MOTOR_BRAKE_TAPER_RPM       300.0f
#define MOTOR_BRAKE_ZERO_RPM          5.0f
#define MOTOR_BRAKE_SETTLE_MS       100U
#define MOTOR_BRAKE_TIMEOUT_MS     8000U
/* Must exceed the speed trip so braking can start and continue above it.
 * Absolute shutdown bound during braking; never permits spinning ARM. */
#define MOTOR_BRAKE_TRIP_RPM        4000.0f

/* Wheel CAN v5 over classic standard CAN. */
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
/* Wheel CAN v5: 0 applies the current reference directly, without a slew ramp.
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

/* 2026-11-12 rear restored to 1 mOhm, 21:1 VBUS; match FOC 50 A ceiling. */
#ifndef MOTOR_REAR_ILIMIT_MA
#define MOTOR_REAR_ILIMIT_MA 50000U
#endif
#ifndef MOTOR_REAR_IQ_MA_PER_NM
#define MOTOR_REAR_IQ_MA_PER_NM MOTOR_IQ_MA_PER_NM
#endif
#ifndef MOTOR_REAR_SIGN
#define MOTOR_REAR_SIGN 1
#endif
#define MOTOR_REAR_TORQUE_LIMIT_NM ((float)MOTOR_REAR_ILIMIT_MA / MOTOR_REAR_IQ_MA_PER_NM)
#define MOTOR_REAR_TRIP_RPM 2000.0f
#define MOTOR_REAR_TEST_MAX_MS 600000U
#define MOTOR_REAR_DEFAULT_TARGET_RPM 20.0f
/* Rear speed PI runs locally in FOC; host streams RPM at 50 Hz.
 * Motor-shaft rpm; no wheel/gear conversion or host tuning override. */
#define MOTOR_REAR_CONTROL_MS 20U
#define MOTOR_REAR_ACK_TIMEOUT_MS 60U
/* Five missed 20 ms speed targets, then the next target and its applied ACK. */
#define MOTOR_REAR_UART_SPEED_ACK_TIMEOUT_MS 130U
#define MOTOR_REAR_FEEDBACK_TIMEOUT_MS 80U
#define MOTOR_REAR_START_TIMEOUT_MS 100U
#define MOTOR_REAR_SPEED_LIMIT_RPM MOTOR_REAR_TRIP_RPM /* Exclusive: do not command the trip point. */
#if MOTOR_REAR_ILIMIT_MA < 50U || MOTOR_REAR_ILIMIT_MA > 50000U
#error "Rear 1 mOhm current limit must be 50..50000 mA"
#endif
#if MOTOR_REAR_SIGN != 1 && MOTOR_REAR_SIGN != -1
#error "MOTOR_REAR_SIGN must be +1 or -1"
#endif

/* Enable the balance application; host command reception remains pending. */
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
#ifndef APP_BALANCE_LATENCY
#define APP_BALANCE_LATENCY 0U
#endif
#ifndef APP_FOC_CURRENT_TEST
#define APP_FOC_CURRENT_TEST     0U
#endif
/* Torque calibration profiles: +/-3 A short, +/-4 A short/long. Selection
 * never starts output. Default profile 1 is +3 A for 500 ms. */
#ifndef FOC_TEST_ILIMIT_MA
#define FOC_TEST_ILIMIT_MA          4000U /* Independent of the vehicle run limit. */
#endif
#define FOC_TEST_CURRENT_MA          3000
#ifndef FOC_TEST_HIGH_CURRENT_MA
#define FOC_TEST_HIGH_CURRENT_MA     4000
#endif
#ifndef FOC_TEST_DURATION_MS
#define FOC_TEST_DURATION_MS          500U
#endif
#ifndef FOC_TEST_LONG_DURATION_MS
#define FOC_TEST_LONG_DURATION_MS    1000U
#endif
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
