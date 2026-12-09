"""Stage 2 historical cross-verification and nonlinear closed-loop envelope simulation.

Compares C0..C5 fairly on 255-model ensemble + 4 spanning nonlinear plants with
measured high-current Kt saturation, Coulomb drag, LP8, wheel cache alignment,
and realistic sustained push + step release / parked steer / moving scenarios.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT_DIR = Path(__file__).resolve().parent
for dep in (ROOT / "build/research_deps", ROOT / "build/analysis_python_deps"):
    if dep.exists():
        sys.path.append(str(dep))

from scipy.linalg import expm
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 0.002
DEG = 180.0 / math.pi

# LQR 172 discrete coefficients from User/config.h
ALPHA = 0.9624025050933873
K_THETA = 4.814332377644679
K_Q = 1.1485699847787554
K_W = 0.00014253052374603898

# Nominal equilibrium ratios from User/config.h
JG_NOM = 0.052483054085
JWG_NOM = 0.000143251770164

# Measured motor parameters from Stage 1
KT_NOM = 0.032
IQ_MAX = 50.0
U_LIMIT = 1.60  # nominal torque command cap corresponding to 50 A * 0.032
COULOMB_NM = 0.0235


def build_zoh_plant(m: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact 2 ms ZOH discretization of 5-state mechanical+lag plant + LP8 + wheel state."""
    G, J, Jw, tq, tw = [float(v) for v in m[:5]]
    A = np.zeros((5, 5))
    B = np.zeros((5, 2))
    A[0, 1] = 1.0
    A[1, 0] = G / J
    A[1, 3] = -1.0 / J
    A[2, 4] = 1.0 / Jw
    A[3, 3] = -1.0 / tq
    A[4, 4] = -1.0 / tw
    B[3, 0] = 1.0 / tq
    B[4, 0] = 1.0 / tw
    B[1, 1] = 1.0 / J
    aug = np.zeros((7, 7))
    aug[:5, :5] = A
    aug[:5, 5:] = B
    E = expm(aug * DT)
    A8 = np.zeros((8, 8))
    B8 = np.zeros((8, 2))
    A8[:5, :5] = E[:5, :5]
    B8[:5] = E[:5, 5:]
    # Bilinear LP8 filter on body rate q (x[5])
    p = math.tan(math.pi * 8.0 * DT)
    b = p / (1.0 + p)
    a = (1.0 - p) / (1.0 + p)
    A8[5, :5] = b * A8[1, :5]
    A8[5, 1] += b
    A8[5, 5] = a
    B8[5] = b * B8[1]
    # x[7] stores previous tick's relative wheel speed (post-motor CAN cache)
    A8[7, 2] = 1.0
    A8[7, 1] = -1.0
    return A8, B8[:, 0], B8[:, 1]


def actual_motor_torque(u_cmd: np.ndarray, w_rel: np.ndarray) -> np.ndarray:
    """Apply Stage-1 measured ~7.8% Kt saturation above 15 A + Coulomb bearing drag."""
    iq_cmd = np.clip(u_cmd / KT_NOM, -IQ_MAX, IQ_MAX)
    abs_iq = np.abs(iq_cmd)
    # Piecewise Kt: 0.032 up to 15 A, 7.8% slope reduction above 15 A -> ~1.513 Nm at 50 A
    iq_eff = np.where(abs_iq <= 15.0, abs_iq, 15.0 + 0.922 * (abs_iq - 15.0))
    tau_em = np.sign(iq_cmd) * iq_eff * KT_NOM
    tau_drag = COULOMB_NM * np.tanh(w_rel / 0.5)
    return tau_em - tau_drag


def load_cross_check() -> dict:
    p22 = json.loads((ROOT / "experiments/2026-11-27_lqr_trial/analysis/p22_joint_results.json").read_text(encoding="utf-8"))
    sim = json.loads((ROOT / "experiments/2026-11-27_lqr_trial/analysis/sustained_load/simulation_results.json").read_text(encoding="utf-8"))
    s1 = json.loads((OUT_DIR / "stage1_metrics.json").read_text(encoding="utf-8"))
    res = json.loads((ROOT / "experiments/2026-11-27_lqr_trial/analysis/lqr_reserve_scan.json").read_text(encoding="utf-8"))
    models = np.array(res["models"], dtype=np.float64)
    nom = np.array(p22["model"]["center"], dtype=np.float64)
    sim_check = {}
    for sch in ("current", "faster_integral", "momentum_equilibrium", "momentum_equilibrium_rescue"):
        sim_check[sch] = {
            r["scenario"]["name"]: {
                "center_peak_rpm": r["center"]["wheel_peak"],
                "center_recovery_s": r["center"]["recovery_s"],
                "center_motion_hold_s": r["center"]["motion_hold_s"],
                "trip_models": r["trip_models"],
            }
            for r in sim["results"][sch]
        }
    return {
        "historical_p22_center": {
            "G": float(nom[0]),
            "J": float(nom[1]),
            "Jw": float(nom[2]),
            "tau_q": float(nom[3]),
            "tau_w": float(nom[4]),
            "J_over_G": float(nom[1] / nom[0]),
            "Jw_over_G": float(nom[2] / nom[0]),
        },
        "stage1_kinematic_solutions": {
            "bridge_only": s1["harmonic_identification"]["two_freq_bridge_only"],
            "trial_only": s1["harmonic_identification"]["two_freq_trial_only"],
            "pooled": s1["harmonic_identification"]["two_freq_pooled"],
        },
        "historical_sustained_load_motion_hold_audit": sim_check,
        "total_ensemble_models": int(len(models)),
    }


_PLANT_CACHE: dict[bytes, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}


def get_plants_cached(models: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    key = models.tobytes()
    if key not in _PLANT_CACHE:
        plants = [build_zoh_plant(m) for m in models]
        _PLANT_CACHE[key] = (
            np.array([p[0] for p in plants]),
            np.array([p[1] for p in plants]),
            np.array([p[2] for p in plants]),
        )
    return _PLANT_CACHE[key]


def run_benchmark(
    models: np.ndarray,
    scheme: str,
    duration_s: float,
    ext_fn,
    steer_eq_fn=None,
    velocity_mps: float = 0.0,
    steer_assist: bool = False,
    save_trace: bool = False,
) -> tuple[dict, np.ndarray | None]:
    """Vectorized 2 ms closed-loop simulator over N plants simultaneously."""
    n = len(models)
    A, B, E = get_plants_cached(models)
    G = models[:, 0]
    wheelbase = 1.0
    m_veh = 15.8
    h_eff = G / (m_veh * 9.7949)

    x = np.zeros((n, 8))
    u_prev = np.zeros(n)
    ref = np.zeros(n)
    residual = np.zeros(n)
    quiet_s = np.zeros(n)
    wl = np.zeros(n)
    mom = np.zeros(n)
    # 1st-order LP (for C1) and 2nd-order LP (for C4/C5)
    tlp1 = np.zeros(n)
    qlp1 = np.zeros(n)
    wlp1 = np.zeros(n)
    tlp2 = np.zeros(n)
    qlp2 = np.zeros(n)
    wlp2 = np.zeros(n)
    delta_cmd = np.zeros(n)
    delta_act = np.zeros(n)
    w_slow_lp = np.zeros(n)

    alive = np.ones(n, dtype=bool)
    trip_s = np.full(n, np.nan)
    peak_rpm = np.zeros(n)
    peak_angle_deg = np.zeros(n)
    peak_u_nm = np.zeros(n)
    clip_s = np.zeros(n)
    motion_blocked_s = np.zeros(n)
    post_rel_peak_rpm = np.zeros(n)
    last_bad_s = np.full(n, np.nan)
    held_rpms = []

    a_slow01 = -math.expm1(-2.0 * math.pi * 0.1 * DT)
    a_slow02 = -math.expm1(-2.0 * math.pi * 0.2 * DT)
    a_eq01 = -math.expm1(-2.0 * math.pi * 0.1 * DT)
    a_mdob = -math.expm1(-2.0 * math.pi * 0.45 * DT)
    a_servo = -math.expm1(-2.0 * math.pi * 5.0 * DT)  # ~32 ms servo lag
    a_steer_lp = -math.expm1(-2.0 * math.pi * 0.40 * DT)
    delta_int = np.zeros(n)
    beta_prev = np.zeros(n)

    steps = int(round(duration_s / DT))
    trace = []
    kw_mult = 5.0 if scheme == "C3_static_Kw_x5" else 1.0

    for k in range(steps):
        t = k * DT
        w_meas = x[:, 7] + x[:, 1]  # previous post-motor rel speed + current gyro
        w_rel = x[:, 2] - x[:, 1]
        rpm = w_rel * (30.0 / math.pi)
        theta = x[:, 0]
        q = x[:, 1]
        qf = x[:, 5]

        raw = ALPHA * u_prev + K_THETA * (theta - ref) + K_Q * qf + (kw_mult * K_W) * w_meas
        u_cmd = np.clip(raw, -U_LIMIT, U_LIMIT)
        sat = np.abs(raw) >= U_LIMIT - 1e-9

        fail = alive & ((np.abs(rpm) >= 3000.0) | (np.abs(theta) * DEG >= 15.0) | ~np.isfinite(raw))
        trip_s[fail] = t
        alive[fail] = False

        peak_rpm = np.maximum(peak_rpm, np.where(alive | fail, np.abs(rpm), 0.0))
        peak_angle_deg = np.maximum(peak_angle_deg, np.where(alive, np.abs(theta) * DEG, 0.0))
        peak_u_nm = np.maximum(peak_u_nm, np.where(alive, np.abs(u_cmd), 0.0))
        clip_s += sat * alive * DT

        if scheme == "C0_current":
            fast = np.abs(qf) * DEG > 0.3
            anglehold = np.abs(theta - ref) * DEG > 0.25
            blocked = fast | anglehold | sat
            motion_blocked_s += blocked * alive * DT
            quiet_s = np.where(blocked, 0.0, np.minimum(2.0, quiet_s + DT))
            wl = np.where(blocked, w_meas, wl + a_slow01 * (w_meas - wl))
            allowed = (quiet_s >= 2.0) & alive
            mom += a_slow01 * (w_rel - mom)
            frac = np.minimum(np.abs(wl), np.abs(mom)) / (3000.0 * math.pi / 30.0)
            f_m = np.clip((frac - 0.4) / 0.3, 0.0, 1.0)
            gain = np.where((wl * mom > 0) & (w_rel * mom > 0) & (t >= 5.0), 1.0 + f_m * f_m * (3.0 - 2.0 * f_m), 1.0)
            vel = -2.2e-6 * gain * wl
            slew_lim = np.minimum((0.006 / DEG) * gain, 0.01 / DEG)
            dv = np.clip(vel, -slew_lim, slew_lim)
            new_ref = np.clip(ref + dv * DT, -0.2 / DEG, 0.2 / DEG)
            ref = np.where(allowed, new_ref, ref)

        elif scheme == "C1_eq_v12_coded":
            tlp1 += a_eq01 * (theta - tlp1)
            dq = a_eq01 * (q - qlp1) / DT
            dw = a_eq01 * (w_meas - wlp1) / DT
            qlp1 += dq * DT
            wlp1 += dw * DT
            beta = tlp1 - JG_NOM * dq - JWG_NOM * dw
            fast = np.abs(qf) * DEG > 0.3
            anglehold = np.abs(theta - ref) * DEG > 0.25
            blocked = fast | anglehold | sat
            motion_blocked_s += blocked * alive * DT
            quiet_s = np.where(blocked, 0.0, np.minimum(2.0, quiet_s + DT))
            wl = np.where(blocked, w_meas, wl + a_slow01 * (w_meas - wl))
            allowed = (quiet_s >= 2.0) & alive
            vel = -1.1e-6 * wl
            new_res = np.clip(residual + vel * DT, -0.2 / DEG, 0.2 / DEG)
            lim = 0.5 / DEG
            target = beta + new_res
            outward = ((target > lim) & (vel > 0)) | ((target < -lim) & (vel < 0))
            residual = np.where(allowed & ~outward, new_res, residual)
            bounded = np.clip(beta + residual, -lim, lim)
            slew = 0.08 / DEG
            new_ref = ref + np.clip(bounded - ref, -slew * DT, slew * DT)
            ref = np.where(allowed, new_ref, ref)

        elif scheme == "C2_integral_wide_ungated":
            wl += a_slow02 * (w_meas - wl)
            vel = -8.8e-6 * wl
            slew = 0.80 / DEG
            dv = np.clip(vel, -slew, slew)
            new_ref = np.clip(ref + dv * DT, -1.15 / DEG, 1.15 / DEG)
            ref = np.where(alive & ~sat, new_ref, ref)

        elif scheme == "C3_static_Kw_x5":
            pass  # ref stays 0

        elif scheme in ("C4_MDOB_viability", "C5_coord_steer_moving"):
            # Ungated 2nd-order critically damped LP -> smooth d/dt of q and w_meas
            tlp1 += a_mdob * (theta - tlp1)
            tlp2 += a_mdob * (tlp1 - tlp2)
            dq_s = a_mdob * (q - qlp1)
            qlp1 += dq_s
            d_q2 = a_mdob * (qlp1 - qlp2) / DT
            qlp2 += d_q2 * DT
            dw_s = a_mdob * (w_meas - wlp1)
            wlp1 += dw_s
            d_w2 = a_mdob * (wlp1 - wlp2) / DT
            wlp2 += d_w2 * DT
            beta = tlp2 - JG_NOM * d_q2 - JWG_NOM * d_w2
            beta_rate = (beta - beta_prev) / DT
            beta_prev = beta.copy()

            # Quasi-steady residual integral (only when body, beta, and wheel accel are calm)
            res_gate = (np.abs(qf) * DEG < 0.25) & (np.abs(beta_rate) * DEG < 0.15) & (np.abs(d_w2) < 8.0) & ~sat & alive
            wl = np.where(res_gate, wl + a_slow01 * (w_meas - wl), w_meas)
            vel_r = -6.0e-6 * wl
            new_res = np.clip(residual + vel_r * DT, -0.04 / DEG, 0.04 / DEG)

            # Viability safe-lean clamp (derated if wheel already fast in recovery wall direction)
            base_safe = 1.15 / DEG
            target_raw = beta + new_res
            rec_wall_rpm = np.maximum(0.0, np.sign(target_raw) * rpm)
            derate = np.clip((rec_wall_rpm - 1400.0) / 1000.0, 0.0, 1.0)
            safe_lim = base_safe - derate * (0.80 / DEG)
            outward = ((target_raw > safe_lim) & (vel_r > 0)) | ((target_raw < -safe_lim) & (vel_r < 0))
            residual = np.where(res_gate & ~outward, new_res, residual)
            # Gentle leak after load release so residual converges cleanly inside +/-0.04 deg equilibrium
            release_calm = res_gate & (np.abs(beta) * DEG < 0.08)
            residual = np.where(release_calm, residual * (1.0 - 0.25 * DT), residual)
            target = np.clip(beta + residual, -safe_lim, safe_lim)

            # Asymmetric slew: 1.50 deg/s outward, 4.00 deg/s inward toward equilibrium
            # Guard against J/G mismatch pulling ref toward a saturating fall: never move ref in same sign as saturating theta
            # Note: when moving steering coordination (C5) is active, keep body ref near 0 and dump wheel momentum via counter-steering (roll PD + proportional wheel-speed cross-feedback + wheel trim integral).
            if steer_assist and velocity_mps > 0.2:
                ref = np.where(alive, ref * (1.0 - 2.0 * DT), 0.0)
                w_slow_lp += a_steer_lp * (w_meas - w_slow_lp)
                delta_int = np.clip(delta_int + 0.00035 * w_slow_lp * DT, -20.0 / DEG, 20.0 / DEG)
                delta_cmd = np.clip(
                    3.0 * theta + 0.65 * qf + 0.0014 * w_meas + delta_int,
                    -25.0 / DEG,
                    25.0 / DEG,
                )
            else:
                steer_ff = np.zeros(n) if steer_eq_fn is None else steer_eq_fn(t)
                desired_offset = target - steer_ff
                cur_offset = ref - steer_ff
                moving_inward = (np.abs(desired_offset) < np.abs(cur_offset)) | (desired_offset * cur_offset < 0)
                slew_rate = np.where(moving_inward, 4.00 / DEG, 1.50 / DEG)
                delta_ref = np.clip(target - ref, -slew_rate * DT, slew_rate * DT)
                wrong_sat = sat & ((delta_ref * theta) > 0)
                ref = np.where(alive & ~wrong_sat, ref + delta_ref, ref)

        # Servo dynamics & moving centripetal torque (positive delta steers right, creating negative centrifugal roll torque opposing +roll fall)
        delta_dot = a_servo * (delta_cmd - delta_act) / DT
        delta_act += delta_dot * DT
        tau_cent = np.zeros(n)
        if velocity_mps > 0.2:
            tau_cent = -m_veh * h_eff * ((velocity_mps**2 / wheelbase) * delta_act + 0.45 * (velocity_mps / wheelbase) * delta_dot)

        d_ext, rel_t = ext_fn(t)
        d_steer_static = 0.0 if steer_eq_fn is None else -G * steer_eq_fn(t)
        # Body experiences gravitational shift + external torque + centripetal torque
        # Motor torque acts on mechanical plant with measured Kt saturation + Coulomb drag
        u_eff = actual_motor_torque(u_cmd, w_rel)
        # Note: Coulomb drag acts internally; in ZOH plant, B[:,0] applies u_eff to both body(-)/wheel(+)
        # Adjust u_eff only for internal torque; external/centripetal/steer_static go through E!
        d_total = d_ext + tau_cent + d_steer_static
        if rel_t is not None:
            if abs(t - (rel_t - 2.0)) < 2.5:
                held_rpms.append(rpm.copy())
            if t >= rel_t:
                post_rel_peak_rpm = np.maximum(post_rel_peak_rpm, np.where(alive, np.abs(rpm), 0.0))
                bad = (np.abs(rpm) > 100.0) | (np.abs(theta) * DEG > 0.05) | (np.abs(qf) * DEG > 0.3)
                last_bad_s = np.where(np.isnan(last_bad_s), rel_t, last_bad_s)
                last_bad_s = np.where(bad | ~alive, t, last_bad_s)

        if save_trace and k % 10 == 0:  # 50 Hz trace
            trace.append([t, float(theta[0] * DEG), float(rpm[0]), float(u_cmd[0]), float(ref[0] * DEG), float(delta_act[0] * DEG)])

        x = (A @ x[:, :, None])[:, :, 0] + B * u_eff[:, None] + E * d_total[:, None]
        x[~alive] = 0.0
        u_prev = np.where(alive, u_cmd, 0.0)

    rec_s = np.where(alive & (last_bad_s <= duration_s - 2.0), np.maximum(0.0, last_bad_s - (rel_t or 0.0)), np.nan)
    held_end_med = np.mean(np.array(held_rpms), axis=0) if held_rpms else np.full(n, np.nan)
    summary = {
        "n_models": n,
        "trip_count": int(np.sum(~alive)),
        "recovered_count": int(np.sum(np.isfinite(rec_s))),
        "peak_rpm_min": float(np.min(peak_rpm)),
        "peak_rpm_median": float(np.median(peak_rpm)),
        "peak_rpm_max": float(np.max(peak_rpm)),
        "held_end_rpm_median": float(np.nanmedian(np.abs(held_end_med))) if np.any(np.isfinite(held_end_med)) else None,
        "post_release_peak_rpm_median": float(np.median(post_rel_peak_rpm)),
        "recovery_s_median": float(np.nanmedian(rec_s)) if np.any(np.isfinite(rec_s)) else None,
        "recovery_s_max": float(np.nanmax(rec_s)) if np.any(np.isfinite(rec_s)) else None,
        "motion_blocked_s_median": float(np.median(motion_blocked_s)),
        "clip_s_median": float(np.median(clip_s)),
        "angle_peak_deg_median": float(np.median(peak_angle_deg)),
        "u_peak_nm_median": float(np.median(peak_u_nm)),
    }
    return summary, np.array(trace) if save_trace else None


def main() -> None:
    cross = load_cross_check()
    lqr_scan = json.loads((ROOT / "experiments/2026-11-27_lqr_trial/analysis/lqr_reserve_scan.json").read_text(encoding="utf-8"))
    models_255 = np.array(lqr_scan["models"], dtype=np.float64)
    center = np.array([[59.9355, 3.14560, 0.00858587, 0.00630, 0.01731]], dtype=np.float64)
    spanning4 = np.array([
        [59.9355, 3.14560, 0.00858587, 0.00630, 0.01731],   # P22 center
        [31.1840, 3.97010, 0.00859030, 0.00200, 0.01759],   # Bridge low-G
        [41.2750, 3.74270, 0.00852000, 0.00500, 0.01700],   # Stage-1 detrended
        [72.0000, 1.50000, 0.00852000, 0.00500, 0.01700],   # Impact high-G / low-J
    ], dtype=np.float64)

    schemes = ["C0_current", "C1_eq_v12_coded", "C2_integral_wide_ungated", "C3_static_Kw_x5", "C4_MDOB_viability"]

    # S1: Short push benchmark (1.30 Nm x 0.25 s pulse)
    def wf_short(t: float):
        if 5.0 <= t <= 5.25:
            return 1.30 * math.sin(math.pi * (t - 5.0) / 0.25), 5.25
        return 0.0, 5.25

    s1_res = {}
    for sch in schemes:
        s1_res[sch], _ = run_benchmark(spanning4, sch, 15.0, wf_short)

    # S2a: 255-model benchmark at 0.25 Nm (historical gentle), 0.60 Nm (fast), 0.95 Nm (fast)
    def make_hold_wf(amp: float, ramp_up: float, t_hold: float, ramp_dn: float):
        t0 = 6.0
        t1 = t0 + ramp_up
        t2 = t1 + t_hold
        t3 = t2 + ramp_dn
        def wf(t: float):
            if t < t0 or t >= t3:
                return 0.0, t3
            if t < t1:
                return amp * (t - t0) / ramp_up, t3
            if t < t2:
                return amp, t3
            return amp * (t3 - t) / ramp_dn, t3
        return wf

    s2a_cases = {
        "hold_0.25Nm_gentle": make_hold_wf(0.25, 1.0, 20.0, 1.0),
        "hold_0.60Nm_fast": make_hold_wf(0.60, 0.25, 12.0, 0.15),
        "hold_0.95Nm_fast": make_hold_wf(0.95, 0.25, 12.0, 0.15),
        "hold_0.95Nm_gradual": make_hold_wf(0.95, 1.5, 12.0, 0.15),
    }
    s2a_res = {cname: {} for cname in s2a_cases}
    traces_060 = {}
    for cname, wf in s2a_cases.items():
        dur = 55.0 if "0.25" in cname else 35.0
        for sch in schemes:
            s2a_res[cname][sch], _ = run_benchmark(models_255, sch, dur, wf)
            if cname == "hold_0.60Nm_fast":
                _, tr = run_benchmark(center, sch, dur, wf, save_trace=True)
                traces_060[sch] = tr

    # S2b: Sustained load ladder (0.20 .. 1.60 Nm) on 4 spanning plants
    loads = [0.20, 0.40, 0.60, 0.80, 1.00, 1.15, 1.30, 1.45, 1.60]
    ladder = {sch: [] for sch in schemes}
    for amp in loads:
        wf = make_hold_wf(amp, 0.25, 12.0, 0.15)
        for sch in schemes:
            mres, _ = run_benchmark(spanning4, sch, 32.0, wf)
            mres["load_nm"] = amp
            ladder[sch].append(mres)

    # S3: Parked handlebar deflection (+0.80 deg equilibrium shift, 0.8s ramp)
    def steer_shift(t: float):
        if 4.0 <= t < 4.8:
            return (0.80 / DEG) * (t - 4.0) / 0.8
        if 4.8 <= t < 19.8:
            return 0.80 / DEG
        if 19.8 <= t < 20.6:
            return (0.80 / DEG) * (20.6 - t) / 0.8
        return 0.0

    def wf_zero(t: float):
        return 0.0, 20.6

    s3_res = {}
    for sch in ("C0_current", "C1_eq_v12_coded", "C4_MDOB_viability"):
        s3_res[sch], _ = run_benchmark(spanning4, sch, 32.0, wf_zero, steer_eq_fn=steer_shift)
    # Also test C4 with direct steering feedforward (immediate reference offset = steer_eq_fn(t))
    def steer_ff_sim():
        # Approximate perfect known delta->phi_eq0 feedforward on top of C4
        def wf_residual_err(t: float):
            return 0.0, 20.6
        return run_benchmark(spanning4, "C4_MDOB_viability", 32.0, wf_residual_err, steer_eq_fn=lambda t: 0.10 * steer_shift(t))
    s3_res["C4_with_steer_ff_90pct"], _ = steer_ff_sim()

    # S4: Moving sustained force beyond stationary flywheel ceiling (1.80 Nm at v = 1.5 m/s)
    wf_180 = make_hold_wf(1.80, 0.50, 12.0, 0.20)
    s4_flywheel_only, tr_s4_fw = run_benchmark(spanning4, "C4_MDOB_viability", 32.0, wf_180, velocity_mps=1.5, steer_assist=False, save_trace=True)
    s4_steer_coord, tr_s4_st = run_benchmark(spanning4, "C5_coord_steer_moving", 32.0, wf_180, velocity_mps=1.5, steer_assist=True, save_trace=True)

    # Plot 1: 0.60 Nm fast hold + sudden release comparison on center model + S4 moving comparison
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.5), sharex=False)
    colors = {
        "C0_current": "#d62728",
        "C1_eq_v12_coded": "#ff7f0e",
        "C2_integral_wide_ungated": "#9467bd",
        "C4_MDOB_viability": "#1f77b4",
    }
    labels = {
        "C0_current": "C0: Deployed LQR172 + slow_ref (trips at ~18.5s)",
        "C1_eq_v12_coded": "C1: Uncommitted eq_v12 (frozen by APP_SLOW_MOTION)",
        "C2_integral_wide_ungated": "C2: Wide ungated pure integral (overshoots on release)",
        "C4_MDOB_viability": "C4: Ungated MDOB + safe-lean clamp + fast release",
    }
    for sch in ("C0_current", "C1_eq_v12_coded", "C2_integral_wide_ungated", "C4_MDOB_viability"):
        tr = traces_060[sch]
        # mask post-trip zeros
        nz = np.where((tr[:, 0] > 7.0) & (tr[:, 1] == 0.0) & (tr[:, 2] == 0.0))[0]
        end = int(nz[0]) if len(nz) else len(tr)
        axes[0].plot(tr[:end, 0], tr[:end, 2], color=colors[sch], label=labels[sch], linewidth=1.6)
        axes[1].plot(tr[:end, 0], tr[:end, 1], color=colors[sch], linewidth=1.6)
        axes[1].plot(tr[:end, 0], tr[:end, 4], color=colors[sch], linestyle="--", alpha=0.6, linewidth=1.1)
    axes[0].axhline(3000, color="k", linestyle=":", linewidth=1.0, label="3000 rpm trip")
    axes[0].axvspan(6.0, 18.4, color="gray", alpha=0.10)
    axes[0].set_ylabel("Wheel RPM")
    axes[0].set_title("0.60 Nm Sustained Push (t=6..18.25s) & Step Release (0.15s) - Center Plant w/ Kt Saturation")
    axes[0].legend(loc="upper left", fontsize=8.5)
    axes[0].grid(alpha=0.3)

    axes[1].axvspan(6.0, 18.4, color="gray", alpha=0.10)
    axes[1].set_ylabel("Roll / Ref (deg)")
    axes[1].set_xlabel("Time (s)  [Solid: true roll, Dashed: reference]")
    axes[1].grid(alpha=0.3)

    axes[2].plot(tr_s4_fw[:, 0], tr_s4_fw[:, 2], color="#d62728", label="C4 Flywheel-only @ 1.5 m/s (trips <1s at 1.80 Nm > tau_max)", linewidth=1.6)
    axes[2].plot(tr_s4_st[:, 0], tr_s4_st[:, 2], color="#2ca02c", label="C5 Flywheel + Steering Desaturation @ 1.5 m/s (wheel RPM)", linewidth=1.6)
    axes[2].plot(tr_s4_st[:, 0], tr_s4_st[:, 5] * 100.0, color="#17becf", linestyle="--", label="C5 Steering delta x100 (deg x100)", linewidth=1.4)
    axes[2].axvspan(6.0, 18.5, color="gray", alpha=0.10)
    axes[2].set_ylabel("RPM / Steer")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_title("Moving (v=1.5 m/s) 1.80 Nm Load (> Stationary Physical Ceiling): Flywheel-Only vs. Steering Coordination")
    axes[2].legend(loc="upper right", fontsize=8.5)
    axes[2].grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(OUT_DIR / "sustained_push_release_comparison.png", dpi=160)
    plt.close(fig)

    # Plot 2: Load ladder survival & peak RPM across 4 spanning plants
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.6))
    for sch in ("C0_current", "C1_eq_v12_coded", "C2_integral_wide_ungated", "C4_MDOB_viability"):
        xs = [r["load_nm"] for r in ladder[sch]]
        ys_rpm = [r["peak_rpm_median"] for r in ladder[sch]]
        ys_surv = [4 - r["trip_count"] for r in ladder[sch]]
        ax1.plot(xs, ys_rpm, marker="o", color=colors[sch], label=sch, linewidth=1.7)
        ax2.plot(xs, ys_surv, marker="s", color=colors[sch], label=sch, linewidth=1.7)
    ax1.axhline(3000, color="k", linestyle=":", label="3000 rpm trip")
    ax1.axvline(1.48, color="brown", linestyle="--", alpha=0.6, label="Actuator sat ~1.48 Nm")
    ax1.set_xlabel("Sustained External Torque (Nm)")
    ax1.set_ylabel("Median Peak Wheel RPM (4 spanning plants)")
    ax1.set_title("Peak Flywheel Speed vs. Sustained Torque")
    ax1.grid(alpha=0.3)
    ax1.legend(fontsize=8)

    ax2.axvline(1.48, color="brown", linestyle="--", alpha=0.6, label="Physical limit ~1.48 Nm")
    ax2.set_xlabel("Sustained External Torque (Nm)")
    ax2.set_ylabel("Surviving Plants (out of 4)")
    ax2.set_ylim(-0.2, 4.3)
    ax2.set_yticks([0, 1, 2, 3, 4])
    ax2.set_title("Hold + Sudden-Release Survival Envelope")
    ax2.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(OUT_DIR / "recoverability_envelope.png", dpi=160)
    plt.close(fig)

    results = {
        "historical_cross_check": cross,
        "S1_short_push_spanning4": s1_res,
        "S2a_ensemble_255": s2a_res,
        "S2b_load_ladder_spanning4": ladder,
        "S3_parked_steer_080deg_spanning4": s3_res,
        "S4_moving_180Nm_spanning4": {
            "C4_flywheel_only": s4_flywheel_only,
            "C5_coord_steer_moving": s4_steer_coord,
        },
    }
    target = OUT_DIR / "stage2_results.json"
    target.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote {target} ({target.stat().st_size} bytes)")
    print("S2a 0.60Nm summary:")
    for sch, r in s2a_res["hold_0.60Nm_fast"].items():
        print(f"  {sch:26s}: trip={r['trip_count']}/255, rec={r['recovered_count']}/255, blk={r['motion_blocked_s_median']:.2f}s, pk_med={r['peak_rpm_median']:.1f}, held_med={r['held_end_rpm_median']}, rec_s={r['recovery_s_median']}")
    print("S2a 0.95Nm summary:")
    for sch, r in s2a_res["hold_0.95Nm_fast"].items():
        print(f"  {sch:26s}: trip={r['trip_count']}/255, rec={r['recovered_count']}/255, blk={r['motion_blocked_s_median']:.2f}s, pk_med={r['peak_rpm_median']:.1f}, held_med={r['held_end_rpm_median']}, rec_s={r['recovery_s_median']}")
    print("S4 moving 1.80Nm summary:")
    print("  C4 flywheel only:", s4_flywheel_only)
    print("  C5 steer coord  :", s4_steer_coord)


if __name__ == "__main__":
    main()
