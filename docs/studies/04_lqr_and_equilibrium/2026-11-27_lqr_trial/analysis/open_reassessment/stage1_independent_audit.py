"""Stage 1 independent raw-data audit for NuistDynamics reaction-wheel bicycle.

Reads ONLY raw experimental CSV/JSON files (no historical reports or derived NPZ/JSON
outputs) and writes stage1_metrics.json to the same directory.
"""
from __future__ import annotations

import cmath
import glob
import json
import math
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT_DIR = Path(__file__).resolve().parent


def read_csv_raw(path: Path) -> tuple[dict[str, float], list[str], dict[str, int], np.ndarray]:
    cfg: dict[str, float] = {}
    meta: list[str] = []
    hdr: list[str] | None = None
    rows: list[list[float]] = []
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("# cfg "):
                kv = line[6:].strip().split()[0]
                k, v = kv.split("=", 1)
                cfg[k] = float(v)
                meta.append(line.strip())
            elif line.startswith("#"):
                meta.append(line.strip())
            elif hdr is None:
                hdr = line.strip().split(",")
            else:
                parts = line.strip().split(",")
                if len(parts) == len(hdr):
                    rows.append([float(x) for x in parts])
    arr = np.array(rows, dtype=np.float64) if rows else np.empty((0, 0), dtype=np.float64)
    idx = {k: i for i, k in enumerate(hdr or [])}
    return cfg, meta, idx, arr


def read_simple_sidecar(path: Path) -> tuple[dict[str, int], np.ndarray]:
    lines: list[str] = []
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if s and not s.startswith("#"):
                lines.append(s)
    if len(lines) < 2:
        return {}, np.empty((0, 0), dtype=np.float64)
    hdr = lines[0].split(",")
    arr = np.array([[float(x) for x in row.split(",")] for row in lines[1:]], dtype=np.float64)
    return {k: i for i, k in enumerate(hdr)}, arr


def analyze_old_torque_cal() -> dict:
    files = sorted((ROOT / "experiments/2026-10-26_torque/raw").glob("*.csv"))
    runs = []
    ratios = []
    coast_slopes = []
    J_disk_old = 0.006632096
    for p in files:
        _, _, idx, arr = read_csv_raw(p)
        t_s = arr[:, idx["ms"]] * 1e-3
        iq_a = arr[:, idx["iq_ma"]] * 1e-3
        tgt_a = arr[:, idx["target_ma"]] * 1e-3
        w = arr[:, idx["rpm_x10"]] * 0.1 * (math.pi / 30.0)
        i_drv = np.where(np.abs(tgt_a) > 1.0)[0]
        if len(i_drv) <= 100:
            continue
        s0, s1 = i_drv[25], i_drv[-10]
        slope, _ = np.polyfit(t_s[s0:s1] - t_s[s0], w[s0:s1], 1)
        iq_mean = float(np.mean(iq_a[s0:s1]))
        c_idx = np.where((np.arange(len(arr)) > i_drv[-1] + 50) & (np.abs(w) > 3.0))[0]
        c_slope = 0.0
        w_coast = 0.0
        if len(c_idx) > 100:
            c_slope, _ = np.polyfit(t_s[c_idx] - t_s[c_idx[0]], w[c_idx], 1)
            w_coast = float(np.mean(w[c_idx]))
            coast_slopes.append(abs(float(c_slope)))
        alpha_per_a = abs(float(slope) - float(c_slope)) / abs(iq_mean)
        ratios.append(alpha_per_a)
        runs.append(
            {
                "file": p.name,
                "iq_mean_a": round(iq_mean, 4),
                "dw_dt_drive": round(float(slope), 4),
                "dw_dt_coast": round(float(c_slope), 4),
                "w_coast_rad_s": round(w_coast, 2),
                "alpha_per_iq": round(alpha_per_a, 5),
                "kt_disk_only": round(J_disk_old * alpha_per_a, 6),
            }
        )
    return {
        "n_runs": len(runs),
        "j_disk_old": J_disk_old,
        "alpha_per_iq_mean": float(np.mean(ratios)),
        "alpha_per_iq_std": float(np.std(ratios)),
        "coast_decel_abs_mean": float(np.mean(coast_slopes)),
        "coulomb_torque_disk_only_nm": float(J_disk_old * np.mean(coast_slopes)),
        "kt_if_disk_only_mean": float(J_disk_old * np.mean(ratios)),
        "runs": runs,
    }


def analyze_high_current_flywheel() -> dict:
    paths = [
        ROOT / "experiments/2026-11-27_lqr_bridge/20261127_132521_423048_current_controller_new_foc_622631.csv",
        ROOT / "experiments/2026-11-27_lqr_trial/20261127_170214_962846_LQR172_on_impact_a8d7f6.csv",
    ]
    J_disk_new = 0.008352841
    out = {}
    for p in paths:
        _, _, idx, arr = read_csv_raw(p)
        b = arr[arr[:, idx["mode"]] == 2]
        ticks = b[:, idx["tick"]]
        w_rel = b[:, idx["wheel_rpm"]] * (math.pi / 30.0)
        q = b[:, idx["rate_rad_s"]]
        w_abs = w_rel + q
        iq = b[:, idx["iq_ma"]] * 1e-3
        vq = b[:, idx["vq_mv"]] * 1e-3
        span = 5  # +-5 ticks = 20 ms window
        ok = (ticks[2 * span :] - ticks[:-2 * span]) == (2 * span)
        dw_dt = (w_abs[2 * span :] - w_abs[:-2 * span]) / (2 * span * 0.002)
        cs_iq = np.concatenate([[0.0], np.cumsum(iq)])
        cs_vq = np.concatenate([[0.0], np.cumsum(vq)])
        iq_mid = (cs_iq[2 * span + 1 :] - cs_iq[: -2 * span - 1]) / (2 * span + 1)
        vq_mid = (cs_vq[2 * span + 1 :] - cs_vq[: -2 * span - 1]) / (2 * span + 1)
        w_mid = w_rel[span:-span]
        dw_ok = dw_dt[ok]
        iq_ok = iq_mid[ok]
        vq_ok = vq_mid[ok]
        w_ok = w_mid[ok]

        m_spin = np.abs(w_ok) > 3.0
        X = np.column_stack([iq_ok[m_spin], -np.sign(w_ok[m_spin]), -w_ok[m_spin]])
        theta, _, _, _ = np.linalg.lstsq(X, dw_ok[m_spin], rcond=None)
        r2 = 1.0 - float(np.var(dw_ok[m_spin] - X @ theta) / np.var(dw_ok[m_spin]))

        m_hi = m_spin & (np.abs(iq_ok) > 15.0)
        X_hi = np.column_stack([iq_ok[m_hi], -np.sign(w_ok[m_hi]), -w_ok[m_hi]])
        theta_hi, _, _, _ = np.linalg.lstsq(X_hi, dw_ok[m_hi], rcond=None)

        Xv = np.column_stack([iq_ok[m_spin], w_ok[m_spin], np.ones(np.sum(m_spin))])
        th_v, _, _, _ = np.linalg.lstsq(Xv, vq_ok[m_spin], rcond=None)

        out[p.name] = {
            "j_disk_new": J_disk_new,
            "n_spin": int(np.sum(m_spin)),
            "n_high_iq_gt15A": int(np.sum(m_hi)),
            "max_abs_iq_a": float(np.max(np.abs(iq_ok))),
            "kt_over_jw_all": float(theta[0]),
            "tc_over_jw": float(theta[1]),
            "bw_over_jw": float(theta[2]),
            "r2": r2,
            "kt_over_jw_high_iq": float(theta_hi[0]),
            "saturation_drop_pct": float(100.0 * (1.0 - theta_hi[0] / theta[0])),
            "rs_eff_mohm": float(th_v[0] * 1e3),
            "ke_v_per_rad_s": float(th_v[1]),
            "implied_kt_from_ke": float(1.5 * th_v[1]),
        }
    return out


def analyze_harmonic_identification() -> dict:
    files = [
        ("bridge_dyn_p21", ROOT / "experiments/2026-11-27_lqr_bridge/20261127_154048_878505_current_controller_p21_ed1bec.csv"),
        ("bridge_dyn_p22", ROOT / "experiments/2026-11-27_lqr_bridge/20261127_154947_152632_current_controller_p22_345820.csv"),
        ("trial_lqr_p21_abort", ROOT / "experiments/2026-11-27_lqr_trial/20261127_172616_210757_LQR172_on_p21_c3cc64.csv"),
        ("trial_lqr_p21", ROOT / "experiments/2026-11-27_lqr_trial/20261127_173411_088123_LQR172_on_p21_97c854.csv"),
        ("trial_lqr_p22", ROOT / "experiments/2026-11-27_lqr_trial/20261127_175027_912727_LQR172_on_p22_197c88.csv"),
    ]
    per_file = {}
    session_kin = {"bridge": {}, "trial": {}}
    all_high_snr_alpha_iq = []

    for tag, p in files:
        cfg, _, idx, arr = read_csv_raw(p)
        prof = int(np.max(arr[:, idx["ident_profile"]]))
        bin_k = 11 if prof == 21 else 14
        freq = bin_k / 20.0
        omega = 2.0 * math.pi * freq
        itick = arr[:, idx["ident_tick"]]
        iphase = arr[:, idx["ident_phase"]]
        reasons = [int(x) for x in np.unique(arr[:, idx["ident_reason"]])]
        run_ticks = itick[iphase == 3]
        cuts = np.where(np.diff(run_ticks) > 5)[0]
        segs = np.split(run_ticks, cuts + 1) if len(run_ticks) else []
        seg_results = []
        high_snr_blks = []

        for bi, s in enumerate(segs):
            if len(s) < 25000:
                seg_results.append({"block": bi, "truncated": True, "ticks": len(s)})
                continue
            st = int(s[0])
            sub = arr[(iphase == 3) & (itick >= st + 10000) & (itick <= st + 30000)]
            s_int = sub[:-1]
            n = s_int[:, idx["ident_tick"]] - (st + 10000)
            ev = np.exp(-1j * 2.0 * math.pi * (2 * bin_k) * n / 20000.0)

            def ph(col_vals: np.ndarray, full_vals: np.ndarray) -> tuple[complex, complex]:
                jump = full_vals[-1] - full_vals[0]
                x_per = col_vals - jump * (n / 20000.0)
                X = 2.0 * np.mean(x_per * ev)
                return complex(X), complex(1j * omega * X)

            D, _ = ph(s_int[:, idx["applied_nm"]], sub[:, idx["applied_nm"]])
            U, _ = ph(s_int[:, idx["torque_cmd_nm"]], sub[:, idx["torque_cmd_nm"]])
            Iq_cmd, _ = ph(s_int[:, idx["iq_cmd_ma"]] * 1e-3, sub[:, idx["iq_cmd_ma"]] * 1e-3)
            Iq, _ = ph(s_int[:, idx["iq_ma"]] * 1e-3, sub[:, idx["iq_ma"]] * 1e-3)
            Roll, _ = ph(s_int[:, idx["roll_rad"]], sub[:, idx["roll_rad"]])
            Obs_col = "observer_estimate_rad" if "observer_estimate_rad" in idx else "roll_rad"
            Obs, _ = ph(s_int[:, idx[Obs_col]], sub[:, idx[Obs_col]])
            Q, _ = ph(s_int[:, idx["rate_rad_s"]], sub[:, idx["rate_rad_s"]])
            w_full = sub[:, idx["wheel_rpm"]] * (math.pi / 30.0) + sub[:, idx["rate_rad_s"]]
            _, dW = ph(w_full[:-1], w_full)

            Phi_gyro = Q / (1j * omega)
            eul_ratio = Roll / Phi_gyro
            obs_ratio = Obs / Phi_gyro
            iq_track = Iq / Iq_cmd
            a_iq = dW / Iq
            kin = dW / (1j * omega * Q)
            sens = U / D

            res = {
                "block": bi,
                "truncated": False,
                "pts": int(len(sub)),
                "D_mNm": round(abs(D) * 1e3, 3),
                "U_mNm": round(abs(U) * 1e3, 3),
                "Q_deg_s": round(math.degrees(abs(Q)), 5),
                "iq_track_mag": round(abs(iq_track), 5),
                "iq_track_deg": round(math.degrees(cmath.phase(iq_track)), 3),
                "euler_vs_gyro_mag": round(abs(eul_ratio), 5),
                "obs_vs_gyro_mag": round(abs(obs_ratio), 5),
                "obs_vs_gyro_deg": round(math.degrees(cmath.phase(obs_ratio)), 3),
                "dW_over_Iq_real": round(a_iq.real, 5),
                "dW_over_Iq_imag": round(a_iq.imag, 5),
                "kin_W_over_Q_real": round(kin.real, 3),
                "kin_W_over_Q_imag": round(kin.imag, 3),
                "sensitivity_U_over_D_mag": round(abs(sens), 4),
                "sensitivity_U_over_D_deg": round(math.degrees(cmath.phase(sens)), 2),
                "wheel_rpm_min": round(float(np.min(sub[:, idx["wheel_rpm"]])), 2),
                "wheel_rpm_max": round(float(np.max(sub[:, idx["wheel_rpm"]])), 2),
            }
            seg_results.append(res)
            if abs(D) > 0.010:
                all_high_snr_alpha_iq.append(a_iq.real)
                high_snr_blks.append((D, U, Iq, Q, dW))

        diff_summary = None
        if len(high_snr_blks) >= 2:
            # AB differential pair cancels linear background drift and even-order bias
            D1, U1, Iq1, Q1, dW1 = high_snr_blks[0]
            D2, U2, Iq2, Q2, dW2 = high_snr_blks[1]
            dW_d = 0.5 * (dW1 - dW2)
            Iq_d = 0.5 * (Iq1 - Iq2)
            Q_d = 0.5 * (Q1 - Q2)
            U_d = 0.5 * (U1 - U2)
            kin_d = dW_d / (1j * omega * Q_d)
            aiq_d = dW_d / Iq_d
            diff_summary = {
                "dW_over_Iq_real": round(aiq_d.real, 5),
                "dW_over_Iq_imag": round(aiq_d.imag, 5),
                "kin_W_over_Q_real": round(kin_d.real, 3),
                "kin_W_over_Q_imag": round(kin_d.imag, 3),
                "kin_phase_deg": round(math.degrees(cmath.phase(kin_d)), 3),
                "dW_over_U_real": round((dW_d / U_d).real, 4),
            }
            sess = "bridge" if tag.startswith("bridge") else "trial"
            session_kin[sess][freq] = -kin_d.real

        per_file[tag] = {
            "file": p.name,
            "profile": prof,
            "freq_hz": freq,
            "max_ident_tick": int(np.max(itick)),
            "ident_reasons": reasons,
            "segments": seg_results,
            "ab_differential": diff_summary,
        }

    def solve_two_freq(r_055: float, r_070: float, jw_assumed: float = 0.00852) -> dict:
        w1 = 2.0 * math.pi * 0.55
        w2 = 2.0 * math.pi * 0.70
        A = np.array([[r_055 * w1**2, -w1**2], [r_070 * w2**2, -w2**2]])
        aw, ab = np.linalg.solve(A, np.array([1.0, 1.0]))
        g_eff = jw_assumed / float(aw)
        jb_eff = float(ab) * g_eff
        h_eff = g_eff / (15.8 * 9.7949)
        return {
            "r_055": round(r_055, 3),
            "r_070": round(r_070, 3),
            "alpha_w_s2": float(aw),
            "alpha_b_s2": float(ab),
            "unstable_pole_rad_s": float(1.0 / math.sqrt(ab)) if ab > 0 else None,
            "jw_assumed": jw_assumed,
            "g_eff_nm_per_rad": float(g_eff),
            "jb_eff_kg_m2": float(jb_eff),
            "h_eff_m": float(h_eff),
        }

    return {
        "files": per_file,
        "high_snr_dW_over_Iq_mean": float(np.mean(all_high_snr_alpha_iq)),
        "high_snr_dW_over_Iq_std": float(np.std(all_high_snr_alpha_iq)),
        "two_freq_bridge_only": solve_two_freq(session_kin["bridge"][0.55], session_kin["bridge"][0.70]),
        "two_freq_trial_only": solve_two_freq(session_kin["trial"][0.55], session_kin["trial"][0.70]),
        "two_freq_pooled": solve_two_freq(
            0.5 * (session_kin["bridge"][0.55] + session_kin["trial"][0.55]),
            0.5 * (session_kin["bridge"][0.70] + session_kin["trial"][0.70]),
        ),
    }


def analyze_closed_loop_runs() -> dict:
    run_paths = [
        ROOT / "experiments/2026-11-25_momentum_impact/20261125_214451_798747_reserve_shadow_impact_508f00.csv",
        ROOT / "experiments/2026-11-25_momentum_impact/20261125_214832_679453_reserve_on_impact_b0f8ee.csv",
        ROOT / "experiments/2026-11-27_lqr_bridge/20261127_132521_423048_current_controller_new_foc_622631.csv",
        ROOT / "experiments/2026-11-27_lqr_trial/20261127_165044_106997_LQR172_shadow_baseline_caaf98.csv",
        ROOT / "experiments/2026-11-27_lqr_trial/20261127_165339_936402_LQR172_on_baseline_ab4ab8.csv",
        ROOT / "experiments/2026-11-27_lqr_trial/20261127_170214_962846_LQR172_on_impact_a8d7f6.csv",
        ROOT / "experiments/2026-11-19_moving_reference_v3/20261119_125755_988754_V3_20_30_20_b99ef8.csv",
        ROOT / "experiments/2026-11-9_slow_opt/20261109_221038_045369_gyro_STOP_fixed_180s_6ceda7.csv",
        ROOT / "experiments/2026-11-9_slow_opt/20261109_214750_229149_gyro_fixed_warm_180s_c7fa6b.csv",
        ROOT / "experiments/2026-11-9_robustness_RL15/20261109_203431_003836_K106_RL15_graded_impact_75737d.csv",
        ROOT / "experiments/2026-11-18_moving_cycle_check/20261118_224255_510460_A_20_30_20_e5ebac.csv",
        ROOT / "experiments/2026-11-19_periodic_compare/20261120_090643_667555_P1_on_20_30_20_609925.csv",
    ]
    out = {}
    for p in run_paths:
        if not p.exists():
            continue
        cfg, _, idx, arr = read_csv_raw(p)
        qpath = p.with_suffix(".quality.json")
        rpath = p.with_suffix(".run.json")
        qdata = json.loads(qpath.read_text(encoding="utf-8")) if qpath.exists() else {}
        rdata = json.loads(rpath.read_text(encoding="utf-8")) if rpath.exists() else {}
        iseq = arr[:, idx["imu_seq"]]
        fresh = np.diff(iseq) > 0
        same_roll = np.diff(arr[:, idx["roll_rad"]]) == 0
        stale_frac = float(np.sum(fresh & same_roll) / max(1, np.sum(fresh)))
        bal = arr[:, idx["mode"]] == 2
        info: dict = {
            "samples": int(len(arr)),
            "bal_samples": int(np.sum(bal)),
            "faults": [int(x) for x in np.unique(arr[:, idx["faults"]])],
            "quality_complete": qdata.get("complete_without_loss"),
            "sample_tick_gaps": qdata.get("sample_tick_gaps"),
            "mcu_dropped": qdata.get("mcu_dropped"),
            "note": rdata.get("note", ""),
            "stale_euler_on_fresh_imu_frac": round(stale_frac, 4),
            "cfg": {
                k: cfg[k]
                for k in (
                    "reference.trim_deg",
                    "limit.torque_nm",
                    "limit.wheel_rpm",
                    "dynamic.mode",
                    "lqr.mode",
                    "slow.mode",
                    "slow.ki",
                    "slow.limit_deg",
                    "slow.slew_deg_s",
                    "slow.rate_gate_deg_s",
                    "slow.angle_gate_deg",
                    "slow.quiet_ms",
                    "observer.mode",
                    "observer.bias_ki",
                    "momentum.mode",
                )
                if k in cfg
            },
        }
        if np.any(bal):
            b = arr[bal]
            bt = (b[:, idx["tick"]] - arr[0, idx["tick"]]) * 0.002
            roll_d = np.degrees(b[:, idx["roll_rad"]])
            rate_d = np.degrees(b[:, idx["rate_rad_s"]])
            rpm = b[:, idx["wheel_rpm"]]
            u = b[:, idx["torque_cmd_nm"]]
            info["balance"] = {
                "roll_min_deg": round(float(np.min(roll_d)), 4),
                "roll_max_deg": round(float(np.max(roll_d)), 4),
                "rate_std_dps": round(float(np.std(rate_d)), 4),
                "wheel_rpm_min": round(float(np.min(rpm)), 2),
                "wheel_rpm_max": round(float(np.max(rpm)), 2),
                "wheel_rpm_mean": round(float(np.mean(rpm)), 2),
                "wheel_rpm_end": round(float(rpm[-1]), 2),
                "torque_min_nm": round(float(np.min(u)), 4),
                "torque_max_nm": round(float(np.max(u)), 4),
                "torque_clip_ticks": int(np.sum(np.abs(u) >= cfg.get("limit.torque_nm", 1.6) - 1e-4)),
                "vbus_min_v": round(float(np.min(b[:, idx["vbus_mv"]]) * 1e-3), 3),
                "vbus_max_v": round(float(np.max(b[:, idx["vbus_mv"]]) * 1e-3), 3),
            }
            if "slow_applied_rad" in idx:
                sa = np.degrees(b[:, idx["slow_applied_rad"]])
                sf = b[:, idx["slow_flags"]].astype(np.int64)
                info["slow"] = {
                    "min_deg": round(float(np.min(sa)), 5),
                    "max_deg": round(float(np.max(sa)), 5),
                    "end_deg": round(float(sa[-1]), 5),
                    "updating_frac": round(float(np.mean((sf & 4) != 0)), 4),
                    "motion_blocked_frac": round(float(np.mean((sf & 16) != 0)), 4),
                    "settling_frac": round(float(np.mean((sf & 64) != 0)), 4),
                }
            if "observer_flags" in idx:
                of = b[:, idx["observer_flags"]].astype(np.int64)
                info["observer"] = {
                    "est_minus_raw_min_deg": round(float(np.min(np.degrees(b[:, idx["observer_estimate_rad"]] - b[:, idx["roll_rad"]]))), 4),
                    "est_minus_raw_max_deg": round(float(np.max(np.degrees(b[:, idx["observer_estimate_rad"]] - b[:, idx["roll_rad"]]))), 4),
                    "stale_flag_frac": round(float(np.mean((of & 8) != 0)), 4),
                    "held_corr_frac": round(float(np.mean((of & 8192) != 0)), 4),
                    "pred_timeout_frac": round(float(np.mean((of & 4096) != 0)), 4),
                }
            ev = np.where(np.abs(u) > 0.35)[0]
            events = []
            if len(ev):
                clusters = np.split(ev, np.where(np.diff(bt[ev]) > 3.0)[0] + 1)
                for ci, cl in enumerate(clusters):
                    i0, i1 = int(cl[0]), int(cl[-1])
                    post = min(len(b), i1 + 2500)
                    w_pre = float(rpm[max(0, i0 - 250)])
                    seg_u = u[i0:post]
                    seg_r = roll_d[i0:post] - cfg.get("reference.trim_deg", 0.0)
                    seg_w = rpm[i0:post]
                    events.append(
                        {
                            "idx": ci + 1,
                            "t0_s": round(float(bt[i0]), 2),
                            "t1_s": round(float(bt[i1]), 2),
                            "u_peak_nm": round(float(seg_u[np.argmax(np.abs(seg_u))]), 3),
                            "d_roll_peak_deg": round(float(seg_r[np.argmax(np.abs(seg_r))]), 3),
                            "rpm_pre": round(w_pre, 1),
                            "rpm_peak": round(float(seg_w[np.argmax(np.abs(seg_w - w_pre))]), 1),
                            "rpm_plus_5s": round(float(rpm[min(len(b) - 1, i0 + 2500)]), 1),
                        }
                    )
            info["events"] = events
        else:
            roll_d = np.degrees(arr[:, idx["roll_rad"]])
            rate_d = np.degrees(arr[:, idx["rate_rad_s"]])
            info["fixed_imu"] = {
                "roll_min_deg": round(float(np.min(roll_d)), 5),
                "roll_max_deg": round(float(np.max(roll_d)), 5),
                "gyro_mean_dps": round(float(np.mean(rate_d)), 6),
                "gyro_std_dps": round(float(np.std(rate_d)), 6),
            }

        sidecars = {}
        for ext in (".motion.csv", ".slow.csv", ".bias.csv", ".momentum.csv"):
            sp = p.with_suffix(ext)
            if not sp.exists() or sp.stat().st_size < 100:
                continue
            sidx, sarr = read_simple_sidecar(sp)
            if len(sarr) == 0:
                continue
            if ext == ".momentum.csv":
                mf = sarr[:, sidx["flags"]].astype(int)
                sidecars["momentum"] = {
                    "rows": int(len(sarr)),
                    "mean_rpm_min": round(float(np.min(sarr[:, sidx["mean_rpm"]])), 2),
                    "mean_rpm_max": round(float(np.max(sarr[:, sidx["mean_rpm"]])), 2),
                    "max_gain": round(float(np.max(sarr[:, sidx["gain"]])), 4),
                    "pressure_frac": round(float(np.mean((mf & 16) != 0)), 4),
                    "coord_frac": round(float(np.mean((mf & 32) != 0)), 4),
                }
            elif ext == ".bias.csv":
                bf = sarr[:, sidx["flags"]].astype(int)
                sidecars["bias"] = {
                    "rows": int(len(sarr)),
                    "cycle_valid_frac": round(float(np.mean((bf & 4) != 0)), 4),
                    "integrating_frac": round(float(np.mean((bf & 8) != 0)), 4),
                    "resets": int(np.max(sarr[:, sidx["resets"]])),
                }
            elif ext == ".motion.csv":
                ra = sarr[:, sidx["rear_actual_rpm"]]
                rt = sarr[:, sidx["rear_target_rpm"]]
                sidecars["motion"] = {
                    "rows": int(len(sarr)),
                    "rear_target_finite": int(np.sum(np.isfinite(rt))),
                    "rear_actual_min_rpm": round(float(np.nanmin(ra)), 2) if np.any(np.isfinite(ra)) else None,
                    "rear_actual_max_rpm": round(float(np.nanmax(ra)), 2) if np.any(np.isfinite(ra)) else None,
                }
        if sidecars:
            info["sidecars"] = sidecars
        out[p.name] = info
    return out


def main() -> None:
    metrics = {
        "old_torque_cal": analyze_old_torque_cal(),
        "high_current_flywheel": analyze_high_current_flywheel(),
        "harmonic_identification": analyze_harmonic_identification(),
        "closed_loop_runs": analyze_closed_loop_runs(),
    }
    target = OUT_DIR / "stage1_metrics.json"
    target.write_text(json.dumps(metrics, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote {target} ({target.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
