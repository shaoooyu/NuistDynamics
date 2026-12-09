"""Round 2 Open-Ended Reassessment: independent hardware audit, attribution re-check,
time-varying item inertia (dG, dJ), constraint ablations, and reaction-wheel-only alternatives.

Outputs strictly to:
  experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/
No firmware, raw files, or historical results are modified.
"""
from __future__ import annotations

import _ctypes
import ctypes
import hashlib
import importlib.util
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parent

spec = importlib.util.spec_from_file_location(
    "v2_verify", ROOT / "experiments/2026-11-29_equilibrium_v2/analysis/verify.py"
)
v2 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v2)

DT = 0.002
DEG = 180.0 / math.pi
RPM_TO_RAD = math.pi / 30.0
RAD_TO_RPM = 30.0 / math.pi

G_NOM = 59.93549340390091
J_NOM = 3.145597741926155
JW_NOM = 0.0085858655257334
A0 = 0.9624025050933873
KT0 = 4.814332377644679
KQ0 = 1.1485699847787554
KW0 = 0.00014253052374603898


# ---------------------------------------------------------------------------
# Helpers for raw CSV/NPZ parsing
# ---------------------------------------------------------------------------
def read_csv_cols(path: Path, want: list[str]) -> tuple[list[str], dict[str, np.ndarray]]:
    hdr_meta: list[str] = []
    cols: list[str] = []
    skip = 0
    with path.open("r", encoding="utf-8-sig", errors="replace") as f:
        for idx, line in enumerate(f):
            if line.startswith("#"):
                hdr_meta.append(line.strip())
            elif line.startswith("tick,"):
                cols = line.strip().split(",")
                skip = idx + 1
                break
    present = [c for c in want if c in cols]
    arr = np.loadtxt(
        path, delimiter=",", comments="#", skiprows=skip, usecols=[cols.index(c) for c in present], ndmin=2
    )
    return hdr_meta, dict(zip(present, arr.T))


def lp_zero_phase(x: np.ndarray, fc_hz: float) -> np.ndarray:
    a = -math.expm1(-2.0 * math.pi * fc_hz * DT)
    y = np.empty_like(x)
    y[0] = x[0]
    for k in range(1, len(x)):
        y[k] = y[k - 1] + a * (x[k] - y[k - 1])
    z = np.empty_like(y)
    z[-1] = y[-1]
    for k in range(len(y) - 2, -1, -1):
        z[k] = z[k + 1] + a * (y[k] - z[k + 1])
    return z


# ---------------------------------------------------------------------------
# Module A: Hardware config scan, moving-run blackout, saturation re-audit,
# load waveform reconstruction, and Pontryagin release envelope
# ---------------------------------------------------------------------------
def audit_configs_and_moving() -> dict:
    exp_dir = ROOT / "experiments"
    response_dir_exists = (exp_dir / "2026-11-29_lqr_response").exists()
    v14_configs = []
    v13_eq_on_runs = []
    for cfg_path in sorted(exp_dir.rglob("*.config.json")):
        if not any(tag in str(cfg_path) for tag in ("2026-11-29", "2026-11-30", "ground_stop_pi4")):
            continue
        txt = cfg_path.read_text(encoding="utf-8", errors="replace")
        if "response_scale" in txt or "version\": 14" in txt or "\"fields\": 62" in txt:
            v14_configs.append(str(cfg_path.relative_to(ROOT)))

    moving_runs = []
    for folder in ("experiments/ground_stop_pi4", "experiments/2026-11-29_debug"):
        pdir = ROOT / folder
        for csv in sorted(pdir.glob("*.csv")):
            if csv.stat().st_size < 100_000 or any(
                csv.name.endswith(s)
                for s in (".bias.csv", ".equilibrium.csv", ".events.csv", ".momentum.csv", ".motion.csv", ".rear.csv", ".slow.csv")
            ):
                continue
            meta, d = read_csv_cols(
                csv, ["tick", "mode", "faults", "wheel_rpm", "observer_estimate_rad", "lqr_reference_rad", "lqr_flags", "torque_cmd_nm"]
            )
            t = (d["tick"] - d["tick"][0]) * DT
            # equilibrium sidecar flags
            eq_csv = csv.with_suffix(".equilibrium.csv")
            eq_flags = []
            source_held_frac = 0.0
            eq_updating_frac = 0.0
            if eq_csv.exists() and eq_csv.stat().st_size > 200:
                eqa = np.loadtxt(eq_csv, delimiter=",", comments="#", skiprows=1, ndmin=2)
                if eqa.shape[0] > 0:
                    fl = eqa[:, -1].astype(int)
                    eq_flags = sorted(set(int(x) for x in fl))
                    # APP_EQ_SOURCE = 2048, APP_EQ_UPDATING = 16
                    source_held_frac = float(np.mean((fl & 2048) > 0))
                    eq_updating_frac = float(np.mean((fl & 16) > 0))
            mot_csv = csv.with_suffix(".motion.csv")
            rear_peak = 0.0
            if mot_csv.exists() and mot_csv.stat().st_size > 200:
                with mot_csv.open("r", encoding="utf-8", errors="replace") as mf:
                    mcols = [ln.strip().split(",") for ln in mf if not ln.startswith("#")][0]
                ma = np.loadtxt(mot_csv, delimiter=",", comments="#", skiprows=1, ndmin=2)
                if "rear_actual_rpm" in mcols and ma.shape[0] > 0:
                    rear_peak = float(np.max(np.abs(ma[:, mcols.index("rear_actual_rpm")])))
            moving_runs.append(
                {
                    "file": str(csv.relative_to(ROOT)),
                    "duration_s": float(t[-1]),
                    "faults": sorted(set(int(x) for x in d["faults"])),
                    "wheel_rpm_min": float(d["wheel_rpm"].min()),
                    "wheel_rpm_max": float(d["wheel_rpm"].max()),
                    "rear_actual_peak_rpm": rear_peak,
                    "ref_min_deg": float(np.degrees(d["lqr_reference_rad"]).min()),
                    "ref_max_deg": float(np.degrees(d["lqr_reference_rad"]).max()),
                    "eq_source_held_frac": source_held_frac,
                    "eq_updating_frac": eq_updating_frac,
                    "clip_ticks": int(np.sum((d["lqr_flags"].astype(int) & 8) > 0)),
                    "eq_flags_present": eq_flags,
                }
            )
            v13_eq_on_runs.append(csv.name)

    return {
        "response_scale_hardware_dir_exists": response_dir_exists,
        "v14_response_configs_found": v14_configs,
        "moving_pi4_and_debug_runs": moving_runs,
    }


def reaudit_high_current_saturation() -> dict:
    files = [
        ("1127_new_foc", ROOT / "experiments/2026-11-27_lqr_bridge/20261127_132521_423048_current_controller_new_foc_622631.csv"),
        ("1127_LQR_impact", ROOT / "experiments/2026-11-27_lqr_trial/20261127_170214_962846_LQR172_on_impact_a8d7f6.csv"),
        ("1129_hold10", ROOT / "experiments/2026-11-29_equilibrium_v2/20261129_220611_640033_EQ2_W15_hold_ee8633.csv"),
        ("1129_hold20", ROOT / "experiments/2026-11-29_equilibrium_v2_hold20/20261129_223055_120960_EQ2_W15_hold20_b352e3.csv"),
        ("1129_hold60", ROOT / "experiments/2026-11-29_equilibrium_v2_hold60/20261129_225124_973035_EQ2_W15_hold60_693f9c.csv"),
    ]
    rows = []
    span = 5  # +-10 ms centered window
    for name, p in files:
        _, d = read_csv_cols(p, ["tick", "mode", "wheel_rpm", "rate_rad_s", "iq_ma", "torque_cmd_nm"])
        m = d["mode"] == 2
        ticks = d["tick"][m]
        w_rel = d["wheel_rpm"][m] * RPM_TO_RAD
        w_abs = w_rel + d["rate_rad_s"][m]
        iq = d["iq_ma"][m] * 1e-3

        ok = (ticks[2 * span :] - ticks[:-2 * span]) == (2 * span)
        dw = ((w_abs[2 * span :] - w_abs[:-2 * span]) / (2 * span * DT))[ok]
        cs_iq = np.concatenate([[0.0], np.cumsum(iq)])
        iq_mid = ((cs_iq[2 * span + 1 :] - cs_iq[: -2 * span - 1]) / (2 * span + 1))[ok]
        w_mid = w_rel[span:-span][ok]

        sp = np.abs(w_mid) > 3.0
        X_all = np.column_stack([iq_mid[sp], -np.sign(w_mid[sp]), -w_mid[sp]])
        th_all = np.linalg.lstsq(X_all, dw[sp], rcond=None)[0]

        hi = sp & (np.abs(iq_mid) > 15.0)
        lo = sp & (np.abs(iq_mid) >= 3.0) & (np.abs(iq_mid) <= 15.0)
        th_hi_free = np.linalg.lstsq(
            np.column_stack([iq_mid[hi], -np.sign(w_mid[hi]), -w_mid[hi]]), dw[hi], rcond=None
        )[0]
        # Fixed friction from full run (removing iq vs -sign(w) collinearity on high-current subset)
        dw_net = dw - (-np.sign(w_mid) * th_all[1] - w_mid * th_all[2])
        slope_lo = float(np.dot(iq_mid[lo], dw_net[lo]) / np.dot(iq_mid[lo], iq_mid[lo]))
        slope_hi_fixed = float(np.dot(iq_mid[hi], dw_net[hi]) / np.dot(iq_mid[hi], iq_mid[hi]))

        rows.append(
            {
                "run": name,
                "n_spin": int(np.sum(sp)),
                "n_hi_gt15A": int(np.sum(hi)),
                "max_abs_iq_a": float(np.max(np.abs(iq_mid))),
                "stage1_all_slope": float(th_all[0]),
                "stage1_all_tc": float(th_all[1]),
                "stage1_hi_free_slope": float(th_hi_free[0]),
                "stage1_hi_free_tc": float(th_hi_free[1]),
                "stage1_free_drop_pct": float(100.0 * (1.0 - th_hi_free[0] / th_all[0])),
                "fixed_fric_lo_3_15A_slope": slope_lo,
                "fixed_fric_hi_gt15A_slope": slope_hi_fixed,
                "fixed_fric_drop_pct": float(100.0 * (1.0 - slope_hi_fixed / th_all[0])),
            }
        )

    # Direct continuous saturation plateau on hold60 Side 2: t=163.10..163.52s
    _, d60 = read_csv_cols(files[-1][1], ["tick", "mode", "wheel_rpm", "rate_rad_s", "torque_cmd_nm", "iq_ma", "vq_mv", "vbus_mv"])
    t60 = (d60["tick"] - d60["tick"][0]) * DT
    mp = (t60 >= 163.10) & (t60 <= 163.52)
    tp = t60[mp]
    w_abs_p = d60["wheel_rpm"][mp] * RPM_TO_RAD + d60["rate_rad_s"][mp]
    iq_p = d60["iq_ma"][mp] * 1e-3
    slope_w, _ = np.polyfit(tp - tp[0], w_abs_p, 1)
    # Using full-run Coulomb term 2.88 rad/s^2 opposing negative w_rel
    hold60_tc = rows[-1]["stage1_all_tc"]
    plateau = {
        "window_s": [163.10, 163.52],
        "n_samples": int(np.sum(mp)),
        "mean_u_cmd_nm": float(np.mean(d60["torque_cmd_nm"][mp])),
        "mean_iq_a": float(np.mean(iq_p)),
        "std_iq_a": float(np.std(iq_p)),
        "wheel_rpm_start": float(d60["wheel_rpm"][mp][0]),
        "wheel_rpm_end": float(d60["wheel_rpm"][mp][-1]),
        "dw_abs_dt_rad_s2": float(slope_w),
        "raw_accel_per_iq": float(slope_w / np.mean(iq_p)),
        "friction_corrected_accel_per_iq": float((slope_w - hold60_tc) / np.mean(iq_p)),
        "drop_vs_full_run_pct": float(100.0 * (1.0 - ((slope_w - hold60_tc) / np.mean(iq_p)) / rows[-1]["stage1_all_slope"])),
        "mean_vbus_v": float(np.mean(d60["vbus_mv"][mp] * 1e-3)),
        "mean_vq_v": float(np.mean(d60["vq_mv"][mp] * 1e-3)),
    }
    return {"runs": rows, "hold60_saturation_plateau": plateau}


def reconstruct_hold_waveforms() -> dict:
    configs = [
        ("hold10", ROOT / "experiments/2026-11-29_equilibrium_v2/20261129_220611_640033_EQ2_W15_hold_ee8633.csv", [(60.76, 71.57), (92.18, 101.79)]),
        ("hold20", ROOT / "experiments/2026-11-29_equilibrium_v2_hold20/20261129_223055_120960_EQ2_W15_hold20_b352e3.csv", [(51.08, 71.96), (111.36, 132.76)]),
        ("hold60", ROOT / "experiments/2026-11-29_equilibrium_v2_hold60/20261129_225124_973035_EQ2_W15_hold60_693f9c.csv", [(59.48, 122.52), (161.14, 228.92)]),
    ]
    events_out = []
    traces = {}
    for rname, path, evs in configs:
        _, d = read_csv_cols(
            path, ["tick", "mode", "roll_rad", "observer_estimate_rad", "rate_rad_s", "wheel_rpm", "lqr_reference_rad", "torque_cmd_nm"]
        )
        bm = d["mode"] == 2
        t_raw = (d["tick"][bm] - d["tick"][0]) * DT
        dr = np.diff(d["roll_rad"][bm])
        dtk = np.diff(d["tick"][bm])
        freeze_frac = float(np.mean(dr[dtk == 1] == 0.0))
        missing_frac = float(1.0 - len(d["tick"]) / (d["tick"][-1] - d["tick"][0] + 1))

        tg = np.arange(t_raw[0], t_raw[-1], DT)
        th = np.interp(tg, t_raw, d["observer_estimate_rad"][bm])
        q = np.interp(tg, t_raw, d["rate_rad_s"][bm])
        w_abs = np.interp(tg, t_raw, d["wheel_rpm"][bm] * RPM_TO_RAD + d["rate_rad_s"][bm])
        w_rpm = np.interp(tg, t_raw, d["wheel_rpm"][bm])
        u = np.interp(tg, t_raw, d["torque_cmd_nm"][bm])
        th_s = lp_zero_phase(th, 2.5)
        q_dot = np.gradient(lp_zero_phase(q, 2.5), DT)
        w_dot = np.gradient(lp_zero_phase(w_abs, 2.5), DT)

        for ei, (t_on, t_off) in enumerate(evs, 1):
            pre = (tg >= t_on - 8.0) & (tg <= t_on - 2.0)
            th0 = float(np.median(th_s[pre]))
            d_hat = J_NOM * q_dot + JW_NOM * w_dot - G_NOM * (th_s - th0)
            m_load = (tg >= t_on - 0.5) & (tg <= t_on + 5.0)
            m_hold = (tg >= t_off - 8.5) & (tg <= t_off - 0.5)
            m_rel = (tg >= t_off - 0.5) & (tg <= t_off + 5.0)
            d_steady = float(np.median(d_hat[m_hold]))
            d_load_pk = float(d_hat[m_load][np.argmax(np.abs(d_hat[m_load]))])
            dd = np.gradient(d_hat, DT)
            w_load_pk = float(np.max(np.abs(w_rpm[m_load])))
            w_rel_pk = float(np.max(np.abs(w_rpm[(tg >= t_off - 0.2) & (tg <= t_off + 8.0)])))
            events_out.append(
                {
                    "run": rname,
                    "side": ei,
                    "freeze_frac": freeze_frac,
                    "missing_frac": missing_frac,
                    "t_on_s": t_on,
                    "t_off_s": t_off,
                    "d_steady_nom_nm": d_steady,
                    "d_load_peak_nom_nm": d_load_pk,
                    "overshoot_ratio": abs(d_load_pk / d_steady),
                    "max_dd_dt_on_nm_s": float(np.max(np.abs(dd[m_load]))),
                    "max_dd_dt_off_nm_s": float(np.max(np.abs(dd[m_rel]))),
                    "load_peak_rpm": w_load_pk,
                    "release_peak_rpm": w_rel_pk,
                }
            )
            if rname == "hold60":
                mw = (tg >= t_on - 2.0) & (tg <= t_on + 12.0)
                traces[f"side{ei}_load"] = (tg[mw] - t_on, d_hat[mw], w_rpm[mw], u[mw])
                mr = (tg >= t_off - 2.0) & (tg <= t_off + 10.0)
                traces[f"side{ei}_rel"] = (tg[mr] - t_off, d_hat[mr], w_rpm[mr], u[mr])
    return {"events": events_out}, traces


def compute_pontryagin_limits() -> dict:
    # Step-release unstable manifold limit from (theta_0, q=0, wheel_rpm=w0_rpm)
    u_max = 1.60
    w_cap = 3000.0 * RPM_TO_RAD
    rows = []
    for label, m in [("center_p22", v2.NOM), ("low_G", v2.MODELS[np.argmin(v2.MODELS[:, 0])]), ("high_G", v2.MODELS[np.argmax(v2.MODELS[:, 0])])]:
        G, J, Jw = float(m[0]), float(m[1]), float(m[2])
        lam = math.sqrt(G / J)
        for w0_rpm in (0.0, 1000.0, 2000.0, 2500.0):
            w0 = w0_rpm * RPM_TO_RAD
            th_rad = (u_max / G) * (1.0 - math.exp(-lam * Jw * max(0.0, w_cap - w0) / u_max))
            rows.append(
                {
                    "plant": label,
                    "G": G,
                    "J": J,
                    "omega0_rpm": w0_rpm,
                    "theta_step_max_deg": th_rad * DEG,
                    "d_step_max_nom_nm": G * th_rad,
                }
            )
    return {"pontryagin_step_release_bounds": rows}


# ---------------------------------------------------------------------------
# Compiled C-Kernel Benchmark Harness (Modules B, C, D)
# ---------------------------------------------------------------------------
ROUND2_HARNESS_C = r"""
#include "app_balance.h"
#include <math.h>
#include <string.h>

void round2_scenario(
    const double *a0, const double *b0, const double *e0,
    const double *aL, const double *bL, const double *eL,
    const double *cfg, const double *sc, double *out, double *trace)
{
    /* cfg[0..7]: eq.mode, eq.fc, eq.ki, eq.limit_deg, eq.slew_deg_s, eq.res_lim_deg, wheel_scale, resp_scale
     * cfg[8]: 1 to decay ref cleanly in moving-like tests (unused here = 0)
     * sc: [0]=bias_deg, [1]=init_rpm, [2]=d_steady, [3]=ramp_up, [4]=hold_dur, [5]=ramp_dn, [6]=tot_dur,
     *     [7]=sat_drop_gt15A (0.0, 0.014, 0.078) & enable coulomb=0.0235 if >=0 (use sc[7]<0 for pure linear),
     *     [8]=imp1_amp, [9]=imp1_ramp, [10]=imp1_dur,
     *     [11]=use_loaded_plant (0 or 1),
     *     [12]=extra_delay_ticks (0..6),
     *     [13]=imp2_amp, [14]=imp2_delay_s, [15]=imp2_dur
     */
    app_balance_tuning_t c = *app_balance_defaults();
    c.lqr.mode = 2; c.observer.mode = 2; c.filter.mode = 2; c.dynamic.mode = 2;
    c.slow.mode = 2; c.slow.ki = 2.2e-6f; c.slow.limit_rad = 0.003490658504f;
    c.slow.slew_rad_s = 0.000104719755f;
    c.momentum.mode = (cfg[0] == 2.0) ? 1.0f : 2.0f;
    c.equilibrium.mode = (float)cfg[0];
    c.equilibrium.cutoff_hz = (float)cfg[1];
    c.equilibrium.ki = (float)cfg[2];
    c.equilibrium.limit_rad = (float)(cfg[3] * 0.0174532925199433);
    c.equilibrium.slew_rad_s = (float)(cfg[4] * 0.0174532925199433);
    c.equilibrium.residual_limit_rad = (float)(cfg[5] * 0.0174532925199433);
    c.lqr_wheel_scale = (float)cfg[6];
    c.lqr_response_scale = (float)cfg[7];
    app_balance_configure(&c);

    const double dt = 0.002, deg = 57.2957795130823;
    double x[8] = {0}, next[8];
    double u_fifo[16] = {0};
    int delay_ticks = (int)llround(sc[12]);
    if (delay_ticks < 0) delay_ticks = 0;
    if (delay_ticks > 12) delay_ticks = 12;

    double start = 5.0, fall_start = start + sc[3] + sc[4], end = fall_start + sc[5];
    double lastbad = end, held = 0.0;
    unsigned held_n = 0;
    bool clipped = false;
    double max_ref_lag = 0.0;
    memset(out, 0, 16 * sizeof(double));
    out[8] = -1.0; /* trip_s */

    x[2] = x[7] = sc[1] * 0.10471975511966;
    const unsigned steps = (unsigned)llround(sc[6] / dt);
    for (unsigned k = 0; k < steps; ++k) {
        double t = k * dt;
        double rpm = (x[2] - x[1]) / 0.10471975511966;
        app_balance_input_t in = {
            .roll_rad = (float)(x[0] + sc[0] / deg),
            .roll_rate_rad_s = (float)x[1],
            .reaction_wheel_speed_rad_s = (float)x[7],
            .previous_final_clipped = clipped
        };
        double u = app_balance_update(&in, 2U);
        clipped = fabs(u) >= 1.599999;

        out[0] = fmax(out[0], fabs(rpm));
        out[1] = fmax(out[1], fabs(x[0]) * deg);
        out[2] += dt * (clipped ? 1.0 : 0.0);
        out[9] += dt * ((app_balance_debug.equilibrium.flags & APP_EQ_TORQUE_GUARD) != 0);
        out[10] += dt * ((app_balance_debug.equilibrium.flags & APP_EQ_MOTION) != 0);
        out[11] = fmax(out[11], fabs(app_balance_debug.slow_next_rad) * deg);
        out[15] += dt * ((app_balance_debug.equilibrium.flags & APP_EQ_RESERVE) != 0);
        if (t >= fall_start && t <= end + 2.0) {
            double lag = fabs((app_balance_debug.equilibrium.beta_rad - app_balance_debug.slow_applied_rad) * deg);
            if (lag > max_ref_lag) max_ref_lag = lag;
        }
        if (!isfinite(u) || fabs(rpm) >= 3000.0 || fabs(x[0]) * deg >= 15.0) {
            out[8] = t;
            break;
        }
        if (t >= fall_start - fmin(3.0, sc[4]) && t < fall_start) {
            held += rpm; ++held_n;
        }
        if (t >= end && (fabs(rpm) > 100.0 || fabs(x[0]) * deg > 0.05 || fabs(x[5]) * deg > 0.3)) {
            lastbad = t;
        }
        if (trace && k % 10 == 0) {
            double *r = trace + (k / 10) * 8;
            r[0] = t; r[1] = x[0] * deg; r[2] = rpm; r[3] = u;
            r[4] = app_balance_debug.slow_applied_rad * deg;
            r[5] = app_balance_debug.equilibrium.beta_rad * deg;
            r[6] = app_balance_debug.equilibrium.residual_rad * deg;
            r[7] = (double)app_balance_debug.equilibrium.flags;
        }

        double wave = fmax(0.0, fmin(1.0, fmin((t - start) / fmax(1e-6, sc[3]), (end - t) / fmax(1e-6, sc[5]))));
        double imp1 = 0.0;
        if (sc[10] > 0.0) {
            imp1 = fmax(0.0, fmin(1.0, fmin((t - start) / fmax(0.002, sc[9]), (start + sc[10] - t) / fmax(0.002, sc[9]))));
        }
        double imp2 = 0.0;
        if (sc[15] > 0.0) {
            double s2 = start + sc[14];
            imp2 = fmax(0.0, fmin(1.0, fmin((t - s2) / fmax(0.002, sc[9]), (s2 + sc[15] - t) / fmax(0.002, sc[9]))));
        }
        double d_ext = sc[2] * wave + sc[8] * imp1 + sc[13] * imp2;

        /* Queue command through transport delay FIFO */
        double u_app = (delay_ticks == 0) ? u : u_fifo[0];
        if (delay_ticks > 0) {
            for (int d = 0; d < delay_ticks - 1; ++d) u_fifo[d] = u_fifo[d + 1];
            u_fifo[delay_ticks - 1] = u;
        }

        double ue = u_app;
        if (sc[7] >= 0.0) {
            double iq = u_app / 0.032, ai = fabs(iq);
            double drop = sc[7];
            ue = copysign(0.032 * (ai <= 15.0 ? ai : 15.0 + (1.0 - drop) * (ai - 15.0)), iq) - 0.0235 * tanh((x[2] - x[1]) / 0.5);
        }

        const bool is_loaded = (sc[11] > 0.5) && (t >= start) && (t <= end);
        const double *a = is_loaded ? aL : a0;
        const double *b = is_loaded ? bL : b0;
        const double *e = is_loaded ? eL : e0;

        for (unsigned i = 0; i < 8; ++i) {
            next[i] = b[i] * ue + e[i] * d_ext;
            for (unsigned j = 0; j < 8; ++j) next[i] += a[i * 8 + j] * x[j];
        }
        memcpy(x, next, sizeof(x));
        x[6] = u;
    }
    out[3] = held_n ? fabs(held / held_n) : NAN;
    out[5] = (out[8] < 0.0 && lastbad <= sc[6] - 5.0) ? fmax(0.0, lastbad - end) : NAN;
    out[6] = x[0] * deg;
    out[7] = (x[2] - x[1]) / 0.10471975511966;
    out[14] = max_ref_lag;
}
"""


def build_variant(tmp: Path, name: str, patch_fn=None):
    src = (ROOT / "User/app_balance.c").read_text(encoding="utf-8")
    if patch_fn is not None:
        src = patch_fn(src)
    c_path = tmp / f"bal_{name}.c"
    c_path.write_text(src, encoding="utf-8")
    hp = tmp / "round2_harness.c"
    if not hp.exists():
        hp.write_text(ROUND2_HARNESS_C, encoding="utf-8")
    dll = tmp / f"kern_{name}.dll"
    subprocess.run(
        [
            "gcc", "-O2", "-std=c11", "-Wall", "-Wextra",
            f"-I{ROOT / 'User'}", "-shared",
            str(hp), str(c_path), str(ROOT / "User/app_observer.c"), str(ROOT / "User/pid.c"),
            "-lm", "-o", str(dll),
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(dll))
    fn = lib.round2_scenario
    ptr = ctypes.POINTER(ctypes.c_double)
    fn.argtypes = [ptr] * 10
    fn.restype = None
    return lib, fn


def patch_no_reserve(src: str) -> str:
    return src.replace(
        "float upper=fminf(cap,APP_EQUILIBRIUM_JW_MIN*fmaxf(0,wcap-wrel)/APP_EQUILIBRIUM_RESERVE_HORIZON_S);\n    float lower=-fminf(cap,APP_EQUILIBRIUM_JW_MIN*fmaxf(0,wcap+wrel)/APP_EQUILIBRIUM_RESERVE_HORIZON_S);",
        "float upper=cap;\n    float lower=-cap;",
    )


def patch_no_torque_guard(src: str) -> str:
    return src.replace("float guarded=fmaxf(min_step,fminf(max_step,step));", "float guarded=step;")


def patch_inward_unwind(src: str) -> str:
    target = "float guarded=fmaxf(min_step,fminf(max_step,step));"
    rep = (
        "bool inward_unwind=(fabsf(eq_candidate+step)<fabsf(eq_candidate)) && (eq_candidate*wrel>0) && "
        "(fabsf(e->beta_rad-c->upright_rad)<fabsf(eq_candidate));\n"
        "    float guarded=inward_unwind ? step : fmaxf(min_step,fminf(max_step,step));"
    )
    assert src.count(target) == 1
    return src.replace(target, rep, 1)


def patch_sched150(src: str, with_unwind: bool = False) -> str:
    # Smooth C1 Hermite schedule: s=1.0 inside quiet |theta-ref|<=0.06 deg & |qf|<=0.35 deg/s, ramping to s=1.5 during transient
    src = src.replace(
        "static float eq_theta, eq_rate,",
        "static float sched_s_eff = 1.0f;\nstatic float eq_theta, eq_rate,",
        1,
    )
    src = src.replace(
        "float angle_gain=APP_LQR_ANGLE*c->lqr_response_scale;",
        "float angle_gain=APP_LQR_ANGLE*sched_s_eff;",
        1,
    )
    target = "        app_lqr_coefficients_t gains=app_balance_lqr_coefficients(c);"
    rep = """        float err_abs=fabsf(input->roll_rad-clamp_symmetric(c->upright_rad+applied_slow,c->roll_reference_limit_rad));
        float act_sched=fmaxf(err_abs/(0.12f*0.0174532925f), fabsf(filtered)/(0.70f*0.0174532925f));
        float xs_sched=fmaxf(0.0f, fminf(1.0f, (act_sched-0.5f)));
        float s_sched=1.0f + 0.5f*(xs_sched*xs_sched*(3.0f-2.0f*xs_sched));
        sched_s_eff=s_sched;
        app_lqr_coefficients_t gains=(app_lqr_coefficients_t){
            .memory=1.0f-s_sched*(1.0f-APP_LQR_MEMORY),
            .angle=APP_LQR_ANGLE*s_sched,
            .rate=APP_LQR_RATE*s_sched,
            .wheel=(APP_LQR_WHEEL*s_sched)*c->lqr_wheel_scale};"""
    assert src.count(target) == 1
    out = src.replace(target, rep, 1)
    if with_unwind:
        out = patch_inward_unwind(out)
    return out


def patch_dob_lead(src: str) -> str:
    # Band-limited 1.6 Hz 2nd-order LP estimates uncompensated transient load relative to applied_slow
    helper = """static float dl_th1, dl_th2, dl_q1, dl_q2, dl_w1, dl_w2;
static bool dl_init;
"""
    src = src.replace("static float eq_theta, eq_rate,", helper + "static float eq_theta, eq_rate,", 1)
    src = src.replace("eq_initialized=false;", "eq_initialized=false; dl_init=false;", 1)
    target = "        l->raw_nm=gains.memory*lqr_previous + gains.angle*(input->roll_rad-l->reference_rad)\n            + gains.rate*filtered + gains.wheel*wheel_speed;"
    rep = """        float a_dl=-expm1f(-2.0f*3.14159265359f*1.6f*dt_s);
        if (!dl_init) { dl_th1=dl_th2=input->roll_rad; dl_q1=dl_q2=input->roll_rate_rad_s; dl_w1=dl_w2=wheel_speed; dl_init=true; }
        dl_th1+=a_dl*(input->roll_rad-dl_th1); dl_th2+=a_dl*(dl_th1-dl_th2);
        float dq1_dl=a_dl*(input->roll_rate_rad_s-dl_q1); dl_q1+=dq1_dl;
        float dq2_dl=a_dl*(dl_q1-dl_q2); dl_q2+=dq2_dl;
        float dw1_dl=a_dl*(wheel_speed-dl_w1); dl_w1+=dw1_dl;
        float dw2_dl=a_dl*(dl_w1-dl_w2); dl_w2+=dw2_dl;
        float beta_fast=dl_th2 - APP_EQUILIBRIUM_J_OVER_G*(dq2_dl/dt_s) - APP_EQUILIBRIUM_JW_OVER_G*(dw2_dl/dt_s);
        float d_uncomp=-59.9354934f*(beta_fast - l->reference_rad);
        l->raw_nm=gains.memory*lqr_previous + gains.angle*(input->roll_rad-l->reference_rad)
            + gains.rate*filtered + gains.wheel*wheel_speed + (1.0f-APP_LQR_MEMORY)*(0.65f*d_uncomp);"""
    assert src.count(target) == 1
    return src.replace(target, rep, 1)


def run_batch(fn, plant_pairs, cfg_vec, sc_vec):
    ptr = ctypes.POINTER(ctypes.c_double)
    cfg_arr = np.array(cfg_vec, dtype=float)
    sc_arr = np.array(sc_vec, dtype=float)
    trips = 0
    recs = 0
    peaks = []
    angs = []
    clips = []
    guards = []
    reserves = []
    ref_lags = []
    for (p0, pL) in plant_pairs:
        out = np.zeros(16, dtype=float)
        args = [*p0, *pL, cfg_arr, sc_arr, out]
        fn(*[a.ctypes.data_as(ptr) for a in args], None)
        if out[8] >= 0:
            trips += 1
        else:
            peaks.append(float(out[0]))
            angs.append(float(out[1]))
        if np.isfinite(out[5]):
            recs += 1
        clips.append(float(out[2]))
        guards.append(float(out[9]))
        reserves.append(float(out[15]))
        ref_lags.append(float(out[14]))
    return {
        "n": len(plant_pairs),
        "trips": trips,
        "recoveries": recs,
        "surv_peak_rpm_median": float(np.median(peaks)) if peaks else None,
        "surv_peak_ang_median": float(np.median(angs)) if angs else None,
        "clip_s_median": float(np.median(clips)),
        "clip_s_max": float(np.max(clips)),
        "guard_s_max": float(np.max(guards)),
        "reserve_s_max": float(np.max(reserves)),
        "ref_lag_max_deg": float(np.max(ref_lags)),
    }


def eval_noise_sensitivity() -> dict:
    # Fixed measured trajectories (on_baseline 30..150s and hold60 35..55s) + stochastic closed-loop check
    out = {"open_loop_fixed_trajectory": {}, "closed_loop_stochastic_idle": {}}
    for label, npz_rel, lo, hi in [
        ("on_baseline_30_150s", "experiments/2026-11-29_equilibrium_v2/analysis/first_hardware/on_baseline_arrays.npz", 30.0, 150.0),
        ("hold60_preload_35_55s", "experiments/2026-11-29_equilibrium_v2_hold60/analysis/main.npz", 35.0, 55.0),
    ]:
        d = np.load(ROOT / npz_rel)
        tr = (d["tick"] - d["tick"][0]) * DT
        tg = np.arange(tr[0], tr[-1], DT)
        obs = np.interp(tg, tr, d["observer_estimate_rad"])
        ref = np.interp(tg, tr, d["lqr_reference_rad"])
        qraw = np.interp(tg, tr, d["rate_rad_s"])
        qf = np.interp(tg, tr, d["rate_filtered_rad_s"])
        wm = np.interp(tg, tr, d["lqr_wheel_rad_s"])
        idx = np.flatnonzero((tg >= lo - 1.0) & (tg < hi))
        msk = tg[idx] >= lo
        err = obs[idx] - ref[idx]
        qi = qf[idx]
        qri = qraw[idx]
        thi = obs[idx]
        refi = ref[idx]
        wi = wm[idx]
        fv_all = KT0 * err + KQ0 * qi + (KW0 * 1.5) * wi
        a_dl = -math.expm1(-2.0 * math.pi * 1.6 * DT)
        rows = {}
        for md in ("M0_base", "M1_resp125", "M2_resp150", "S1_sched150", "S2_dob_lead"):
            u = float(np.interp(tg[idx[0]], tr, d["lqr_previous_nm"]))
            dl_th1 = dl_th2 = thi[0]
            dl_q1 = dl_q2 = qri[0]
            dl_w1 = dl_w2 = wi[0]
            arr = []
            for k, fv in enumerate(fv_all):
                if md == "M0_base":
                    raw = A0 * u + fv
                elif md == "M1_resp125":
                    raw = (1.0 - 1.25 * (1.0 - A0)) * u + 1.25 * fv
                elif md == "M2_resp150":
                    raw = (1.0 - 1.50 * (1.0 - A0)) * u + 1.50 * fv
                elif md == "S1_sched150":
                    act = max(abs(err[k]) * DEG / 0.12, abs(qi[k]) * DEG / 0.70)
                    xs = min(1.0, max(0.0, act - 0.5))
                    s = 1.0 + 0.5 * (xs * xs * (3.0 - 2.0 * xs))
                    raw = (1.0 - s * (1.0 - A0)) * u + s * fv
                elif md == "S2_dob_lead":
                    dl_th1 += a_dl * (thi[k] - dl_th1)
                    dl_th2 += a_dl * (dl_th1 - dl_th2)
                    dq1 = a_dl * (qri[k] - dl_q1)
                    dl_q1 += dq1
                    dq2 = a_dl * (dl_q1 - dl_q2)
                    dl_q2 += dq2
                    dw1 = a_dl * (wi[k] - dl_w1)
                    dl_w1 += dw1
                    dw2 = a_dl * (dl_w1 - dl_w2)
                    dl_w2 += dw2
                    bf = dl_th2 - 0.052483054085 * (dq2 / DT) - 0.000143251770164 * (dw2 / DT)
                    du = -G_NOM * (bf - refi[k])
                    raw = A0 * u + fv + (1.0 - A0) * (0.65 * du)
                u = float(np.clip(raw, -1.6, 1.6))
                arr.append(u)
            ua = np.array(arr)[msk]
            sp = np.fft.rfft(ua - ua.mean())
            fr = np.fft.rfftfreq(len(ua), DT)
            ps = np.abs(sp) ** 2 / len(ua) ** 2
            ps[1:-1] *= 2
            rows[md] = {
                "total_rms_nm": float(np.sqrt(np.mean(ua ** 2))),
                "hf8_rms_nm": float(np.sqrt(np.sum(ps[fr >= 8.0]))),
                "hf20_rms_nm": float(np.sqrt(np.sum(ps[fr >= 20.0]))),
            }
        out["open_loop_fixed_trajectory"][label] = rows

    # Closed-loop stochastic sensor simulation (0.081 deg/s gyro noise + 0.025 deg CH040 Euler deadband + 0.1 rpm encoder)
    A_c, B_c, _ = v2.plant(v2.NOM)
    tan8 = math.tan(math.pi * 8.0 * DT)
    fb8, fa8 = tan8 / (1.0 + tan8), (1.0 - tan8) / (1.0 + tan8)
    a_obs = 1.0 - math.exp(-2.0 * math.pi * 0.6 * DT)
    a_dl = -math.expm1(-2.0 * math.pi * 1.6 * DT)
    for dly in (0, 2):  # 0 ms and +4 ms
        dkey = f"delay_{dly*2}ms"
        out["closed_loop_stochastic_idle"][dkey] = {}
        for md in ("M0_base", "M1_resp125", "M2_resp150", "S1_sched150", "S2_dob_lead"):
            rng = np.random.default_rng(20261130)
            x = np.zeros(8)
            u_prev = 0.0
            qf = 0.0
            q_prev = 0.0
            raw_hold = 0.0
            obs_est = 0.0
            dl_th1 = dl_th2 = dl_q1 = dl_q2 = dl_w1 = dl_w2 = 0.0
            u_fifo = [0.0] * (dly + 1)
            uh = []
            rpms = []
            for k in range(10_000):  # 20 s
                qm = x[1] + rng.normal(0.0, 0.081 / DEG)
                if abs(x[0] - raw_hold) * DEG >= 0.025:
                    raw_hold = round(x[0] * DEG / 0.005) * 0.005 / DEG
                    upd = True
                else:
                    upd = False
                pred = obs_est + qm * DT
                obs_est = pred + (a_obs * np.clip(raw_hold - pred, -0.5 / DEG, 0.5 / DEG) if upd else 0.0)
                qf = fb8 * (qm + q_prev) + fa8 * qf if k > 0 else qm
                q_prev = qm
                wrel_m = round((x[7] * RAD_TO_RPM) / 0.1) * 0.1 * RPM_TO_RAD
                wm = wrel_m + qm
                fv = KT0 * obs_est + KQ0 * qf + (KW0 * 1.5) * wm
                if md == "M0_base":
                    raw = A0 * u_prev + fv
                elif md == "M1_resp125":
                    raw = (1.0 - 1.25 * (1.0 - A0)) * u_prev + 1.25 * fv
                elif md == "M2_resp150":
                    raw = (1.0 - 1.50 * (1.0 - A0)) * u_prev + 1.50 * fv
                elif md == "S1_sched150":
                    act = max(abs(obs_est) * DEG / 0.12, abs(qf) * DEG / 0.70)
                    xs = min(1.0, max(0.0, act - 0.5))
                    s = 1.0 + 0.5 * (xs * xs * (3.0 - 2.0 * xs))
                    raw = (1.0 - s * (1.0 - A0)) * u_prev + s * fv
                elif md == "S2_dob_lead":
                    dl_th1 += a_dl * (obs_est - dl_th1)
                    dl_th2 += a_dl * (dl_th1 - dl_th2)
                    dq1 = a_dl * (qm - dl_q1)
                    dl_q1 += dq1
                    dq2 = a_dl * (dl_q1 - dl_q2)
                    dl_q2 += dq2
                    dw1 = a_dl * (wm - dl_w1)
                    dl_w1 += dw1
                    dw2 = a_dl * (dl_w1 - dl_w2)
                    dl_w2 += dw2
                    bf = dl_th2 - 0.052483054085 * (dq2 / DT) - 0.000143251770164 * (dw2 / DT)
                    raw = A0 * u_prev + fv + (1.0 - A0) * (0.65 * (-G_NOM * bf))
                u = float(np.clip(raw, -1.6, 1.6))
                u_prev = u
                u_fifo.append(u)
                u_app = u_fifo.pop(0)
                x = A_c @ x + B_c * u_app
                if k >= 2500:
                    uh.append(u)
                    rpms.append((x[2] - x[1]) * RAD_TO_RPM)
            ua = np.array(uh)
            sp = np.fft.rfft(ua - ua.mean())
            fr = np.fft.rfftfreq(len(ua), DT)
            ps = np.abs(sp) ** 2 / len(ua) ** 2
            ps[1:-1] *= 2
            out["closed_loop_stochastic_idle"][dkey][md] = {
                "u_rms_nm": float(np.sqrt(np.mean(ua ** 2))),
                "u_hf8_rms_nm": float(np.sqrt(np.sum(ps[fr >= 8.0]))),
                "u_peak_nm": float(np.max(np.abs(ua))),
                "rpm_std": float(np.std(rpms)),
            }
    return out


# ---------------------------------------------------------------------------
# Plotting
# ---------------------------------------------------------------------------
def make_figures(sat_data: dict, wave_traces: dict, results: dict) -> None:
    plt.rcParams["axes.unicode_minus"] = False

    # Fig 1: Real Hold60 waveforms + Magnetic saturation re-audit
    fig, axes = plt.subplots(2, 2, figsize=(12.0, 7.8), layout="constrained")
    ax1, ax2, ax3, ax4 = axes.ravel()
    for ei, col, lbl in [(1, "#1f77b4", "Side 1 (+load, smooth/step 1.21x)"), (2, "#d62728", "Side 2 (-load, peak 1.61x & 50A clip)")]:
        tr_l = wave_traces[f"side{ei}_load"]
        sgn = 1.0 if ei == 1 else -1.0
        ax1.plot(tr_l[0], sgn * tr_l[1], color=col, lw=1.6, label=lbl)
        ax2.plot(tr_l[0], np.abs(tr_l[2]), color=col, lw=1.6, label=lbl)
    ax1.axhline(0.495, color="#555555", ls="--", lw=1.0, label="Steady magnitude ~0.495 Nm")
    ax1.set_title("A) Hold60 Loading Transient: Asymmetric Contact Impulse |d_hat(t)|")
    ax1.set_xlabel("Time from first contact (s)"); ax1.set_ylabel("|d_hat| (nominal Nm)")
    ax1.set_xlim(-1.0, 10.0); ax1.grid(alpha=0.25); ax1.legend(fontsize=8)
    ax2.axhline(1200, color="k", ls=":", lw=1.0, label="1200 rpm operator cap")
    ax2.set_title("B) Hold60 Flywheel Speed |RPM| During Load Placement")
    ax2.set_xlabel("Time from first contact (s)"); ax2.set_ylabel("|Wheel Speed| (rpm)")
    ax2.set_xlim(-1.0, 10.0); ax2.grid(alpha=0.25); ax2.legend(fontsize=8)

    # Panel C: Re-audit of high-current Kt/Jw across 5 hardware runs
    runs = sat_data["runs"]
    xidx = np.arange(len(runs))
    wbar = 0.28
    ax3.bar(xidx - wbar, [r["stage1_all_slope"] for r in runs], width=wbar, color="#4c72b0", label="Full-run slope (3..50 A)")
    ax3.bar(xidx, [r["stage1_hi_free_slope"] for r in runs], width=wbar, color="#dd8452", label="Stage-1 free 3-param (>15 A, collinear)")
    ax3.bar(xidx + wbar, [r["fixed_fric_hi_gt15A_slope"] for r in runs], width=wbar, color="#55a868", label="Fixed-friction >15 A slope")
    plat = sat_data["hold60_saturation_plateau"]
    ax3.axhline(plat["friction_corrected_accel_per_iq"], color="#c44e52", ls="--", lw=1.4, label=f"Hold60 50A 0.42s plateau = {plat['friction_corrected_accel_per_iq']:.3f}")
    ax3.set_xticks(xidx, [r["run"] for r in runs], rotation=18, fontsize=8)
    ax3.set_ylim(3.0, 4.0)
    ax3.set_title("C) Actuator Slope dW_abs/Iq Re-Audit Across 5 Runs & 50A Plateau")
    ax3.set_ylabel("rad / (s^2 * A)"); ax3.grid(alpha=0.25, axis="y"); ax3.legend(fontsize=7.5)

    # Panel D: Pontryagin step-release ceiling vs LQR172 actual failure boundary
    p_rows = [r for r in results["pontryagin"]["pontryagin_step_release_bounds"] if r["plant"] == "center_p22"]
    ax4.plot([r["omega0_rpm"] for r in p_rows], [r["d_step_max_nom_nm"] for r in p_rows], "o-", color="#1f77b4", lw=2.0, label="Pontryagin theoretical step-release (center)")
    ax4.axhline(0.80, color="#d62728", ls="--", lw=1.6, label="LQR172+eq_v2 C-kernel ~0.80 Nm failure border")
    ax4.set_title("D) Theoretical Step-Release Bound vs LQR172 Failure Border")
    ax4.set_xlabel("Pre-release wheel speed |omega_0| (rpm)"); ax4.set_ylabel("Max step-release load (nominal Nm)")
    ax4.set_ylim(0.5, 1.8); ax4.grid(alpha=0.25); ax4.legend(fontsize=8)
    fig.savefig(OUT / "fig1_real_load_and_saturation_reaudit.png", dpi=150)
    plt.close(fig)

    # Fig 2: Item Mass+Inertia (dG, dJ), Delay Sensitivity, Noise Tradeoff
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.3), layout="constrained")
    ax1, ax2, ax3 = axes
    item_cfgs = ["pure_ext_force", "item_0.5kg", "item_1.2kg", "item_2.5kg"]
    xi = np.arange(len(item_cfgs))
    b_res = results["module_b_item_inertia"]
    for md, col, lbl in [("M0_base", "#1f77b4", "resp=1.0 (baseline)"), ("M1_resp125", "#ff7f0e", "resp=1.25"), ("M2_resp150", "#2ca02c", "resp=1.50"), ("S1_sched150", "#9467bd", "S1: quiet-scheduled 1.5"), ("S2_dob_lead", "#d62728", "S2: 1.6Hz DOB lead")]:
        ax1.plot(xi, [b_res["hesitant048"][ic][md]["trips"] for ic in item_cfgs], "o-", color=col, lw=1.8, label=lbl)
    ax1.set_xticks(xi, ["0 kg\n(fixed)", "0.5 kg\nz=0.25m", "1.2 kg\nz=0.40m", "2.5 kg\nz=0.50m"], fontsize=8.5)
    ax1.set_title("A) Hesitant Placement + Item Inertia (255 models)")
    ax1.set_ylabel("Trips out of 255"); ax1.grid(alpha=0.25); ax1.legend(fontsize=7.5)

    delays = [0, 2, 4, 6, 8]
    d_res = results["module_d_robustness"]["delay_contact048_fixed"]
    for md, col, lbl in [("M0_base", "#1f77b4", "resp=1.0"), ("M1_resp125", "#ff7f0e", "resp=1.25"), ("M2_resp150", "#2ca02c", "resp=1.50"), ("S1_sched150", "#9467bd", "S1: sched 1.5"), ("S2_dob_lead", "#d62728", "S2: DOB lead")]:
        ax2.plot(delays, [d_res[str(d)][md]["trips"] for d in delays], "s-", color=col, lw=1.8, label=lbl)
    ax2.set_title("B) Loop Transport Delay vs contact048 Trips")
    ax2.set_xlabel("Added loop delay (ms)"); ax2.set_ylabel("Trips out of 255"); ax2.grid(alpha=0.25); ax2.legend(fontsize=7.5)

    # Panel C: Pareto scatter: High-freq noise (>=8 Hz RMS in hold60 preload) vs contact048 surviving peak RPM (+4 ms delay)
    n_hold = results["module_d_robustness"]["noise"]["open_loop_fixed_trajectory"]["hold60_preload_35_55s"]
    for md, col, mk, lbl in [("M0_base", "#1f77b4", "o", "resp=1.0"), ("M1_resp125", "#ff7f0e", "^", "resp=1.25"), ("M2_resp150", "#2ca02c", "s", "resp=1.50"), ("S1_sched150", "#9467bd", "D", "S1: sched 1.5"), ("S2_dob_lead", "#d62728", "*", "S2: DOB lead")]:
        hf = n_hold[md]["hf8_rms_nm"] * 1000.0
        pk = d_res["4"][md]["surv_peak_rpm_median"]
        trp = d_res["4"][md]["trips"]
        ax3.scatter(hf, pk, color=col, marker=mk, s=95, label=f"{lbl} ({trp}/255 fail)")
    ax3.set_title("C) Noise Cost vs Contact Peak (+4 ms delay)")
    ax3.set_xlabel(">=8 Hz torque RMS on quiet preload (mNm)"); ax3.set_ylabel("contact048 peak RPM median (rpm)")
    ax3.grid(alpha=0.25); ax3.legend(fontsize=7.5)
    fig.savefig(OUT / "fig2_item_inertia_delay_noise_robustness.png", dpi=150)
    plt.close(fig)

    # Fig 3: Reference Constraints Counterfactuals + Moving Reference Blackout
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.4), layout="constrained")
    ax1, ax2 = axes
    c_res = results["module_c_constraints"]
    sc_names = ["hold060", "hold080", "contact048", "preload_2150_hold060", "lowG_hold060"]
    x_c = np.arange(len(sc_names))
    w = 0.24
    ax1.bar(x_c - w, [c_res[s]["prod_v2"]["trips"] for s in sc_names], width=w, color="#1f77b4", label="prod_v2 (all guards ON)")
    ax1.bar(x_c, [c_res[s]["no_torque_guard"]["trips"] for s in sc_names], width=w, color="#dd8452", label="no_torque_guard")
    ax1.bar(x_c + w, [c_res[s]["inward_unwind"]["trips"] for s in sc_names], width=w, color="#55a868", label="inward_unwind_exempt")
    ax1.set_xticks(x_c, ["hold060\n(255)", "hold080\n(255)", "contact048\n(255)", "preload2150\n+0.60(255)", "lowG<34\n+0.60(26)"], fontsize=8)
    ax1.set_title("A) Reference Constraint Counterfactual Trips Across Regimes")
    ax1.set_ylabel("Trips"); ax1.grid(alpha=0.25, axis="y"); ax1.legend(fontsize=8)

    # Panel B: Plot wheel RPM during ground_fwd160_brake_trial (showing APP_EQ_SOURCE freeze drift!)
    p_dbg = ROOT / "experiments/2026-11-29_debug/20261129_230924_329988_ground_fwd160_brake_trial_a06f4f.csv"
    if p_dbg.exists():
        _, dm = read_csv_cols(p_dbg, ["tick", "wheel_rpm", "lqr_reference_rad", "observer_estimate_rad"])
        tm = (dm["tick"] - dm["tick"][0]) * DT
        ax2.plot(tm, dm["wheel_rpm"], color="#d62728", lw=1.3, label="Wheel speed (rpm)")
        ax2b = ax2.twinx()
        ax2b.plot(tm, np.degrees(dm["lqr_reference_rad"]), color="#1f77b4", lw=1.4, ls="--", label="lqr_reference (deg, frozen while moving!)")
        ax2b.set_ylabel("Reference (deg)", color="#1f77b4")
        ax2.set_title("B) Forward-Drive Ground Trial (fwd160): Ref Frozen -> -1431 rpm")
        ax2.set_xlabel("Time (s)"); ax2.set_ylabel("Wheel speed (rpm)", color="#d62728")
        ax2.grid(alpha=0.25)
    fig.savefig(OUT / "fig3_constraint_regimes_and_alternatives.png", dpi=150)
    plt.close(fig)


def main() -> None:
    print("Module A: Hardware logs, moving-run blackout, saturation re-audit, waveforms...", flush=True)
    hw_audit = audit_configs_and_moving()
    sat_data = reaudit_high_current_saturation()
    wave_summary, wave_traces = reconstruct_hold_waveforms()
    pontryagin = compute_pontryagin_limits()

    # Precompute plant families
    models_base = v2.MODELS
    plants_base = [v2.plant(m) for m in models_base]
    # Low-G subset (G < 34) for range saturation stress test
    lowg_idx = [i for i, m in enumerate(models_base) if m[0] < 34.0]

    item_defs = {
        "pure_ext_force": (0.0, 0.0),
        "item_0.5kg": (0.5 * 9.7949 * 0.25, 0.5 * (0.25 ** 2 + 0.098 ** 2)),
        "item_1.2kg": (1.2 * 9.7949 * 0.40, 1.2 * (0.40 ** 2 + 0.041 ** 2)),
        "item_2.5kg": (2.5 * 9.7949 * 0.50, 2.5 * (0.50 ** 2 + 0.020 ** 2)),
    }
    plants_loaded = {}
    for ikey, (dG, dJ) in item_defs.items():
        if dG == 0.0 and dJ == 0.0:
            plants_loaded[ikey] = [(p, p) for p in plants_base]
        else:
            ml = models_base.copy()
            ml[:, 0] += dG
            ml[:, 1] += dJ
            pl_list = [v2.plant(m) for m in ml]
            plants_loaded[ikey] = list(zip(plants_base, pl_list))

    # Build compiled C kernels safely inside a temporary directory
    tmp_dir = Path(tempfile.mkdtemp(prefix="round2_c_"))
    libs = {}
    fns = {}
    try:
        variants = {
            "prod_v2": None,
            "no_reserve": patch_no_reserve,
            "no_torque_guard": patch_no_torque_guard,
            "inward_unwind": patch_inward_unwind,
            "S1_sched150": lambda s: patch_sched150(s, False),
            "S2_dob_lead": patch_dob_lead,
            "S3_sched150_unw": lambda s: patch_sched150(s, True),
        }
        for vname, pfn in variants.items():
            libs[vname], fns[vname] = build_variant(tmp_dir, vname, pfn)

        # Parity check against experiments/2026-11-29_transient_design/analysis/full.json
        print("Parity check against saved full.json...", flush=True)
        full_ref = json.loads((ROOT / "experiments/2026-11-29_transient_design/analysis/full.json").read_text(encoding="utf-8"))
        ref_idx = {(r["candidate"], r["scene"], r["model"]): r for r in full_ref["rows"]}
        # Format scenario: [bias, init_rpm, d_steady, ramp_up, hold_dur, ramp_dn, tot_dur, sat_drop(<0 linear), imp1, imp1_ramp, imp1_dur, use_loaded, delay_ticks, imp2, imp2_delay, imp2_dur]
        sc_contact048 = [0, 0, -0.48, 0.25, 12.0, 0.15, 40.0, -1.0, -0.9, 0.025, 0.25, 0, 0, 0, 0, 0]
        p_pairs_base = plants_loaded["pure_ext_force"]
        for resp, rname in [(1.0, "baseline"), (1.5, "response1.5")]:
            cfg_p = [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, resp]
            max_diff = 0.0
            trip_mismatch = 0
            for mi, p_pair in enumerate(p_pairs_base):
                out = np.zeros(16, dtype=float)
                ptr = ctypes.POINTER(ctypes.c_double)
                args = [*p_pair[0], *p_pair[1], np.array(cfg_p, float), np.array(sc_contact048, float), out]
                fns["prod_v2"](*[a.ctypes.data_as(ptr) for a in args], None)
                old_r = ref_idx[(rname, "contact048", mi)]
                max_diff = max(max_diff, abs(float(out[0]) - float(old_r["peak_rpm"])))
                trip_mismatch += int((out[8] >= 0) != (old_r["trip_s"] >= 0))
            assert trip_mismatch == 0 and max_diff < 1e-3, f"Parity mismatch: {max_diff}, trip_mismatch={trip_mismatch}"
        print("  Production C parity verified (<1e-3 rpm float32-order diff, 0 trip mismatches on all 255 models)!", flush=True)

        # Module B: Item Mass+Inertia (dG, dJ) across 3 waveforms & controllers
        print("Module B: Item mass+inertia coupled dynamics (dG, dJ)...", flush=True)
        wf_defs = {
            "hold048": [0, 0, -0.48, 0.25, 12.0, 0.15, 40.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0, 0, 0, 0],
            "contact048": [0, 0, -0.48, 0.25, 12.0, 0.15, 40.0, -1.0, -0.90, 0.025, 0.25, 1.0, 0, 0, 0, 0],
            "hesitant048": [0, 0, -0.50, 0.30, 12.0, 0.20, 40.0, -1.0, -0.45, 0.04, 0.20, 1.0, 0, -0.75, 0.45, 0.30],
        }
        ctrl_defs = {
            "M0_base": ("prod_v2", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.0]),
            "M1_resp125": ("prod_v2", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.25]),
            "M2_resp150": ("prod_v2", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.50]),
            "S1_sched150": ("S1_sched150", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.0]),
            "S2_dob_lead": ("S2_dob_lead", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.0]),
            "S3_sched150_unw": ("S3_sched150_unw", [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.0]),
        }
        mod_b = {}
        for wkey, sc_v in wf_defs.items():
            mod_b[wkey] = {}
            for ikey, p_pairs in plants_loaded.items():
                mod_b[wkey][ikey] = {}
                for cname, (kname, cfg_v) in ctrl_defs.items():
                    mod_b[wkey][ikey][cname] = run_batch(fns[kname], p_pairs, cfg_v, sc_v)

        # Module C: Reference Constraint Ablations across 5 distinct operating regimes
        print("Module C: Reference constraints counterfactual ablations...", flush=True)
        mod_c_scenes = {
            "hold060": (p_pairs_base, [0, 0, 0.60, 0.25, 12.0, 0.15, 40.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0], 1.0),
            "hold080": (p_pairs_base, [0, 0, 0.80, 0.25, 12.0, 0.15, 40.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0], 1.0),
            "contact048": (p_pairs_base, sc_contact048, 1.0),
            "preload_2150_hold060": (p_pairs_base, [0, 2150.0, 0.60, 0.25, 12.0, 0.15, 40.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0], 1.0),
            "lowG_hold060": ([p_pairs_base[i] for i in lowg_idx], [0, 0, 0.60, 0.25, 12.0, 0.15, 40.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0], 1.0),
        }
        mod_c = {}
        for sname, (p_sub, sc_v, _) in mod_c_scenes.items():
            mod_c[sname] = {}
            for aname in ("prod_v2", "no_reserve", "no_torque_guard", "inward_unwind"):
                cfg_v = [2, 0.4, 4.4e-6, 1.0, 1.5, 0.04, 1.5, 1.0]
                mod_c[sname][aname] = run_batch(fns[aname], p_sub, cfg_v, sc_v)
            # Also wide limit 1.25 deg on lowG_hold060
            mod_c[sname]["wide_limit_125"] = run_batch(fns["prod_v2"], p_sub, [2, 0.4, 4.4e-6, 1.25, 1.5, 0.04, 1.5, 1.0], sc_v)

        # Module D: Delay, Actuator nonlinearity (0%, 1.4%, 7.8%), push130, and Noise Stress
        print("Module D: Delay, actuator saturation, push130, and noise evaluation...", flush=True)
        delay_contact048 = {}
        for dly_ticks in (0, 1, 2, 3, 4):
            sc_d = list(sc_contact048); sc_d[12] = float(dly_ticks)
            delay_contact048[str(dly_ticks * 2)] = {
                cname: run_batch(fns[kname], p_pairs_base, cfg_v, sc_d)
                for cname, (kname, cfg_v) in ctrl_defs.items()
            }
        delay_push130 = {}
        for dly_ticks in (0, 2, 4):
            sc_p = [0, 0, 1.30, 0.025, 0.225, 0.025, 25.0, -1.0, 0, 0, 0, 0, float(dly_ticks), 0, 0, 0]
            delay_push130[str(dly_ticks * 2)] = {
                cname: run_batch(fns[kname], p_pairs_base, cfg_v, sc_p)
                for cname, (kname, cfg_v) in ctrl_defs.items()
            }
        sat_stress_contact048 = {}
        for drop_lbl, drop_val in [("linear_ideal", -1.0), ("empirical_1.4pct_drag", 0.014), ("stress_7.8pct_drag", 0.078)]:
            sc_s = list(sc_contact048); sc_s[7] = drop_val
            sat_stress_contact048[drop_lbl] = {
                cname: run_batch(fns[kname], p_pairs_base, cfg_v, sc_s)
                for cname, (kname, cfg_v) in ctrl_defs.items()
            }
        noise_res = eval_noise_sensitivity()

        results = {
            "module_a_hardware_audit": hw_audit,
            "module_a_saturation_reaudit": sat_data,
            "module_a_waveforms": wave_summary,
            "pontryagin": pontryagin,
            "module_b_item_inertia": mod_b,
            "module_c_constraints": mod_c,
            "module_d_robustness": {
                "delay_contact048_fixed": delay_contact048,
                "delay_push130_fixed": delay_push130,
                "actuator_nonlinearity_contact048": sat_stress_contact048,
                "noise": noise_res,
            },
            "source_hashes": {
                "User/app_balance.c": hashlib.sha256((ROOT / "User/app_balance.c").read_bytes()).hexdigest(),
                "User/config.h": hashlib.sha256((ROOT / "User/config.h").read_bytes()).hexdigest(),
            },
        }
        (OUT / "round2_results.json").write_text(json.dumps(results, indent=2, allow_nan=False), encoding="utf-8")
        print(f"Wrote {OUT / 'round2_results.json'}", flush=True)
        make_figures(sat_data, wave_traces, results)
        print("Wrote all 3 PNG figures successfully.", flush=True)
    finally:
        for lib in libs.values():
            try:
                _ctypes.FreeLibrary(lib._handle)
            except Exception:
                pass
        for f in tmp_dir.glob("*"):
            try:
                f.unlink()
            except Exception:
                pass
        try:
            tmp_dir.rmdir()
        except Exception:
            pass


if __name__ == "__main__":
    main()
