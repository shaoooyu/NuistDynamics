"""Comprehensive Independent Reassessment (2026-12-01)
No firmware modifications, no hardware connections, no overwriting prior reports/logs.

Outputs to:
  experiments/2026-11-30_independent_reassessment/analysis/comprehensive_review/
    - reassessment_metrics.json
    - fig1_architecture_bode_and_identifiability.png
    - fig2_hardware_forensics_startup_moving_mcu.png
    - fig3_fair_controller_comparison.png
    - fig4_moving_dynamics_and_fixes.png
"""
from __future__ import annotations

import _ctypes
import ctypes
import hashlib
import importlib.util
import json
import math
import re
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parent
FOC_ROOT = ROOT.parent / "FOC"
SCRATCH_TMP = Path(
    r"C:/Users/shaoy/.gemini/antigravity/brain/9948e40b-021b-4c9d-b19d-e090b53feb08/scratch/c_reassess_tmp"
)

spec_v2 = importlib.util.spec_from_file_location(
    "v2_verify", ROOT / "experiments/2026-11-29_equilibrium_v2/analysis/verify.py"
)
v2 = importlib.util.module_from_spec(spec_v2)
spec_v2.loader.exec_module(v2)

DT = 0.002
DEG = 180.0 / math.pi
RAD = math.pi / 180.0
RPM_TO_RAD = math.pi / 30.0
RAD_TO_RPM = 30.0 / math.pi

# Physical known constants from REVIEW_PROMPT.md & User/config.h
M_BIKE_KG = 15.8
G_ACCEL = 9.7949
JW_CAD = 0.008352841
JW_BAND = (0.008352841, 0.0085858655257334, 0.008800)

# Nominal v16 control parameters (User/config.h, app_balance.c)
A0_MEM = 0.9624025050933873
KTH_0 = 4.814332377644679
KQ_0 = 1.1485699847787554
KW_0 = 0.00014253052374603898
WHEEL_SCALE = 1.5
KW_W15 = KW_0 * WHEEL_SCALE
G_NOM = 59.93549340390091
J_NOM = 3.145597741926155
JW_NOM = 0.0085858655257334
J_OVER_G = 0.052483054085
JW_OVER_G = 0.000143251770164


def clean_json(x):
    if isinstance(x, dict):
        return {k: clean_json(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean_json(v) for v in x]
    if isinstance(x, np.generic):
        x = x.item()
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x


def sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        while True:
            b = f.read(1 << 20)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def load_csv(path: Path, want: list[str] | None = None) -> tuple[list[str], dict[str, np.ndarray], list[str]]:
    meta: list[str] = []
    cols: list[str] = []
    skip = 0
    stream_end: list[str] = []
    with path.open("r", encoding="utf-8-sig", errors="replace") as f:
        for idx, line in enumerate(f):
            if line.startswith("#"):
                s = line.strip()
                meta.append(s)
                if s.startswith("# stream_end"):
                    stream_end.append(s)
            elif "," in line and not cols:
                cols = line.strip().split(",")
                skip = idx + 1
                break
    if not stream_end:
        sz = path.stat().st_size
        with path.open("rb") as fb:
            fb.seek(max(0, sz - 4096))
            for line in fb.read().decode("utf-8", errors="replace").splitlines():
                if line.startswith("# stream_end"):
                    stream_end.append(line.strip())
    present = cols if want is None else [c for c in want if c in cols]
    usecols = [cols.index(c) for c in present]
    rows = []
    with path.open("r", encoding="utf-8-sig", errors="replace") as f:
        for idx, line in enumerate(f):
            if idx < skip or not line.strip() or line.startswith("#"):
                continue
            parts = line.strip().split(",")
            if len(parts) == len(cols):
                rows.append([float(parts[i]) if parts[i] != "nan" else np.nan for i in usecols])
    arr = np.array(rows, dtype=float) if rows else np.zeros((0, len(present)))
    return meta, {c: arr[:, i] for i, c in enumerate(present)}, stream_end


def parse_stream_end(lines: list[str]) -> dict:
    if not lines:
        return {}
    out = {}
    for tok in lines[-1].split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = int(v)
            except ValueError:
                out[k] = v
    return out


# ===========================================================================
# Module A: Hardware Telemetry, CH040 Observer Audit, Startup & Moving Forensics
# ===========================================================================
def run_module_a() -> dict:
    print("[Module A] Auditing hardware logs, MCU timing, RAM, CH040, startup & moving events...")
    key_logs = [
        ("1127_new_foc", "experiments/2026-11-27_lqr_bridge/20261127_132521_423048_current_controller_new_foc_622631.csv"),
        ("1127_lqr_impact", "experiments/2026-11-27_lqr_trial/20261127_170214_962846_LQR172_on_impact_a8d7f6.csv"),
        ("1127_lqr_p21", "experiments/2026-11-27_lqr_trial/20261127_173411_088123_LQR172_on_p21_97c854.csv"),
        ("1127_lqr_p22", "experiments/2026-11-27_lqr_trial/20261127_175027_912727_LQR172_on_p22_197c88.csv"),
        ("1129_eq2_hold60", "experiments/2026-11-29_equilibrium_v2_hold60/20261129_225124_973035_EQ2_W15_hold60_693f9c.csv"),
        ("1130_p0_shadow_base", "experiments/2026-11-30_fast_balance/20261130_185956_507298_FAST_shadow_baseline_f126a4.csv"),
        ("1130_p0_on_base", "experiments/2026-11-30_fast_balance/20261130_190219_661022_FAST_on_baseline_8fcac8.csv"),
        ("1130_p0_on_hold20", "experiments/2026-11-30_fast_balance/20261130_190853_255873_FAST_on_hold20_11a6e0.csv"),
        ("1130_p1_on_base", "experiments/2026-11-30_fast_profiles/20261130_213622_636063_FAST_P1_on_baseline_852376.csv"),
        ("1130_p1_on_hold60", "experiments/2026-11-30_fast_profiles/20261130_215048_040548_FAST_P1_on_hold60_4e59f9.csv"),
        ("1130_p2_on_base", "experiments/2026-11-30_fast_profiles/20261130_220703_569970_FAST_P2_on_baseline_0fec67.csv"),
        ("1130_p2_same_hold60", "experiments/2026-11-30_fast_profiles/20261130_221454_475382_FAST_P2_on_hold60_same_object_70aa9b.csv"),
        ("1130_p2_heavy_hold60", "experiments/2026-11-30_fast_profiles/20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv"),
        ("1130_move_sh_20", "experiments/2026-11-30_moving_handover/20261130_223054_139332_MOVE_shadow_20_a71d30.csv"),
        ("1130_move_on_20", "experiments/2026-11-30_moving_handover/20261130_223412_543206_MOVE_on_20_a6cccf.csv"),
        ("1130_p2_move_20", "experiments/2026-11-30_moving_handover_next/20261130_225037_613433_P2_MOVE_on_20_twice_50d29b.csv"),
        ("1130_p2_move_30", "experiments/2026-11-30_moving_handover_next/20261130_225437_205854_P2_MOVE_on_30_twice_076a59.csv"),
    ]

    want = ["tick", "ms", "imu_seq", "mode", "faults", "flags", "roll_rad", "rate_rad_s",
            "rate_filtered_rad_s", "wheel_rpm", "torque_cmd_nm", "lqr_raw_nm", "lqr_limited_nm",
            "lqr_reference_rad", "lqr_wheel_rad_s", "observer_estimate_rad", "observer_bias_rad_s"]

    log_audits = []
    for name, rel in key_logs:
        p = ROOT / rel
        meta, d, se_lines = load_csv(p, want)
        se = parse_stream_end(se_lines)
        bal = d["mode"] == 2
        contig = bal[1:] & bal[:-1] & ((d["tick"][1:] - d["tick"][:-1]) == 1)
        new_seq = float(np.mean((d["imu_seq"][1:] != d["imu_seq"][:-1])[contig])) if contig.any() else 0.0
        rate_chg = float(np.mean((d["rate_rad_s"][1:] != d["rate_rad_s"][:-1])[contig])) if contig.any() else 0.0
        roll_chg = float(np.mean((d["roll_rad"][1:] != d["roll_rad"][:-1])[contig])) if contig.any() else 0.0
        # Effective observer cutoff: nominal 0.6 Hz applied only on roll_chg fraction of ticks
        obs_eff_hz = 0.60 * roll_chg
        work_max_us = se.get("work_max_cycles", 0) / 170.0
        ticks = se.get("ticks", int(d["tick"][-1]) if len(d["tick"]) else 0)
        dropped = se.get("dropped", 0)
        cfg_line = next((m for m in meta if m.startswith("# config ")), "")

        # Optional residual stats from .equilibrium.csv if available
        eq_p = p.with_suffix(".equilibrium.csv")
        res_max_deg = None
        res_rms_deg = None
        if eq_p.exists():
            _, deq, _ = load_csv(eq_p, ["tick", "residual_rad"])
            if len(deq.get("residual_rad", [])):
                res_max_deg = float(np.max(np.abs(deq["residual_rad"])) * DEG)
                res_rms_deg = float(np.sqrt(np.mean(deq["residual_rad"] ** 2)) * DEG)

        log_audits.append({
            "name": name,
            "rel_path": rel,
            "sha256": sha256_file(p),
            "config_line": cfg_line,
            "samples": len(d["tick"]),
            "ticks": ticks,
            "dropped": dropped,
            "drop_pct": 100.0 * dropped / max(1, ticks),
            "overruns": se.get("overruns", 0),
            "work_max_cycles": se.get("work_max_cycles", 0),
            "work_max_us": work_max_us,
            "work_duty_pct": 100.0 * work_max_us / 2000.0,
            "imu_new_seq_frac": new_seq,
            "imu_rate_chg_frac": rate_chg,
            "imu_roll_chg_frac": roll_chg,
            "obs_nominal_hz": 0.60,
            "obs_effective_hz": obs_eff_hz,
            "obs_tau_eff_s": (1.0 / (2.0 * math.pi * obs_eff_hz)) if obs_eff_hz > 1e-6 else None,
            "eq_residual_max_deg": res_max_deg,
            "eq_residual_rms_deg": res_rms_deg,
            "max_abs_obs_bias_dps": float(np.max(np.abs(d["observer_bias_rad_s"])) * DEG) if "observer_bias_rad_s" in d else 0.0,
        })

    # Memory map from build/Release/NuistDynamics.map
    map_path = ROOT / "build/Release/NuistDynamics.map"
    map_info = {}
    if map_path.exists():
        txt = map_path.read_text(encoding="utf-8", errors="replace")
        syms = {}
        for sym in ["_estack", "_Min_Heap_Size", "_Min_Stack_Size", "_sdata", "_edata", "_sbss", "_ebss"]:
            m = re.search(r"^\s*(0x[0-9a-fA-F]+)\s+" + re.escape(sym) + r"\b", txt, re.M)
            if m:
                syms[sym] = int(m.group(1), 16)
        ram_total = 131072
        data_sz = syms["_edata"] - syms["_sdata"]
        bss_sz = syms["_ebss"] - syms["_sbss"]
        free_stack_heap = syms["_estack"] - syms["_ebss"]
        # capture.samples static size from User/app_capture.c: 512 * 180 = 92160 B
        map_info = {
            "ram_total_b": ram_total,
            "data_b": data_sz,
            "bss_b": bss_sz,
            "static_used_b": data_sz + bss_sz,
            "remaining_heap_stack_b": free_stack_heap,
            "capture_samples_b": 512 * 180,
            "app_moving_bias_history_b": 256 * 12,
        }

    # FOC dual-board hardware latency & phase sync summary
    lat_summary = json.loads((FOC_ROOT / "captures/balance-latency/20261126-2233-summary.json").read_text(encoding="utf-8"))
    phase_base = json.loads((FOC_ROOT / "captures/balance-phase/20261126-230503-baseline/analysis.json").read_text(encoding="utf-8"))
    phase_sync = json.loads((FOC_ROOT / "captures/balance-phase/20261126-230602-phase/analysis.json").read_text(encoding="utf-8"))

    # UART bandwidth budget at 921600 baud (10 bit/byte = 92160 B/s)
    uart_budget = {
        "baud": 921600,
        "max_bytes_per_s": 92160.0,
        "ndb3_main_bytes_per_s": 164.0 * 500.0,
        "aux_moving_bytes_per_s": 64.0 * (20 + 10 * 5),  # motion(20Hz)+slow,eq,fast,mom,bias(10Hz each)=70Hz
        "total_bytes_per_s": 164.0 * 500.0 + 64.0 * 70.0,
        "utilization_pct": 100.0 * (164.0 * 500.0 + 64.0 * 70.0) / 92160.0,
    }

    # Forensic extraction 1: 50d29b startup 63-tick saturation (4.7..7.0 s)
    p50 = ROOT / "experiments/2026-11-30_moving_handover_next/20261130_225037_613433_P2_MOVE_on_20_twice_50d29b.csv"
    _, d50, _ = load_csv(p50, want)
    _, f50, _ = load_csv(p50.with_suffix(".fast.csv"), ["tick", "ms", "beta_rad", "applied_nm", "blend"])
    _, e50, _ = load_csv(p50.with_suffix(".equilibrium.csv"), ["tick", "ms", "beta_rad", "candidate_rad", "residual_rad", "flags"])
    t50 = (d50["ms"] - d50["ms"][0]) * 1e-3
    tf50 = (f50["ms"] - d50["ms"][0]) * 1e-3
    te50 = (e50["ms"] - d50["ms"][0]) * 1e-3
    m50 = (t50 >= 4.75) & (t50 <= 6.80)
    mf50 = (tf50 >= 4.75) & (tf50 <= 6.80)
    me50 = (te50 >= 4.75) & (te50 <= 6.80)
    b50 = np.where(d50["mode"] == 2)[0]
    i0 = b50[0]
    w_clip50 = m50 & (np.abs(d50["lqr_raw_nm"]) > 1.60)
    startup_forensics = {
        "balance_enter_s": float(t50[i0]),
        "enter_roll_deg": float(d50["roll_rad"][i0] * DEG),
        "trim_deg": -0.30,
        "max_raw_nm": float(np.max(np.abs(d50["lqr_raw_nm"][m50]))),
        "clip_ticks": int(np.sum(w_clip50)),
        "clip_t_start_s": float(t50[w_clip50][0]),
        "clip_t_end_s": float(t50[w_clip50][-1]),
        "ref_peak_wrong_dir_deg": float(np.max(d50["lqr_reference_rad"][m50]) * DEG),
        "fast_applied_at_clip_nm": float(np.interp(t50[w_clip50][0], tf50, f50["applied_nm"])),
        "trace": {
            "t": t50[m50].tolist(),
            "obs_deg": (d50["observer_estimate_rad"][m50] * DEG).tolist(),
            "ref_deg": (d50["lqr_reference_rad"][m50] * DEG).tolist(),
            "raw_nm": d50["lqr_raw_nm"][m50].tolist(),
            "lim_nm": d50["lqr_limited_nm"][m50].tolist(),
            "w_rpm": d50["wheel_rpm"][m50].tolist(),
            "tf": tf50[mf50].tolist(),
            "fast_nm": f50["applied_nm"][mf50].tolist(),
            "fast_beta_deg": (f50["beta_rad"][mf50] * DEG).tolist(),
            "blend": f50["blend"][mf50].tolist(),
            "te": te50[me50].tolist(),
            "eq_beta_deg": (e50["beta_rad"][me50] * DEG).tolist(),
        },
    }

    # Forensic extraction 2: a6cccf 122.604s moving shock & .bias.csv history clear
    pa6 = ROOT / "experiments/2026-11-30_moving_handover/20261130_223412_543206_MOVE_on_20_a6cccf.csv"
    _, da6, _ = load_csv(pa6, want)
    _, ma6, _ = load_csv(pa6.with_suffix(".motion.csv"), ["tick", "ms", "rear_actual_rpm", "steer_command_rad"])
    _, ba6, _ = load_csv(pa6.with_suffix(".bias.csv"), ["tick", "ms", "covered_turns", "resets", "flags"])
    ta6 = (da6["ms"] - da6["ms"][0]) * 1e-3
    tma6 = (ma6["ms"] - da6["ms"][0]) * 1e-3
    tba6 = (ba6["ms"] - da6["ms"][0]) * 1e-3
    ma_w = (ta6 >= 118.0) & (ta6 <= 128.0)
    mma_w = (tma6 >= 118.0) & (tma6 <= 128.0)
    mba_w = (tba6 >= 118.0) & (tba6 <= 128.0)
    k_pk = np.argmax(np.abs(da6["torque_cmd_nm"] * ma_w))
    moving_forensics = {
        "spike_t_s": float(ta6[k_pk]),
        "spike_torque_nm": float(da6["torque_cmd_nm"][k_pk]),
        "spike_obs_deg": float(da6["observer_estimate_rad"][k_pk] * DEG),
        "spike_ref_deg": float(da6["lqr_reference_rad"][k_pk] * DEG),
        "spike_rate_dps": float(np.max(np.abs(da6["rate_rad_s"][ma_w])) * DEG),
        "rear_rpm_min_mag_around_spike": float(np.max(ma6["rear_actual_rpm"][(tma6 >= 122.0) & (tma6 <= 123.0)])),
        "bias_resets_before": int(ba6["resets"][tba6 <= 122.3][-1]),
        "bias_resets_after": int(ba6["resets"][tba6 >= 122.9][0]),
        "trace": {
            "t": ta6[ma_w].tolist(),
            "obs_deg": (da6["observer_estimate_rad"][ma_w] * DEG).tolist(),
            "ref_deg": (da6["lqr_reference_rad"][ma_w] * DEG).tolist(),
            "u_nm": da6["torque_cmd_nm"][ma_w].tolist(),
            "w_rpm": da6["wheel_rpm"][ma_w].tolist(),
            "tm": tma6[mma_w].tolist(),
            "rear_rpm": ma6["rear_actual_rpm"][mma_w].tolist(),
            "tb": tba6[mba_w].tolist(),
            "turns": ba6["covered_turns"][mba_w].tolist(),
        },
    }

    return {
        "log_audits": log_audits,
        "memory_map": map_info,
        "latency_hardware": lat_summary["metrics_us"],
        "phase_sync": {"baseline": phase_base, "phase_sync_on": phase_sync},
        "uart_budget": uart_budget,
        "startup_forensics_50d29b": startup_forensics,
        "moving_forensics_a6cccf": moving_forensics,
    }


# ===========================================================================
# Module B: Theoretical Bode / RHP Zero / LQI Routh Bound & Momentum-Integral ID
# ===========================================================================
def run_module_b() -> dict:
    print("[Module B] Computing control theory bounds (Bode, RHP zeros, LQI Routh) and unloading momentum ID...")
    freqs = np.logspace(-2, 2, 400)
    z = np.exp(1j * 2.0 * math.pi * freqs * DT)

    def lp1_tf(fc: float):
        a = -math.expm1(-2.0 * math.pi * fc * DT)
        # x[k] = (1-a)x[k-1] + a*u[k] -> H(z) = a / (1 - (1-a) z^-1)
        return a / (1.0 - (1.0 - a) * (z ** (-1)))

    L_slow = lp1_tf(0.4) ** 2
    L_fast = lp1_tf(2.0) ** 2
    bandpass_fast = 0.85 * (L_slow - L_fast)
    # Inner memory transfer (1-a0)/(1 - a0 z^-1) and bilinear LP8 on q
    M_mem = (1.0 - A0_MEM) / (1.0 - A0_MEM * (z ** (-1)))
    t_lp8 = math.tan(math.pi * 8.0 * DT)
    b8, a8 = t_lp8 / (1.0 + t_lp8), (1.0 - t_lp8) / (1.0 + t_lp8)
    LP8 = b8 * (1.0 + z ** (-1)) / (1.0 - a8 * (z ** (-1)))
    Kth_eq = (KTH_0 / (1.0 - A0_MEM)) * np.abs(M_mem)
    Kq_eq = (KQ_0 / (1.0 - A0_MEM)) * np.abs(M_mem * LP8)

    # Plant RHP zeros across 255 models: s_rhp = sqrt(G/J)
    rhp_hz = np.sqrt(v2.MODELS[:, 0] / v2.MODELS[:, 1]) / (2.0 * math.pi)
    bode_summary = {
        "freqs_hz": freqs.tolist(),
        "L_slow_mag_db": (20.0 * np.log10(np.maximum(1e-6, np.abs(L_slow)))).tolist(),
        "L_fast_mag_db": (20.0 * np.log10(np.maximum(1e-6, np.abs(L_fast)))).tolist(),
        "bandpass_fast_mag": np.abs(bandpass_fast).tolist(),
        "M_mem_mag_db": (20.0 * np.log10(np.maximum(1e-6, np.abs(M_mem)))).tolist(),
        "slow_3db_hz": float(freqs[np.argmin(np.abs(np.abs(L_slow) - 1.0 / math.sqrt(2.0)))]),
        "fast_3db_hz": float(freqs[np.argmin(np.abs(np.abs(L_fast) - 1.0 / math.sqrt(2.0)))]),
        "bandpass_peak_hz": float(freqs[np.argmax(np.abs(bandpass_fast))]),
        "bandpass_peak_gain": float(np.max(np.abs(bandpass_fast))),
        "rhp_zero_hz_nom": float(math.sqrt(v2.NOM[0] / v2.NOM[1]) / (2.0 * math.pi)),
        "rhp_zero_hz_min": float(np.min(rhp_hz)),
        "rhp_zero_hz_max": float(np.max(rhp_hz)),
        "dc_gains": {
            "Ktheta_nm_per_rad": float(KTH_0 / (1.0 - A0_MEM)),
            "Kq_nm_per_rads": float(KQ_0 / (1.0 - A0_MEM)),
            "Kw_w15_nm_per_rads": float(KW_W15 / (1.0 - A0_MEM)),
            "wheel_drift_rpm_per_deg": float((KTH_0 / KW_W15) * RAD * RAD_TO_RPM),
        },
    }

    # 4th-order Continuous LQI Routh-Hurwitz critical gain bound:
    # Linear rigid-body with inner u = Kth*(th - r) + Kq*th_dot + Kw*Om, r_dot = -Ki*Om
    # J*th_dd = G*th - u, Jw*Om_dot = u -> eliminate r via:
    # Check 4th-order poly det(sI - A) for each model as function of Ki:
    # State [th, th_dot, Om, r]:
    # A = [[0, 1, 0, 0],
    #      [(G-Kth)/J, -Kq/J, -Kw/J, Kth/J],
    #      [Kth/Jw, Kq/Jw, Kw/Jw, -Kth/Jw],
    #      [0, 0, -Ki, 0]]
    # Exact characteristic poly (confirmed numerically & analytically):
    # s^4 + c3*s^3 + c2*s^2 + c1*s + c0 = 0 where
    # c3 = Kq/J - Kw/Jw
    # c2 = (Kth - G)/J
    # c1 = (G*Kw)/(J*Jw) - (Kth*Ki)/Jw
    # c0 = -(G*Kth*Ki)/(J*Jw)  ??? Wait: let's compute exact poly coefficients from signs!
    # In our firmware positive u accelerates wheel positively (+u/Jw) and pulls body negatively (-u/J).
    # For unstable G*th: J*th_dd = G*th - u. So u = Kth*(th - r) + Kq*q + Kw*Om stabilizes th when Kth > G,
    # Wait: if r > 0 and steady th -> r, then G*r > 0 requires negative u? Wait:
    # J*th_dd = G*th - u = 0 -> u_ss = G*th! With u = Kth*(th - r) + Kw*Om = G*th:
    # If Omega > 0 (positive wheel speed -> bike needs to lean negative to decelerate wheel?):
    # Check Jw*Om_dot = u = G*th. If th < 0, u < 0 -> Om_dot < 0!
    # So for Omega > 0, we want th < 0 => r < 0 => r_dot = -Ki * Om! Check sign of c0:
    Kth_dc = KTH_0 / (1.0 - A0_MEM)
    Kq_dc = KQ_0 / (1.0 - A0_MEM)
    Kw_dc = KW_W15 / (1.0 - A0_MEM)

    def lqi_crit_ki(g, j, jw):
        # Matrix A(Ki):
        def max_real_eig(ki):
            A = np.array([
                [0.0, 1.0, 0.0, 0.0],
                [(g - Kth_dc) / j, -Kq_dc / j, -Kw_dc / j, Kth_dc / j],
                [Kth_dc / jw, Kq_dc / jw, Kw_dc / jw, -Kth_dc / jw],
                [0.0, 0.0, -ki, 0.0],
            ])
            return float(np.max(np.real(np.linalg.eigvals(A))))

        # Find first unstable ki > 0 via scan + bisection
        kis = np.linspace(1e-7, 1e-3, 500)
        vals = [max_real_eig(k) for k in kis]
        idx = next((i for i, v in enumerate(vals) if v >= 0.0), None)
        if idx is None or idx == 0:
            return None
        lo, hi = kis[idx - 1], kis[idx]
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if max_real_eig(mid) >= 0.0:
                hi = mid
            else:
                lo = mid
        return float(0.5 * (lo + hi))

    crit_list = [lqi_crit_ki(float(m[0]), float(m[1]), float(m[2])) for m in v2.MODELS]
    crit_valid = [c for c in crit_list if c is not None]
    lqi_routh = {
        "nom_crit_ki": lqi_crit_ki(float(v2.NOM[0]), float(v2.NOM[1]), float(v2.NOM[2])),
        "min_crit_ki_255": float(min(crit_valid)),
        "median_crit_ki_255": float(np.median(crit_valid)),
        "max_crit_ki_255": float(max(crit_valid)),
        # Compare vs current eq/slow ki = 4.4e-6 (in rad/s per (rad/s) -> rad/(rad*s) = s^-1)
        "eq_ki_s_inv": 4.4e-6,
        # Slowest real pole / time constant at ki = 4.4e-6 and 1.8e-5
        "nom_slow_tau_at_4p4e6_s": None,
        "nom_slow_tau_at_1p8e5_s": None,
    }
    for key, ki_test in [("nom_slow_tau_at_4p4e6_s", 4.4e-6), ("nom_slow_tau_at_1p8e5_s", 1.8e-5)]:
        g, j, jw = float(v2.NOM[0]), float(v2.NOM[1]), float(v2.NOM[2])
        A = np.array([
            [0.0, 1.0, 0.0, 0.0],
            [(g - Kth_dc) / j, -Kq_dc / j, -Kw_dc / j, Kth_dc / j],
            [Kth_dc / jw, Kq_dc / jw, Kw_dc / jw, -Kth_dc / jw],
            [0.0, 0.0, -ki_test, 0.0],
        ])
        re_p = sorted(np.real(np.linalg.eigvals(A)), reverse=True)
        lqi_routh[key] = float(-1.0 / re_p[0])

    # Unloading Momentum-Integral Identification across all 8 release events (4 hold60 datasets)
    want_id = ["tick", "ms", "roll_rad", "rate_rad_s", "wheel_rpm", "torque_cmd_nm",
               "iq_ma", "observer_estimate_rad", "lqr_reference_rad"]
    hold60_cases = [
        ("1129_EQ2", "experiments/2026-11-29_equilibrium_v2_hold60/20261129_225124_973035_EQ2_W15_hold60_693f9c.csv", [(118, 132), (222, 238)], [(40, 52), (102, 118), (204, 222)]),
        ("1130_P1", "experiments/2026-11-30_fast_profiles/20261130_215048_040548_FAST_P1_on_hold60_4e59f9.csv", [(138, 152), (238, 252)], [(55, 75), (118, 138), (218, 238)]),
        ("1130_P2_same", "experiments/2026-11-30_fast_profiles/20261130_221454_475382_FAST_P2_on_hold60_same_object_70aa9b.csv", [(118, 132), (218, 232)], [(40, 58), (100, 118), (200, 218)]),
        ("1130_P2_heavy", "experiments/2026-11-30_fast_profiles/20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv", [(122, 138), (218, 234)], [(40, 60), (104, 122), (200, 218)]),
    ]
    id_events = []
    inferred_loads = []
    for ds_name, rel_p, rel_wins, steady_wins in hold60_cases:
        _, d, _ = load_csv(ROOT / rel_p, want_id)
        t = (d["ms"] - d["ms"][0]) * 1e-3
        omega = d["wheel_rpm"] * RPM_TO_RAD + d["rate_rad_s"]
        q = d["rate_rad_s"]
        obs = d["observer_estimate_rad"]
        ref = d["lqr_reference_rad"]

        # Release identification (tau_ext = 0)
        ds_Gs = []
        ds_Jbs = []
        for ei, (w1, w2) in enumerate(rel_wins):
            mw = (t >= w1) & (t <= w2) & (np.abs(d["torque_cmd_nm"]) > 0.12)
            ts = float(t[mw][0])
            # Nominal at delay=+0.45s, Jw=JW_NOM, observer angle & gyro angle
            sens_rows = []
            nom_fit = None
            for delay in (0.30, 0.45, 0.60):
                m = (t >= ts + delay) & (t <= ts + 5.0)
                tm = t[m]; om = omega[m]; qm = q[m]; obsm = obs[m]
                dt_vec = np.diff(tm)
                th_gyr = obsm[0] + np.concatenate([[0.0], np.cumsum(0.5 * (qm[:-1] + qm[1:]) * dt_vec)])
                for tag, thm in [("obs", obsm), ("gyr", th_gyr)]:
                    I1 = np.concatenate([[0.0], np.cumsum(0.5 * (thm[:-1] + thm[1:]) * dt_vec)])
                    T1 = tm - tm[0]
                    X = np.column_stack([I1, -T1, -(qm - qm[0])])
                    for jw_val in JW_BAND:
                        y = jw_val * (om - om[0])
                        b, *_ = np.linalg.lstsq(X, y, rcond=None)
                        pred = X @ b
                        r2 = float(1.0 - np.sum((y - pred) ** 2) / np.sum((y - y.mean()) ** 2))
                        # Also check Kt via momentum-balance residual in first 2.5s of transient (Iq>5A)
                        row = {
                            "delay_s": delay, "angle_src": tag, "jw": jw_val,
                            "G_eff": float(b[0]), "Jb": float(b[2]),
                            "h_com_eff_m": float(b[0] / (M_BIKE_KG * G_ACCEL)),
                            "theta_inf_deg": float((b[1] / b[0]) * DEG) if abs(b[0]) > 1 else None,
                            "r2": r2,
                        }
                        sens_rows.append(row)
                        if abs(delay - 0.45) < 1e-6 and tag == "obs" and abs(jw_val - JW_NOM) < 1e-9:
                            nom_fit = dict(row)
                            # Save trace for plotting
                            nom_fit["trace_t"] = (tm - ts).tolist()
                            nom_fit["trace_H_meas"] = (y / jw_val * RAD_TO_RPM).tolist()  # Delta Omega rpm equivalent
                            nom_fit["trace_H_pred"] = (pred / jw_val * RAD_TO_RPM).tolist()
                            # Estimate Kt from free recovery: -J_b dq + G*(obs - th_inf)*dt ~ J_w dOm, while J_w dOm + J_b dq ~ Kt * I_q?
                            # Better: J_w*(Om - Om0) = Kt * int(Iq dt) - drag*T (check motor-shaft integral directly)
                            iqm = d["iq_ma"][m] * 1e-3
                            # Use actual rotor relative speed d(w_rel): J_w*(w_rel - w_rel0) ~ Kt*int(Iq) - tau_c*int(sign(w_rel))
                            wrel = d["wheel_rpm"][m] * RPM_TO_RAD
                            I_iq = np.concatenate([[0.0], np.cumsum(0.5 * (iqm[:-1] + iqm[1:]) * dt_vec)])
                            I_sgn = np.concatenate([[0.0], np.cumsum(0.5 * (np.sign(wrel[:-1]) + np.sign(wrel[1:])) * dt_vec)])
                            X_kt = np.column_stack([I_iq, -I_sgn, -T1])
                            y_kt = jw_val * (wrel - wrel[0])
                            b_kt, *_ = np.linalg.lstsq(X_kt[:, :2], y_kt, rcond=None)
                            nom_fit["kt_eff_nm_per_a"] = float(b_kt[0])

            Gs_nom = [r["G_eff"] for r in sens_rows if abs(r["jw"] - JW_NOM) < 1e-9]
            Jbs_nom = [r["Jb"] for r in sens_rows if abs(r["jw"] - JW_NOM) < 1e-9]
            ds_Gs.append(nom_fit["G_eff"])
            ds_Jbs.append(nom_fit["Jb"])
            id_events.append({
                "dataset": ds_name,
                "event_idx": ei + 1,
                "release_t_s": ts,
                "nominal_fit": nom_fit,
                "G_eff_range_at_jw_nom": [float(min(Gs_nom)), float(max(Gs_nom))],
                "G_eff_range_all_jw": [float(min(r["G_eff"] for r in sens_rows)), float(max(r["G_eff"] for r in sens_rows))],
                "Jb_range_at_jw_nom": [float(min(Jbs_nom)), float(max(Jbs_nom))],
                "h_com_range_all_jw": [float(min(r["h_com_eff_m"] for r in sens_rows)), float(max(r["h_com_eff_m"] for r in sens_rows))],
            })

        # Infer unknown item bias torques from steady reference shifts using G_eff range
        w_base, w_l, w_r = steady_wins
        r0 = float(np.mean(ref[(t >= w_base[0]) & (t <= w_base[1])]))
        rL = float(np.mean(ref[(t >= w_l[0]) & (t <= w_l[1])]))
        rR = float(np.mean(ref[(t >= w_r[0]) & (t <= w_r[1])]))
        d_th_L = rL - r0
        d_th_R = rR - r0
        g_lo, g_hi = min(ds_Gs), max(ds_Gs)
        # tau_item ~ G_eff * |delta_theta_ref| (ignoring minor change from extra item mass at z)
        inferred_loads.append({
            "dataset": ds_name,
            "dref_left_deg": float(d_th_L * DEG),
            "dref_right_deg": float(d_th_R * DEG),
            "G_eff_pair": ds_Gs,
            "tau_left_nm_range": [float(abs(d_th_L) * g_lo), float(abs(d_th_L) * g_hi)],
            "tau_right_nm_range": [float(abs(d_th_R) * g_lo), float(abs(d_th_R) * g_hi)],
        })

    # Moving disturbance frequency vs RHP zero & Turning Lean kinematics
    f_move = np.linspace(0.05, 1.50, 200)
    # Closed-loop sinusoidal response of center model with fixed ref (P2 fades out during move):
    g0, j0, jw0, tq0, tw0 = [float(v) for v in v2.NOM[:5]]
    s = 1j * 2.0 * math.pi * f_move
    P_q = s / ((g0 - j0 * (s ** 2)) * (1.0 + tq0 * s))
    P_w = 1.0 / (jw0 * s * (1.0 + tw0 * s))
    # Approximate continuous feedback u = M(s)*(Kth*theta + Kq*LP8*q + Kw*Omega), M(s) = 1/(1+0.0522s)
    M_s = 1.0 / (1.0 + 0.05219 * s)
    LP8_s = 1.0 / (1.0 + s / (2.0 * math.pi * 8.0))
    C_th = M_s * (KTH_0 / (1.0 - A0_MEM) + (KQ_0 / (1.0 - A0_MEM)) * LP8_s * s)
    C_w = M_s * (KW_W15 / (1.0 - A0_MEM))
    # Plant: (j0 s^2 - g0)*th = -u + d => (j0 s^2 - g0 + (C_th + s? no C_w*Om))*th = d
    # Check closed-loop: Om = u/(jw0*s*(1+tw0*s)), u = C_th*th + C_w*Om => u = C_th/(1 - C_w*P_w) * th
    # wait C_w*P_w keeps Om bounded with positive u->+Om? Check sign: positive th -> positive u -> +Om -> +C_w*Om reduces stability if signs not careful? Wait:
    # Let's use exact 2ms ZOH transfer or state space A_cl = A_plant - B*K for frequency response!
    a_mat, b_u, b_d = v2.plant(v2.NOM)
    # Exact 9-state closed loop with u[k] = a0*u[k-1] + k_th*x0 + k_q*x5 + k_w*(x7 + x1)
    # States z = [x0..x7, u_prev]
    Acl = np.zeros((9, 9))
    Bcl_d = np.zeros((9, 1))
    K_vec = np.array([KTH_0, KW_W15, 0.0, 0.0, 0.0, KQ_0, 0.0, KW_W15, A0_MEM])
    # x[k+1] = a_mat @ x[k] + b_u * u[k] + b_d * d[k]
    Acl[:8, :8] = a_mat + np.outer(b_u, K_vec[:8])
    Acl[:8, 8] = b_u * K_vec[8]
    Acl[8, :8] = K_vec[:8]
    Acl[8, 8] = K_vec[8]
    Bcl_d[:8, 0] = b_d
    th_per_d_deg = []
    om_per_d_rpm = []
    I9 = np.eye(9)
    for fk in f_move:
        zk = np.exp(1j * 2.0 * math.pi * fk * DT)
        H = np.linalg.solve(zk * I9 - Acl, Bcl_d)
        th_per_d_deg.append(float(abs(H[0, 0]) * DEG))
        om_per_d_rpm.append(float(abs(H[7, 0]) * RAD_TO_RPM))

    # Turning lean table (v in m/s, R in m) -> theta = atan(v^2/(g*R))
    turning_cases = []
    for v_ms in (0.5, 1.0, 1.5, 2.0):
        for R_m in (2.0, 3.0, 5.0, 10.0):
            ang = math.degrees(math.atan((v_ms ** 2) / (G_ACCEL * R_m)))
            turning_cases.append({"v_ms": v_ms, "R_m": R_m, "lean_deg": ang, "exceeds_1deg_limit": ang > 1.0, "time_at_0p05_dps_s": ang / 0.05})

    return {
        "bode_summary": bode_summary,
        "lqi_routh": lqi_routh,
        "unloading_momentum_id": id_events,
        "inferred_item_torques": inferred_loads,
        "moving_freq_response": {
            "freqs_hz": f_move.tolist(),
            "theta_deg_per_nm": th_per_d_deg,
            "wheel_rpm_per_nm": om_per_d_rpm,
        },
        "turning_lean_table": turning_cases,
    }


# ===========================================================================
# Module C: Fair C-Kernel Benchmark across 7 Controllers + Budget Controls
# ===========================================================================
HARNESS_C = r"""
#include "app_balance.h"
#include "app_moving_bias.h"
#include "config.h"
#include <math.h>
#include <string.h>

static double clamp_d(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* Shared reference guard math identical to User/app_balance.c */
static double lqr_raw_step(double raw, double old_ref, double new_ref, double beta_fast,
                           double fast_gain, double fast_lim, int fast_on, double k_th) {
    double res = raw - k_th * (new_ref - old_ref);
    if (fast_on) {
        double ff0 = clamp_d(fast_gain * APP_FAST_G_NOM * (old_ref - beta_fast), -fast_lim, fast_lim);
        double ff1 = clamp_d(fast_gain * APP_FAST_G_NOM * (new_ref - beta_fast), -fast_lim, fast_lim);
        res += (1.0 - APP_LQR_MEMORY) * (ff1 - ff0);
    }
    return res;
}

static double ref_guard_d(double raw, double old_ref, double step, double lower, double upper,
                          double beta_fast, double fast_gain, double fast_lim, int fast_on, double k_th) {
    if (!fast_on) {
        double lo = (raw - fmax(upper, raw)) / k_th;
        double hi = (raw - fmin(lower, raw)) / k_th;
        return fmax(lo, fmin(hi, step));
    }
    lower = fmin(lower, raw); upper = fmax(upper, raw);
    double trial = lqr_raw_step(raw, old_ref, old_ref + step, beta_fast, fast_gain, fast_lim, 1, k_th);
    if (trial >= lower && trial <= upper) return step;
    double lo = 0.0, hi = 1.0;
    for (int i = 0; i < 16; ++i) {
        double mid = 0.5 * (lo + hi);
        trial = lqr_raw_step(raw, old_ref, old_ref + mid * step, beta_fast, fast_gain, fast_lim, 1, k_th);
        if (trial >= lower && trial <= upper) lo = mid; else hi = mid;
    }
    return lo * step;
}

/* Controller arch selector:
 * 0 = Production app_balance.c (uses cfg[0..9]: fast_mode, fast_profile, eq_limit_deg, torque_lim, wheel_scale)
 * 1 = C1_LQI_AW (4 dynamic states, classical conditional anti-windup integral + same ref guard)
 * 2 = C2_Cmd_ESO_RG (command-driven ESO/DOB replacing wheel angular momentum Jw*dOmega/dt with u_prev)
 * 3 = C3_Minimal_MDOB (5-state unified scalar momentum observer, no eq_residual, 0.50s start hold)
 * 4 = Moving handover C simulation comparing C0 vs C4
 */
void run_bench_scenario(
    const double *a0, const double *b0, const double *e0,
    const double *aL, const double *bL, const double *eL,
    const double *cfg, const double *sc, double *out, double *trace)
{
    /* cfg[0]=arch (0=prod,1=LQI,2=CmdESO,3=MinMDOB)
     * cfg[1]=fast_mode (0/2), cfg[2]=fast_profile (0/1/2), cfg[3]=eq_limit_deg (1.0 or 1.25),
     * cfg[4]=torque_limit (1.6 or 1.8), cfg[5]=wheel_scale (1.5),
     * cfg[6]=lqi_ki (1.8e-5), cfg[7]=startup_hand_hold_mode (0=normal, 1=reproduce 50d29b hand release)
     * cfg[8]=upright_deg
     */
    const int arch = (int)llround(cfg[0]);
    const double eq_lim_rad = cfg[3] * 0.0174532925199433;
    const double u_cap = cfg[4];
    const double w_scale = cfg[5];
    const double lqi_ki = cfg[6];
    const int startup_mode = (int)llround(cfg[7]);
    const double upright_rad = cfg[8] * 0.0174532925199433;
    const double dt = 0.002, deg = 57.2957795130823;
    const double k_th = APP_LQR_ANGLE, k_q = APP_LQR_RATE, k_w = APP_LQR_WHEEL * w_scale;

    app_balance_tuning_t c = *app_balance_defaults();
    if (arch == 0) {
        c.lqr.mode = 2; c.observer.mode = 2; c.filter.mode = 2; c.dynamic.mode = 2;
        c.slow.mode = 2; c.momentum.mode = 1; c.equilibrium.mode = 2;
        c.equilibrium.cutoff_hz = 0.4f;
        c.equilibrium.ki = 4.4e-6f;
        c.equilibrium.limit_rad = (float)eq_lim_rad;
        c.equilibrium.slew_rad_s = (float)(1.5 * 0.0174532925199433);
        c.equilibrium.residual_limit_rad = (float)(0.04 * 0.0174532925199433);
        c.roll_reference_limit_rad = (float)fmax(0.0523598776, eq_lim_rad + 0.02);
        c.loop[2].output_limit = (float)u_cap;
        c.lqr_wheel_scale = (float)w_scale;
        c.lqr_response_scale = 1.0f;
        c.fast_mode = (float)cfg[1];
        c.fast_profile = (float)cfg[2];
        c.upright_rad = (float)upright_rad;
        app_balance_configure(&c);
    }

    /* State variables for custom architectures 1/2/3 */
    double lp8_prev_raw = 0.0, lp8_prev_out = 0.0;
    int lp8_init = 0;
    const double t8 = tan(3.141592653589793 * 8.0 * dt);
    const double b8 = t8 / (1.0 + t8), a8 = (1.0 - t8) / (1.0 + t8);
    double u_prev = 0.0, ref_c = 0.0;
    /* LQI / CmdESO / MinimalMDOB filter states */
    double th_s1 = 0, th_s2 = 0, q_s1 = 0, q_s2 = 0, u_s1 = 0, u_s2 = 0;
    double th_f1 = 0, th_f2 = 0, q_f1 = 0, q_f2 = 0, u_f1 = 0, u_f2 = 0;
    double p_f1 = 0, p_f2 = 0, b_slow = 0, b_s1 = 0, b_s2 = 0; /* C3a (5 obs) / C3b (6 obs) */
    int custom_init = 0;
    const double alpha_slow2 = -expm1(-2.0 * 3.141592653589793 * 0.4 * dt);
    const double alpha_fast2 = -expm1(-2.0 * 3.141592653589793 * 2.0 * dt);
    const double alpha_c3_s = -expm1(-2.0 * 3.141592653589793 * 0.28 * dt);
    const double alpha_c3b = -expm1(-2.0 * 3.141592653589793 * 0.415 * dt);
    double blend = 0.0;

    double x[8] = {0}, next[8], u_fifo[16] = {0};
    int delay_ticks = (int)llround(sc[12]);
    if (delay_ticks < 0) delay_ticks = 0;
    if (delay_ticks > 12) delay_ticks = 12;

    double start = 5.0, fall_start = start + sc[3] + sc[4], end = fall_start + sc[5];
    double lastbad = end, held = 0.0;
    unsigned held_n = 0;
    bool clipped = false;
    memset(out, 0, 16 * sizeof(double));
    out[8] = -1.0;

    x[2] = x[7] = sc[1] * 0.10471975511966;
    if (startup_mode) {
        /* 50d29b reproduction: plant true eq = -0.38 deg (0 in x-coords), hand holds at +0.187 deg -> x0 = +0.567 deg,
         * upright_rad = -0.30 deg (so bias_deg = +0.08 deg -> measured roll_rad = x0 - 0.38 deg). */
        x[0] = 0.567 / deg;
        x[1] = 0.942 / deg;
        x[5] = x[1];
    }
    const unsigned steps = (unsigned)llround(sc[6] / dt);
    for (unsigned k = 0; k < steps; ++k) {
        double t = k * dt;
        double rpm = (x[2] - x[1]) / 0.10471975511966;
        double roll_meas = x[0] + sc[0] / deg;
        if (startup_mode) {
            roll_meas = x[0] - 0.38 / deg; /* physical absolute roll when true eq = -0.38 deg */
        }
        double u = 0.0;

        if (arch == 0) {
            app_balance_input_t in = {
                .roll_rad = (float)roll_meas,
                .roll_rate_rad_s = (float)x[1],
                .reaction_wheel_speed_rad_s = (float)x[7],
                .previous_final_clipped = clipped
            };
            u = app_balance_update(&in, 2U);
        } else {
            double q_raw = x[1];
            double qf = q_raw;
            if (lp8_init) qf = b8 * q_raw + b8 * lp8_prev_raw + a8 * lp8_prev_out;
            lp8_prev_raw = q_raw; lp8_prev_out = qf; lp8_init = 1;
            double omega_abs = x[7] + q_raw;

            double lo_r = fmax(-eq_lim_rad, -0.0523598776 - upright_rad);
            double hi_r = fmin(eq_lim_rad, 0.0523598776 - upright_rad);
            double wcap = 3000.0 * 0.10471975511966;
            double upper = fmin(u_cap, 0.00835 * fmax(0.0, wcap - x[7]) / 0.5);
            double lower = -fmin(u_cap, 0.00835 * fmax(0.0, wcap + x[7]) / 0.5);

            if (arch == 1) {
                /* C1_LQI_AW: classical state feedback + anti-windup integral, no momentum observer */
                double ref_tot = clamp_d(upright_rad + ref_c, -0.0523598776, 0.0523598776);
                double u_raw = APP_LQR_MEMORY * u_prev + k_th * (roll_meas - ref_tot) + k_q * qf + k_w * omega_abs;
                u = clamp_d(u_raw, -u_cap, u_cap);
                double vel = clamp_d(-lqi_ki * omega_abs, -1.5 / deg, 1.5 / deg);
                double target = ref_c + vel * dt;
                double bnd = clamp_d(target, lo_r, hi_r);
                double step = clamp_d(bnd - ref_c, -(1.5 / deg) * dt, (1.5 / deg) * dt);
                double gd = ref_guard_d(u_raw, ref_tot, step, lower, upper, 0.0, 0.0, 0.6, 0, k_th);
                if (fabs(u - u_raw) < 1e-6) {
                    ref_c += gd;
                }
                u_prev = u;
            } else if (arch == 2) {
                /* C2_Cmd_ESO_RG: replaces Jw/G * dOmega/dt with 1/G * lp2(u_prev) */
                if (!custom_init) {
                    th_s1 = th_s2 = roll_meas; q_s1 = q_s2 = q_raw; u_s1 = u_s2 = u_prev;
                    th_f1 = th_f2 = roll_meas; q_f1 = q_f2 = q_raw; u_f1 = u_f2 = u_prev;
                    custom_init = 1;
                }
                th_s1 += alpha_slow2 * (roll_meas - th_s1); th_s2 += alpha_slow2 * (th_s1 - th_s2);
                q_s1 += alpha_slow2 * (q_raw - q_s1);
                double dq_s = alpha_slow2 * (q_s1 - q_s2); q_s2 += dq_s;
                u_s1 += alpha_slow2 * (u_prev - u_s1); u_s2 += alpha_slow2 * (u_s1 - u_s2);
                double beta_s = th_s2 - APP_EQUILIBRIUM_J_OVER_G * (dq_s / dt) - (1.0 / APP_FAST_G_NOM) * u_s2;

                th_f1 += alpha_fast2 * (roll_meas - th_f1); th_f2 += alpha_fast2 * (th_f1 - th_f2);
                q_f1 += alpha_fast2 * (q_raw - q_f1);
                double dq_f = alpha_fast2 * (q_f1 - q_f2); q_f2 += dq_f;
                u_f1 += alpha_fast2 * (u_prev - u_f1); u_f2 += alpha_fast2 * (u_f1 - u_f2);
                double beta_f = th_f2 - APP_EQUILIBRIUM_J_OVER_G * (dq_f / dt) - (1.0 / APP_FAST_G_NOM) * u_f2;

                blend = fmin(1.0, blend + 2.0 * dt);
                double ref_tot = clamp_d(upright_rad + ref_c, -0.0523598776, 0.0523598776);
                double ff = blend * clamp_d(0.85 * APP_FAST_G_NOM * (ref_tot - beta_f), -0.60, 0.60);
                double u_raw = APP_LQR_MEMORY * u_prev + k_th * (roll_meas - ref_tot) + k_q * qf + k_w * omega_abs
                             + (1.0 - APP_LQR_MEMORY) * ff;
                u = clamp_d(u_raw, -u_cap, u_cap);
                double target = beta_s - upright_rad;
                double bnd = clamp_d(target, lo_r, hi_r);
                double step = clamp_d(bnd - ref_c, -(1.5 / deg) * dt, (1.5 / deg) * dt);
                double gd = ref_guard_d(u_raw, ref_tot, step, lower, upper, beta_f, 0.85 * blend, 0.60, 1, k_th);
                ref_c += gd;
                u_prev = u;
            } else if (arch == 3 || arch == 4) {
                /* C3a (arch=3, 1st-order slow) / C3b (arch=4, 2nd-order 0.415Hz LP2): scalar momentum + 0.5s start hold */
                double p = APP_EQUILIBRIUM_J_OVER_G * q_raw + APP_EQUILIBRIUM_JW_OVER_G * omega_abs;
                if (!custom_init) {
                    th_f1 = th_f2 = roll_meas; p_f1 = p_f2 = p; b_slow = b_s1 = b_s2 = roll_meas;
                    custom_init = 1;
                }
                th_f1 += alpha_fast2 * (roll_meas - th_f1); th_f2 += alpha_fast2 * (th_f1 - th_f2);
                p_f1 += alpha_fast2 * (p - p_f1);
                double dp_f = alpha_fast2 * (p_f1 - p_f2); p_f2 += dp_f;
                double beta_f = th_f2 - (dp_f / dt);
                if (arch == 3) {
                    b_slow += alpha_c3_s * (beta_f - b_slow);
                } else {
                    b_s1 += alpha_c3b * (beta_f - b_s1);
                    b_s2 += alpha_c3b * (b_s1 - b_s2);
                    b_slow = b_s2;
                }

                if (t >= 0.25) blend = fmin(1.0, blend + 2.0 * dt);
                double ref_tot = clamp_d(upright_rad + ref_c, -0.0523598776, 0.0523598776);
                double ff = blend * clamp_d(0.85 * APP_FAST_G_NOM * (ref_tot - beta_f), -0.60, 0.60);
                double u_raw = APP_LQR_MEMORY * u_prev + k_th * (roll_meas - ref_tot) + k_q * qf + k_w * omega_abs
                             + (1.0 - APP_LQR_MEMORY) * ff;
                u = clamp_d(u_raw, -u_cap, u_cap);
                if (t >= 0.50) {
                    double target = b_slow - upright_rad;
                    double bnd = clamp_d(target, lo_r, hi_r);
                    double step = clamp_d(bnd - ref_c, -(1.5 / deg) * dt, (1.5 / deg) * dt);
                    double gd = ref_guard_d(u_raw, ref_tot, step, lower, upper, beta_f, 0.85 * blend, 0.60, 1, k_th);
                    ref_c += gd;
                }
                u_prev = u;
            }
        }
        clipped = fabs(u) >= (u_cap - 1e-6);

        out[0] = fmax(out[0], fabs(rpm));
        out[1] = fmax(out[1], fabs(x[0]) * deg);
        out[2] += dt * (clipped ? 1.0 : 0.0);
        out[12] = fmax(out[12], fabs(u));
        if (arch == 0) {
            out[9] += dt * ((app_balance_debug.equilibrium.flags & APP_EQ_TORQUE_GUARD) != 0);
            out[11] = fmax(out[11], fabs(app_balance_debug.slow_next_rad) * deg);
        } else {
            out[11] = fmax(out[11], fabs(ref_c) * deg);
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
        if (trace && k % 5 == 0) {
            double *r = trace + (k / 5) * 6;
            r[0] = t; r[1] = x[0] * deg; r[2] = rpm; r[3] = u;
            r[4] = (arch == 0 ? app_balance_debug.slow_applied_rad : ref_c) * deg;
            r[5] = (arch == 0 ? app_balance_debug.fast.applied_nm : 0.0);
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
        if (startup_mode) {
            /* Hand holds near +0.187 deg (x0=+0.567 deg -> G*x0 ~ +0.59 Nm), releases smoothly over 0.30..0.45s */
            double hold_frac = t < 0.30 ? 1.0 : (t < 0.45 ? 1.0 - (t - 0.30) / 0.15 : 0.0);
            d_ext = hold_frac * (-0.59 - 0.12 * x[1]);
        }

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
}

/* Open-loop fixed-trajectory noise sensitivity on real CSV telemetry */
void run_fixed_replay(
    int n, const double *theta, const double *q, const double *w_rel, const double *ref,
    int arch, int fast_mode, int fast_profile, double lqi_ki, double *out_u)
{
    const double dt = 0.002, k_th = APP_LQR_ANGLE, k_q = APP_LQR_RATE, k_w = APP_LQR_WHEEL * 1.5;
    if (arch == 0) {
        app_balance_tuning_t c = *app_balance_defaults();
        c.lqr.mode = 2; c.observer.mode = 2; c.filter.mode = 2; c.dynamic.mode = 2;
        c.slow.mode = 2; c.momentum.mode = 1; c.equilibrium.mode = 2;
        c.lqr_wheel_scale = 1.5f; c.lqr_response_scale = 1.0f;
        c.fast_mode = (float)fast_mode; c.fast_profile = (float)fast_profile;
        c.upright_rad = 0.0f;
        app_balance_configure(&c);
        for (int k = 0; k < n; ++k) {
            app_balance_input_t in = {
                .roll_rad = (float)theta[k], .roll_rate_rad_s = (float)q[k],
                .reaction_wheel_speed_rad_s = (float)w_rel[k]
            };
            /* Call update just to advance filters, then reconstruct fixed-ref output as in joint_screen.py */
            (void)app_balance_update(&in, 2U);
            double qf = app_balance_debug.rate_filtered_rad_s;
            double om = w_rel[k] + q[k];
            double ff = (fast_mode == 2) ? clamp_d(app_balance_fast_parameters(&c).gain * APP_FAST_G_NOM *
                         (ref[k] - app_balance_debug.fast.beta_rad), -0.60, 0.60) : 0.0;
            double prev = (k == 0) ? 0.0 : out_u[k - 1];
            double uraw = APP_LQR_MEMORY * prev + k_th * (theta[k] - ref[k]) + k_q * qf + k_w * om + (1.0 - APP_LQR_MEMORY) * ff;
            out_u[k] = clamp_d(uraw, -1.6, 1.6);
        }
        return;
    }
    /* Custom 1=LQI(fast=0), 2=CmdESO, 3=MinMDOB */
    double lp8_r = 0, lp8_o = 0; int lp8_i = 0;
    const double t8 = tan(3.141592653589793 * 8.0 * dt), b8 = t8 / (1.0 + t8), a8 = (1.0 - t8) / (1.0 + t8);
    double u_prev = 0, q1 = 0, q2 = 0, t1 = 0, t2 = 0, u1 = 0, u2 = 0, p1 = 0, p2 = 0;
    const double af = -expm1(-2.0 * 3.141592653589793 * 2.0 * dt);
    int init = 0;
    for (int k = 0; k < n; ++k) {
        double qf = q[k];
        if (lp8_i) qf = b8 * q[k] + b8 * lp8_r + a8 * lp8_o;
        lp8_r = q[k]; lp8_o = qf; lp8_i = 1;
        double om = w_rel[k] + q[k];
        double ff = 0.0;
        if (arch == 2) {
            if (!init) { t1 = t2 = theta[k]; q1 = q2 = q[k]; u1 = u2 = u_prev; init = 1; }
            t1 += af * (theta[k] - t1); t2 += af * (t1 - t2);
            q1 += af * (q[k] - q1); double dq = af * (q1 - q2); q2 += dq;
            u1 += af * (u_prev - u1); u2 += af * (u1 - u2);
            double beta_f = t2 - APP_EQUILIBRIUM_J_OVER_G * (dq / dt) - (1.0 / APP_FAST_G_NOM) * u2;
            ff = clamp_d(0.85 * APP_FAST_G_NOM * (ref[k] - beta_f), -0.60, 0.60);
        } else if (arch == 3 || arch == 4) {
            double p = APP_EQUILIBRIUM_J_OVER_G * q[k] + APP_EQUILIBRIUM_JW_OVER_G * om;
            if (!init) { t1 = t2 = theta[k]; p1 = p2 = p; init = 1; }
            t1 += af * (theta[k] - t1); t2 += af * (t1 - t2);
            p1 += af * (p - p1); double dp = af * (p1 - p2); p2 += dp;
            double beta_f = t2 - (dp / dt);
            ff = clamp_d(0.85 * APP_FAST_G_NOM * (ref[k] - beta_f), -0.60, 0.60);
        }
        (void)lqi_ki;
        double uraw = APP_LQR_MEMORY * u_prev + k_th * (theta[k] - ref[k]) + k_q * qf + k_w * om + (1.0 - APP_LQR_MEMORY) * ff;
        u_prev = clamp_d(uraw, -1.6, 1.6);
        out_u[k] = u_prev;
    }
}

/* Moving handover + jolt + coast-down simulation calling REAL app_moving_bias.c */
void run_moving_jolt_sim(
    const double *a0, const double *b0, const double *e0,
    int use_moving_fixes, double *trace_out)
{
    /* Total 65s at 500 Hz = 32500 steps:
     * 0..10s: stationary equilibrium settle (ext bias +0.16 Nm)
     * 10..40s: moving at -20 rpm with 0.171 Hz half-order disturbance (0.14 Nm amp)
     *          AND at t=25.0s: brief 0.30s chain/ground jolt (-1.1 Nm), rear_rpm dips to -16 rpm
     * 40..65s: rear stop (output off, coast 2.2s from -20 to 0 rpm, then stationary)
     * use_moving_fixes=1: brief_hold (suppress clearing moving window during <0.5s jolt & allow coast update when |rear|>2 rpm & valid)
     */
    app_balance_tuning_t c = *app_balance_defaults();
    c.lqr.mode = 2; c.observer.mode = 2; c.filter.mode = 2; c.dynamic.mode = 2;
    c.slow.mode = 2; c.momentum.mode = 1; c.equilibrium.mode = 2;
    c.lqr_wheel_scale = 1.5f; c.lqr_response_scale = 1.0f;
    c.fast_mode = 2.0f; c.fast_profile = 2.0f; c.equilibrium_moving_mode = 2.0f;
    app_balance_configure(&c);
    app_moving_bias_reset();

    const double dt = 0.002, deg = 57.2957795130823;
    double x[8] = {0}, next[8];
    bool clipped = false, prev_valid = false;
    double ref_prev = 0.0;
    double held_mean = NAN; int held_valid = 0; double jolt_timer = 0.0;

    for (unsigned k = 0; k < 32500U; ++k) {
        double t = k * dt;
        double rpm = (x[2] - x[1]) / 0.10471975511966;
        bool rear_on = (t >= 10.0 && t < 40.0);
        bool jolt = (t >= 17.5 && t < 17.75);
        double rear_rpm = 0.0;
        bool rear_out_en = false;
        if (rear_on) {
            rear_out_en = true;
            rear_rpm = jolt ? -15.5 : (-20.0 + 0.8 * sin(2.0 * 3.14159265 * 0.34 * (t - 10.0)));
        } else if (t >= 40.0 && t < 41.2) {
            rear_out_en = false;
            rear_rpm = -20.0 * (1.0 - (t - 40.0) / 1.2);
        }

        double q_raw = x[1];
        double wrel = x[7];
        bool guarded_bias = clipped || fabs(q_raw) > APP_MOVING_RATE_GATE_RAD_S ||
            (prev_valid && fabs(x[0] - ref_prev) > APP_MOVING_ANGLE_GATE_RAD);

        app_moving_bias_input_t b_in = {
            .rear_enabled = rear_on,
            .rear_output_enabled = rear_out_en,
            .rear_fault = false,
            .rear_valid = true,
            .rear_rpm = (float)rear_rpm,
            .target_rpm = -20.0f,
            .wheel_rad_s = (float)(wrel + q_raw),
            .actual_reference_rad = app_balance_debug.slow_next_rad,
            .guarded = use_moving_fixes ? false : guarded_bias
        };
        app_moving_bias_update(&b_in, &c, 2U);

        bool sel = (app_moving_bias_debug.flags & APP_BIAS_CONTROL_SELECTED) != 0;
        bool cyc = (app_moving_bias_debug.flags & APP_BIAS_CYCLE_VALID) != 0;
        bool upd = app_moving_bias_update_allowed();
        double mean_val = app_moving_bias_debug.mean_rad_s;
        bool fb_valid = rear_out_en;

        if (use_moving_fixes) {
            if (guarded_bias) jolt_timer += dt; else jolt_timer = 0.0;
            if (cyc && isfinite(mean_val)) { held_mean = mean_val; held_valid = 1; }
            /* Fix 1: hold previous two-turn mean across brief <0.5s jolt instead of resetting */
            if (guarded_bias && jolt_timer < 0.50 && held_valid && sel) {
                cyc = true; mean_val = held_mean; upd = false; /* hold integration rate briefly without resetting buffer */
            }
            /* Fix 2: allow continuous coast-down LP update when braking off (t=40..42.2) */
            if (sel && !rear_on && fabs(rear_rpm) > 2.0) {
                fb_valid = true;
            }
        }

        app_balance_input_t in = {
            .roll_rad = (float)x[0], .roll_rate_rad_s = (float)q_raw,
            .reaction_wheel_speed_rad_s = (float)wrel,
            .previous_final_clipped = clipped,
            .moving_reference_selected = sel,
            .moving_mean_valid = cyc,
            .moving_update_allowed = upd,
            .moving_mean_rad_s = (float)mean_val,
            .moving_feedback_valid = fb_valid
        };
        double u = app_balance_update(&in, 2U);
        clipped = fabs(u) >= 1.599999;
        prev_valid = true;
        ref_prev = app_balance_debug.roll_ref_rad;

        app_moving_bias_feedback(&app_balance_debug,
            use_moving_fixes ? (jolt_timer >= 0.50 || clipped) :
            (clipped || (sel && (app_balance_debug.slow_flags & APP_SLOW_MOTION)) ||
             (app_balance_debug.slow_flags & APP_SLOW_SATURATION)));

        if (k % 10 == 0) {
            double *r = trace_out + (k / 10) * 6;
            r[0] = t; r[1] = x[0] * deg; r[2] = rpm; r[3] = u;
            r[4] = app_balance_debug.slow_applied_rad * deg;
            r[5] = app_moving_bias_debug.covered_turns;
        }

        double d_ext = (t >= 10.0 && t < 41.2) ? 0.22 : 0.0;
        if (rear_on) d_ext += 0.14 * sin(2.0 * 3.14159265 * 0.171 * (t - 10.0));
        if (jolt) d_ext -= 1.05 * sin(3.14159265 * (t - 17.5) / 0.25);

        for (unsigned i = 0; i < 8; ++i) {
            next[i] = b0[i] * u + e0[i] * d_ext;
            for (unsigned j = 0; j < 8; ++j) next[i] += a0[i * 8 + j] * x[j];
        }
        memcpy(x, next, sizeof(x));
        x[6] = u;
    }
}
"""


def build_c_kernels(tmp: Path):
    tmp.mkdir(parents=True, exist_ok=True)
    hp = tmp / "reassess_harness.c"
    hp.write_text(HARNESS_C, encoding="utf-8")

    # Kernel 1: standard production MOTOR_TORQUE_LIMIT_NM=1.60
    dll_std = tmp / "kern_std.dll"
    subprocess.run([
        "gcc", "-O2", "-std=c11", "-Wall", "-Wextra",
        f"-I{ROOT / 'User'}", "-shared",
        str(hp),
        str(ROOT / "User/app_balance.c"),
        str(ROOT / "User/app_moving_bias.c"),
        str(ROOT / "User/app_observer.c"),
        str(ROOT / "User/pid.c"),
        "-lm", "-o", str(dll_std),
    ], check=True)

    # Kernel 2: B1b_Torque180 (compiled with -DMOTOR_RUN_ILIMIT_MA=56250U -> 1.80 Nm)
    dll_180 = tmp / "kern_t180.dll"
    subprocess.run([
        "gcc", "-O2", "-std=c11", "-Wall", "-Wextra",
        "-DMOTOR_RUN_ILIMIT_MA=56250U",
        f"-I{ROOT / 'User'}", "-shared",
        str(hp),
        str(ROOT / "User/app_balance.c"),
        str(ROOT / "User/app_moving_bias.c"),
        str(ROOT / "User/app_observer.c"),
        str(ROOT / "User/pid.c"),
        "-lm", "-o", str(dll_180),
    ], check=True)

    # Kernel 3: C4_Prod_P2_Fixed (minimal patch: 0.50s startup eq_candidate hold + 0.25s fast_blend delay)
    bal_src = (ROOT / "User/app_balance.c").read_text(encoding="utf-8")
    bal_c4 = bal_src.replace(
        "static uint32_t eq_moving_age_ms;",
        "static uint32_t eq_moving_age_ms, c4_startup_ms;",
        1,
    ).replace(
        "eq_initialized=false;",
        "eq_initialized=false; c4_startup_ms=0;",
    ).replace(
        "const float dt_s = (float)dt_ms * 0.001f;",
        "const float dt_s = (float)dt_ms * 0.001f;\n    c4_startup_ms += dt_ms;",
        1,
    ).replace(
        "bool held=in->moving_reference_selected || in->identification_active;",
        "bool held=in->moving_reference_selected || in->identification_active || (c4_startup_ms < 250U);",
        1,
    ).replace(
        "eq_candidate+=guarded;\n        e->flags|=APP_EQ_READY|APP_EQ_UPDATING;",
        "if (c4_startup_ms >= 500U) { eq_candidate+=guarded; e->flags|=APP_EQ_READY|APP_EQ_UPDATING; } else { e->flags|=APP_EQ_SETTLING; }",
        1,
    )
    assert bal_c4 != bal_src, "C4 patch mismatch!"
    bal_c4_p = tmp / "app_balance_c4.c"
    bal_c4_p.write_text(bal_c4, encoding="utf-8")
    dll_c4 = tmp / "kern_c4.dll"
    subprocess.run([
        "gcc", "-O2", "-std=c11", "-Wall", "-Wextra",
        f"-I{ROOT / 'User'}", "-shared",
        str(hp),
        str(bal_c4_p),
        str(ROOT / "User/app_moving_bias.c"),
        str(ROOT / "User/app_observer.c"),
        str(ROOT / "User/pid.c"),
        "-lm", "-o", str(dll_c4),
    ], check=True)

    libs = {}
    ptr = ctypes.POINTER(ctypes.c_double)
    for kname, dll_p in [("std", dll_std), ("t180", dll_180), ("c4", dll_c4)]:
        lib = ctypes.CDLL(str(dll_p))
        lib.run_bench_scenario.argtypes = [ptr] * 10
        lib.run_bench_scenario.restype = None
        lib.run_fixed_replay.argtypes = [
            ctypes.c_int, ptr, ptr, ptr, ptr,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_double, ptr,
        ]
        lib.run_fixed_replay.restype = None
        lib.run_moving_jolt_sim.argtypes = [ptr, ptr, ptr, ctypes.c_int, ptr]
        lib.run_moving_jolt_sim.restype = None
        libs[kname] = lib
    return libs


def run_module_c() -> dict:
    print("[Module C] Compiling C kernels and running 7-controller fair benchmark...")
    ptr = ctypes.POINTER(ctypes.c_double)
    models = v2.MODELS
    plants = [v2.plant(m) for m in models]
    shifted = models.copy()
    shifted[:, 0] += 12.0
    shifted[:, 1] += 0.635
    loaded = [v2.plant(m) for m in shifted]
    nom_p = v2.plant(v2.NOM)

    scenes = {
        "hold060": [0, 0, .60, .25, 12, .15, 40, -1, 0, 0, 0, 0, 0, 0, 0, 0],
        "slow_load_release": [0, 0, .60, 2, 12, .15, 40, -1, 0, 0, 0, 0, 0, 0, 0, 0],
        "contact": [0, 0, -.48, .25, 12, .15, 40, -1, -.9, .025, .25, 0, 0, 0, 0, 0],
        "push": [0, 0, 1.3, .025, .225, .025, 25, -1, 0, 0, 0, 0, 0, 0, 0, 0],
        "contact_mass": [0, 0, -.48, .25, 12, .15, 40, -1, -.9, .025, .25, 1, 0, 0, 0, 0],
        "hesitant_mass": [0, 0, -.50, .30, 12, .20, 40, -1, -.45, .04, .20, 1, 0, -.75, .45, .30],
        "contact_delay8": [0, 0, -.48, .25, 12, .15, 40, -1, -.9, .025, .25, 0, 4, 0, 0, 0],
        "contact_empirical": [0, 0, -.48, .25, 12, .15, 40, .014, -.9, .025, .25, 0, 0, 0, 0, 0],
    }

    # Controllers: (kernel_key, cfg[9], label, states_count, budget_group)
    # cfg: [arch, fast_mode, fast_profile, eq_lim_deg, torque_lim, wheel_scale, lqi_ki, startup_mode, upright_deg]
    controllers = {
        "A0_EqOnly": ("std", [0, 0, 0, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Legacy-Ref Only (fast=OFF)", 12, "same_budget"),
        "C0_Prod_P2": ("std", [0, 2, 2, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Current Prod (fast P2)", 18, "same_budget"),
        "C1_LQI_AW": ("std", [1, 0, 0, 1.0, 1.6, 1.5, 1.8e-5, 0, 0.0], "Pure LQI + Anti-Windup", 4, "same_budget"),
        "C2_Cmd_ESO_RG": ("std", [2, 2, 2, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Cmd-Based ESO/DOB + RG", 15, "same_budget"),
        "C3a_Min1st": ("std", [3, 2, 2, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Minimal 5-Obs (1st-Order)", 8, "same_budget"),
        "C3b_MinLP2": ("std", [4, 2, 2, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Minimal 6-Obs (LP2 Slow)", 9, "same_budget"),
        "C4_Prod_P2_Fixed": ("c4", [0, 2, 2, 1.0, 1.6, 1.5, 0.0, 0, 0.0], "Prod P2 + Startup Fix", 19, "same_budget"),
        "B1a_Ref125": ("std", [0, 2, 2, 1.25, 1.6, 1.5, 0.0, 0, 0.0], "Budget Control: Ref +/-1.25deg", 18, "expanded_budget"),
        "B1b_Torque180": ("t180", [0, 2, 2, 1.0, 1.8, 1.5, 0.0, 0, 0.0], "Budget Control: Torque 1.8Nm", 18, "expanded_budget"),
    }

    libs = build_c_kernels(SCRATCH_TMP)
    try:
        # 1. Parity assertion against fast_design/REPORT.md for C0_Prod_P2:
        expected_p2_fails = {
            "hold060": 0, "slow_load_release": 0, "contact": 2, "push": 2,
            "contact_mass": 11, "hesitant_mass": 0, "contact_delay8": 7, "contact_empirical": 3,
        }

        bench_rows = []
        for cname, (kkey, cfg_list, _, _, _) in controllers.items():
            fn = libs[kkey].run_bench_scenario
            cfg_arr = np.array(cfg_list, dtype=float)
            for sname, svec in scenes.items():
                sc_arr = np.array(svec, dtype=float)
                for mi, p in enumerate(plants):
                    out = np.zeros(16, dtype=float)
                    fn(*[v.ctypes.data_as(ptr) for v in (*p, *loaded[mi], cfg_arr, sc_arr, out)], None)
                    bench_rows.append({
                        "controller": cname, "scene": sname, "model": mi,
                        "peak_rpm": float(out[0]), "peak_deg": float(out[1]), "clip_s": float(out[2]),
                        "held_rpm": float(out[3]) if np.isfinite(out[3]) else None,
                        "recovery_s": float(out[5]) if np.isfinite(out[5]) else None,
                        "final_rpm": float(out[7]), "trip_s": float(out[8]),
                        "ref_peak_deg": float(out[11]), "u_peak_nm": float(out[12]),
                    })

        # Verify P2 parity!
        p2_actual_fails = {}
        for sname, exp_fail in expected_p2_fails.items():
            act = sum(r["trip_s"] >= 0 for r in bench_rows if r["controller"] == "C0_Prod_P2" and r["scene"] == sname)
            p2_actual_fails[sname] = act
            assert act == exp_fail, f"Parity mismatch on {sname}: got {act}, expected {exp_fail}"
        print("[Module C] P2 C-kernel parity PASSED (0 mismatches across all 8 scenes)!")

        # Summarize benchmark metrics
        summary_table = {}
        for cname in controllers:
            summary_table[cname] = {}
            for sname in scenes:
                sub = [r for r in bench_rows if r["controller"] == cname and r["scene"] == sname]
                base_sub = [r for r in bench_rows if r["controller"] == "C0_Prod_P2" and r["scene"] == sname]
                fails = sum(r["trip_s"] >= 0 for r in sub)
                common = [(a, b) for a, b in zip(base_sub, sub) if a["trip_s"] < 0 and b["trip_s"] < 0]
                surv = [r for r in sub if r["trip_s"] < 0]
                summary_table[cname][sname] = {
                    "fail_count": fails,
                    "surv_peak_rpm_med": float(np.median([r["peak_rpm"] for r in surv])) if surv else None,
                    "surv_peak_deg_med": float(np.median([r["peak_deg"] for r in surv])) if surv else None,
                    "surv_clip_s_max": float(np.max([r["clip_s"] for r in surv])) if surv else None,
                    "surv_held_rpm_med": float(np.median([r["held_rpm"] for r in surv if r["held_rpm"] is not None])) if any(r["held_rpm"] is not None for r in surv) else None,
                    "vs_C0_common_rpm_pct": float(np.median([100.0 * (b["peak_rpm"] / a["peak_rpm"] - 1.0) for a, b in common])) if common else None,
                    "vs_C0_common_deg_pct": float(np.median([100.0 * (b["peak_deg"] / a["peak_deg"] - 1.0) for a, b in common])) if common else None,
                }

        # 2. Startup Hand-Support Release Scenario (across 255 models + center trace)
        sc_startup = np.array([0.08, 0.0, 0.0, 0.25, 1.0, 0.15, 6.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0], dtype=float)
        startup_results = {}
        startup_traces = {}
        for cname in ("A0_EqOnly", "C0_Prod_P2", "C1_LQI_AW", "C2_Cmd_ESO_RG", "C3a_Min1st", "C3b_MinLP2", "C4_Prod_P2_Fixed"):
            kkey, cfg_list, _, _, _ = controllers[cname]
            cfg_st = list(cfg_list)
            cfg_st[7] = 1.0  # startup_mode=1
            cfg_st[8] = -0.30  # upright_deg=-0.30 matching 50d29b
            cfg_arr = np.array(cfg_st, dtype=float)
            fn = libs[kkey].run_bench_scenario
            st_rows = []
            for mi, p in enumerate(plants):
                out = np.zeros(16, dtype=float)
                fn(*[v.ctypes.data_as(ptr) for v in (*p, *p, cfg_arr, sc_startup, out)], None)
                st_rows.append({"u_peak": float(out[12]), "clip_s": float(out[2]), "rpm_peak": float(out[0]), "trip_s": float(out[8])})
            tr = np.zeros((int(6.0 / 0.01), 6), dtype=float)
            out_nom = np.zeros(16, dtype=float)
            fn(*[v.ctypes.data_as(ptr) for v in (*nom_p, *nom_p, cfg_arr, sc_startup, out_nom)], tr.ctypes.data_as(ptr))
            startup_results[cname] = {
                "fails": sum(r["trip_s"] >= 0 for r in st_rows),
                "models_clipped": sum(r["clip_s"] > 0 for r in st_rows),
                "u_peak_med_nm": float(np.median([r["u_peak"] for r in st_rows])),
                "clip_ms_max": float(np.max([r["clip_s"] * 1e3 for r in st_rows])),
                "rpm_peak_med": float(np.median([r["rpm_peak"] for r in st_rows])),
            }
            if cname in ("C0_Prod_P2", "C3b_MinLP2", "C4_Prod_P2_Fixed"):
                startup_traces[cname] = {
                    "t": tr[:, 0].tolist(), "deg": tr[:, 1].tolist(), "rpm": tr[:, 2].tolist(),
                    "u_nm": tr[:, 3].tolist(), "ref_deg": tr[:, 4].tolist(),
                }

        # 3. Fixed-Trajectory High-Frequency Noise Replay on Real Nov 30 P2_on_baseline (30..80 s)
        p_base = ROOT / "experiments/2026-11-30_fast_profiles/20261130_220703_569970_FAST_P2_on_baseline_0fec67.csv"
        _, db, _ = load_csv(p_base, ["tick", "ms", "roll_rad", "rate_rad_s", "lqr_wheel_rad_s", "lqr_reference_rad", "observer_estimate_rad", "mode"])
        tb = (db["ms"] - db["ms"][0]) * 1e-3
        mb = (db["mode"] == 2) & (tb >= 30.0) & (tb <= 80.0)
        # Reconstruct 500 Hz uniform grid via zero-order or linear interp across the 2.32% dropped ticks (explicitly noted)
        tg = np.arange(db["tick"][mb][0], db["tick"][mb][-1] + 1, dtype=float)
        th_in = np.interp(tg, db["tick"][mb], db["observer_estimate_rad"][mb])
        q_in = np.interp(tg, db["tick"][mb], db["rate_rad_s"][mb])
        wrel_in = np.interp(tg, db["tick"][mb], db["lqr_wheel_rad_s"][mb] - db["rate_rad_s"][mb])
        ref_in = np.interp(tg, db["tick"][mb], db["lqr_reference_rad"][mb])
        n_rep = len(tg)

        def hf_rms(sig: np.ndarray):
            win = np.hanning(len(sig))
            scale = math.sqrt(len(sig) / np.sum(win ** 2))
            S = np.fft.rfft((sig - np.mean(sig)) * win) * scale * math.sqrt(2.0) / len(sig)
            f = np.fft.rfftfreq(len(sig), d=DT)
            rms_all = float(np.sqrt(np.mean((sig - np.mean(sig)) ** 2)))
            rms_8 = float(np.sqrt(np.sum(np.abs(S[f >= 8.0]) ** 2)))
            rms_20 = float(np.sqrt(np.sum(np.abs(S[f >= 20.0]) ** 2)))
            return rms_all, rms_8, rms_20

        noise_replay = {}
        replay_specs = [
            ("A0_EqOnly", "std", 0, 0, 0),
            ("C0_Prod_P2", "std", 0, 2, 2),
            ("C1_LQI_AW", "std", 1, 0, 0),
            ("C2_Cmd_ESO_RG", "std", 2, 2, 2),
            ("C3a_Min1st", "std", 3, 2, 2),
            ("C3b_MinLP2", "std", 4, 2, 2),
            ("C4_Prod_P2_Fixed", "c4", 0, 2, 2),
        ]
        for cname, kkey, ar, fm, fp in replay_specs:
            u_out = np.zeros(n_rep, dtype=float)
            libs[kkey].run_fixed_replay(
                n_rep,
                th_in.ctypes.data_as(ptr), q_in.ctypes.data_as(ptr),
                wrel_in.ctypes.data_as(ptr), ref_in.ctypes.data_as(ptr),
                ar, fm, fp, 1.8e-5, u_out.ctypes.data_as(ptr),
            )
            tot_rms, rms8, rms20 = hf_rms(u_out)
            noise_replay[cname] = {
                "total_ac_rms_mnm": tot_rms * 1e3,
                "hf_ge8hz_rms_mnm": rms8 * 1e3,
                "hf_ge20hz_rms_mnm": rms20 * 1e3,
            }

        # 4. Moving Handover + Chain Jolt + Coast-down C test (C0 vs C4)
        moving_sim = {}
        for tag, fix_flag in [("C0_Prod_Moving", 0), ("C4_Moving_Fixed", 1)]:
            tr_m = np.zeros((3250, 6), dtype=float)
            libs["std"].run_moving_jolt_sim(
                nom_p[0].ctypes.data_as(ptr), nom_p[1].ctypes.data_as(ptr), nom_p[2].ctypes.data_as(ptr),
                fix_flag, tr_m.ctypes.data_as(ptr),
            )
            tm = tr_m[:, 0]
            w_post_jolt = (tm >= 17.5) & (tm <= 39.5)
            w_coast = (tm >= 40.0) & (tm <= 46.0)
            moving_sim[tag] = {
                "post_jolt_rpm_rms": float(np.sqrt(np.mean(tr_m[w_post_jolt, 2] ** 2))),
                "coast_rpm_peak": float(np.max(np.abs(tr_m[w_coast, 2]))),
                "trace": {
                    "t": tr_m[:, 0].tolist(), "deg": tr_m[:, 1].tolist(),
                    "rpm": tr_m[:, 2].tolist(), "u_nm": tr_m[:, 3].tolist(),
                    "ref_deg": tr_m[:, 4].tolist(), "covered_turns": tr_m[:, 5].tolist(),
                },
            }

        return {
            "p2_parity_check": p2_actual_fails,
            "controllers": {k: {"label": v[2], "dynamic_states": v[3], "budget_group": v[4]} for k, v in controllers.items()},
            "scenes": list(scenes.keys()),
            "benchmark_summary": summary_table,
            "startup_hand_release": {"summary": startup_results, "traces": startup_traces},
            "noise_replay_p2_baseline": noise_replay,
            "moving_jolt_coast_sim": moving_sim,
        }
    finally:
        for lib in libs.values():
            _ctypes.FreeLibrary(lib._handle)
        for p in SCRATCH_TMP.glob("*"):
            try:
                p.unlink()
            except OSError:
                pass


# ===========================================================================
# Module D: 4 Publication-Grade Diagnostic Figures (English labels)
# ===========================================================================
def generate_figures(mod_a: dict, mod_b: dict, mod_c: dict) -> None:
    print("[Module D] Generating 4 diagnostic and comparison figures...")
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.titlesize": 10.5,
        "axes.labelsize": 9.5,
        "legend.fontsize": 8.2,
        "figure.dpi": 160,
        "axes.grid": True,
        "grid.alpha": 0.25,
    })

    # ------------------------------------------------------------------
    # Fig 1: Architecture Frequency Decomposition, RHP Zero & Unloading ID
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6))
    bs = mod_b["bode_summary"]
    f = np.array(bs["freqs_hz"])

    ax = axes[0]
    ax.semilogx(f, np.abs(10.0 ** (np.array(bs["L_slow_mag_db"]) / 20.0)), "b-", lw=2, label="Slow LP2 (0.4 Hz, -3dB=0.26Hz)")
    ax.semilogx(f, np.abs(10.0 ** (np.array(bs["L_fast_mag_db"]) / 20.0)), "g--", lw=1.8, label="Fast LP2 (2.0 Hz, -3dB=1.29Hz)")
    ax.semilogx(f, bs["bandpass_fast_mag"], "r-", lw=2.2, label="Fast FF Bandpass 0.85*(Ls - Lf)")
    ax.axvspan(bs["rhp_zero_hz_min"], bs["rhp_zero_hz_max"], color="orange", alpha=0.22, label=f"NMP RHP Zero ({bs['rhp_zero_hz_min']:.2f}-{bs['rhp_zero_hz_max']:.2f} Hz)")
    ax.axvline(bs["rhp_zero_hz_nom"], color="darkorange", ls=":", lw=1.5)
    ax.set_xlim(0.03, 15.0)
    ax.set_ylim(0, 1.08)
    ax.set_xlabel("Frequency [Hz]")
    ax.set_ylabel("Linear Normalized Gain [-]")
    ax.set_title("(a) Dual-Timescale MDOB Spectral Split vs RHP Zero")
    ax.legend(loc="upper right", frameon=True)

    ax = axes[1]
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#17becf"]
    for idx, ev in enumerate(mod_b["unloading_momentum_id"]):
        nf = ev["nominal_fit"]
        tt = np.array(nf["trace_t"])
        ym = np.array(nf["trace_H_meas"])
        yp = np.array(nf["trace_H_pred"])
        # Offset curves lightly or plot residual / normalized Delta Omega
        lbl = f"{ev['dataset']} R{ev['event_idx']}: G={nf['G_eff']:.1f}, R2={nf['r2']:.4f}"
        ax.plot(tt, ym, color=colors[idx], lw=2.0, alpha=0.55)
        ax.plot(tt, yp, color=colors[idx], lw=1.1, ls="--", label=lbl)
    ax.set_xlabel("Time Since +0.45s After Release Onset [s]")
    ax.set_ylabel("Delta Absolute Wheel Speed [rpm]")
    ax.set_title("(b) Free-Unloading Momentum Conservation Fit (8 Events)")
    ax.legend(loc="best", fontsize=7.0)

    ax = axes[2]
    # Plot 255 models (G, J), p21/p22 small-amp centers, vs 8 large-amp unloading points
    ax.scatter(v2.MODELS[:, 1], v2.MODELS[:, 0], c="lightgray", s=16, alpha=0.8, label="Prior 255 Model Family")
    ax.scatter([3.9701, 3.1456], [31.184, 59.935], c="navy", marker="^", s=70, zorder=5, label="p21 / p22 Micro-Amp (0.015 deg)")
    gs_u = [e["nominal_fit"]["G_eff"] for e in mod_b["unloading_momentum_id"]]
    jbs_u = [e["nominal_fit"]["Jb"] for e in mod_b["unloading_momentum_id"]]
    ax.scatter(jbs_u, gs_u, c="crimson", marker="o", s=55, zorder=6, label="8 Unloading Fits (0.2-0.6 deg, Jw=0.00859)")
    # Physical COM-height contours at m=15.8kg
    for h_m, ls in [(0.35, ":"), (0.40, "--"), (0.45, "-.")]:
        ax.axhline(M_BIKE_KG * G_ACCEL * h_m, color="teal", ls=ls, lw=1.1, alpha=0.75)
        ax.text(1.55, M_BIKE_KG * G_ACCEL * h_m + 1.0, f"mgh (h={h_m:.2f}m)", fontsize=7.5, color="teal")
    ax.set_xlabel("Effective Body Roll Inertia Jb [kg*m^2]")
    ax.set_ylabel("Effective Gravity Slope G [Nm/rad]")
    ax.set_title("(c) Micro-Amp Tire Stiffness vs Working-Amp G, Jb")
    ax.set_xlim(1.4, 4.9)
    ax.set_ylim(18, 92)
    ax.legend(loc="lower right", fontsize=7.5)

    fig.tight_layout()
    fig.savefig(OUT / "fig1_architecture_bode_and_identifiability.png")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Fig 2: Hardware Forensics (Startup 50d29b, Moving Jolt a6cccf, CH040, MCU)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(2, 2, figsize=(14.0, 9.2))

    # (a) 50d29b startup hand release
    ax = axes[0, 0]
    sf = mod_a["startup_forensics_50d29b"]["trace"]
    ts = np.array(sf["t"])
    ax.plot(ts, sf["obs_deg"], "k-", lw=1.6, label="Observer Roll [deg]")
    ax.plot(ts, sf["ref_deg"], "b--", lw=1.6, label="LQR Reference [deg]")
    ax.axhline(-0.30, color="gray", ls=":", lw=1.0, label="Manual Trim (-0.30 deg)")
    ax2 = ax.twinx()
    ax2.plot(ts, sf["raw_nm"], "r-", lw=1.4, alpha=0.85, label="LQR Raw Torque [Nm]")
    ax2.plot(sf["tf"], sf["fast_nm"], "m-.", lw=1.5, label="Fast FF Torque [Nm]")
    ax2.axhline(1.60, color="crimson", ls=":", lw=1.1)
    ax.axvspan(mod_a["startup_forensics_50d29b"]["clip_t_start_s"],
               mod_a["startup_forensics_50d29b"]["clip_t_end_s"], color="red", alpha=0.14, label="63-tick Clip (126ms)")
    ax.set_xlabel("Recording Time [s]")
    ax.set_ylabel("Angle [deg]")
    ax2.set_ylabel("Torque [Nm]")
    ax.set_title("(a) 50d29b Startup Hand-Release Dragging Ref to +0.185 deg -> Clip")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.2)

    # (b) a6cccf 122.604s moving shock + two-turn reset
    ax = axes[0, 1]
    mf = mod_a["moving_forensics_a6cccf"]["trace"]
    tm = np.array(mf["t"])
    ax.plot(tm, mf["u_nm"], "r-", lw=1.3, label="Wheel Torque [Nm]")
    ax.plot(tm, np.array(mf["w_rpm"]) / 500.0, "b-", lw=1.2, alpha=0.8, label="Wheel Speed / 500 [krpm]")
    ax_b = ax.twinx()
    ax_b.step(mf["tb"], mf["turns"], "g-", where="post", lw=1.8, label="Bias Covered Turns [rev]")
    ax_b.plot(mf["tm"], np.array(mf["rear_rpm"]) / 10.0, "k:", lw=1.2, label="Rear RPM / 10")
    ax.axvline(122.604, color="crimson", ls="--", lw=1.2)
    ax.set_xlabel("Recording Time [s]")
    ax.set_ylabel("Torque [Nm] / Scaled Wheel")
    ax_b.set_ylabel("Bias Window [rev] / Rear Speed")
    ax.set_ylim(-1.38, 0.88)
    ax_b.set_ylim(-2.5, 2.75)
    ax.set_title("(b) MOVE_on_20 (a6cccf) 122.6s Jolt Clears 2-Turn History")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax_b.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", ncol=2, fontsize=6.9, frameon=True)

    # (c) CH040 Euler update rate vs Observer effective bandwidth
    ax = axes[1, 0]
    auds = mod_a["log_audits"][4:]  # 2026-11-29 & 2026-11-30 logs
    names_c = [a["name"].replace("1130_", "") for a in auds]
    x_c = np.arange(len(auds))
    w_bar = 0.36
    ax.bar(x_c - w_bar / 2, [a["imu_roll_chg_frac"] * 100.0 for a in auds], width=w_bar, color="#4c72b0", label="Roll Change Rate [%] (500Hz ticks)")
    ax.bar(x_c + w_bar / 2, [a["obs_effective_hz"] * 100.0 for a in auds], width=w_bar, color="#dd8452", label="Obs Effective fc x100 [Hz] (Nom=60)")
    ax.axhline(60.0, color="crimson", ls="--", lw=1.2, label="Nominal Observer 0.60 Hz (x100)")
    ax.set_xticks(x_c)
    ax.set_xticklabels(names_c, rotation=32, ha="right", fontsize=7.3)
    ax.set_ylabel("Update % / Scaled fc [0.01 Hz]")
    ax.set_title("(c) CH040 Euler Hold Rate Collapses True Observer Bandwidth")
    ax.legend(loc="upper left", fontsize=7.5)

    # (d) MCU DWT work time, UART throughput, RAM breakdown
    ax = axes[1, 1]
    cats = [
        f"CPU TIM7 Max\n({max(a['work_max_us'] for a in auds):.0f}/2000 us)",
        f"UART 921.6k Load\n({mod_a['uart_budget']['total_bytes_per_s']/1e3:.1f}/92.2 KB/s)",
        f"Static SRAM Used\n({mod_a['memory_map']['static_used_b']/1024:.1f}/128 KB)",
        f"capture.samples\n({mod_a['memory_map']['capture_samples_b']/1024:.1f}/128 KB)",
    ]
    pcts = [
        max(a["work_duty_pct"] for a in auds),
        mod_a["uart_budget"]["utilization_pct"],
        100.0 * mod_a["memory_map"]["static_used_b"] / mod_a["memory_map"]["ram_total_b"],
        100.0 * mod_a["memory_map"]["capture_samples_b"] / mod_a["memory_map"]["ram_total_b"],
    ]
    bar_cols = ["#2ca02c", "#d62728", "#ff7f0e", "#9467bd"]
    bars = ax.barh(np.arange(len(cats)), pcts, color=bar_cols, height=0.55)
    ax.axvline(100.0, color="black", ls="--", lw=1.2)
    for b, v in zip(bars, pcts):
        ax.text(v + 1.5, b.get_y() + b.get_height() / 2, f"{v:.1f}%", va="center", fontsize=8.5, fontweight="bold")
    ax.set_yticks(np.arange(len(cats)))
    ax.set_yticklabels(cats, fontsize=8.2)
    ax.set_xlim(0, 118)
    ax.set_xlabel("Budget Utilization [%]")
    ax.set_title("(d) STM32G474 Real-Time CPU, UART & SRAM Budgets")

    fig.tight_layout()
    fig.savefig(OUT / "fig2_hardware_forensics_startup_moving_mcu.png")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Fig 3: Fair 9-Variant Benchmark + Startup Fix + Complexity Pareto
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 9.4))
    bm = mod_c["benchmark_summary"]
    c_order = ["A0_EqOnly", "C0_Prod_P2", "C1_LQI_AW", "C2_Cmd_ESO_RG", "C3a_Min1st", "C3b_MinLP2", "C4_Prod_P2_Fixed", "B1a_Ref125", "B1b_Torque180"]
    short_n = ["A0\nEqOnly", "C0\nProdP2", "C1\nLQI", "C2\nCmdESO", "C3a\n1st5", "C3b\nLP2_6", "C4\nP2Fix", "B1a\nRef1.25*", "B1b\nU1.8*"]
    hard_scenes = ["contact", "push", "contact_mass", "hesitant_mass", "contact_delay8", "contact_empirical"]

    ax = axes[0, 0]
    x = np.arange(len(c_order))
    w = 0.13
    sc_cols = ["#1f77b4", "#ff7f0e", "#d62728", "#9467bd", "#8c564b", "#2ca02c"]
    for i, sname in enumerate(hard_scenes):
        vals = [bm[c][sname]["fail_count"] for c in c_order]
        ax.bar(x + (i - 2.5) * w, vals, width=w, color=sc_cols[i], label=sname)
    ax.axvline(6.5, color="black", ls="--", lw=1.2)
    ax.set_ylim(0, 228)
    ax.text(6.62, 185, "*Expanded\nBudget", fontsize=7.6, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(short_n, fontsize=7.6)
    ax.set_ylabel("Failed Models out of 255")
    ax.set_title("(a) 255-Model Stress Failures (Same Budget vs Expanded Budget*)")
    ax.legend(loc="upper left", ncol=2, fontsize=7.1, frameon=True)

    # (b) Transient Peak RPM vs Baseline >=8Hz Torque Noise Pareto (7 same-budget archs)
    ax = axes[0, 1]
    same_c = ["A0_EqOnly", "C0_Prod_P2", "C1_LQI_AW", "C2_Cmd_ESO_RG", "C3a_Min1st", "C3b_MinLP2", "C4_Prod_P2_Fixed"]
    nr = mod_c["noise_replay_p2_baseline"]
    markers = ["s", "o", "X", "^", "v", "D", "*"]
    p_cols = ["gray", "navy", "crimson", "darkorange", "purple", "teal", "forestgreen"]
    sizes = [110, 180, 115, 115, 95, 85, 70]
    for idx, c in enumerate(same_c):
        hf8 = nr[c]["hf_ge8hz_rms_mnm"]
        pk_rpm = bm[c]["contact_mass"]["surv_peak_rpm_med"]
        fails_m = bm[c]["contact_mass"]["fail_count"]
        fc = "none" if c == "C0_Prod_P2" else p_cols[idx]
        ec = p_cols[idx]
        lw_m = 2.0 if c == "C0_Prod_P2" else 0.8
        ax.scatter(hf8, pk_rpm, s=sizes[idx], marker=markers[idx], facecolors=fc, edgecolors=ec, linewidths=lw_m, zorder=5 + idx,
                   label=f"{c} (fail={fails_m}/255)")
    ax.annotate("C0 / C3a / C3b / C4\ncluster (~1.76 mNm, ~1233 rpm)",
                xy=(nr["C0_Prod_P2"]["hf_ge8hz_rms_mnm"], bm["C0_Prod_P2"]["contact_mass"]["surv_peak_rpm_med"]),
                xytext=(1.50, 1295), arrowprops=dict(arrowstyle="->", lw=1.0, color="navy"), fontsize=7.6)
    ax.set_xlabel("Fixed-Traj >=8 Hz Torque Noise on Real P2 Baseline [mNm RMS]")
    ax.set_ylabel("contact_mass Surviving Peak RPM Median [rpm]")
    ax.set_title("(b) Transient Attenuation vs High-Freq Noise Tradeoff")
    ax.legend(loc="center left", fontsize=7.2)

    # (c) Startup Hand-Support Release Traces
    ax = axes[1, 0]
    st_tr = mod_c["startup_hand_release"]["traces"]
    t_st = np.array(st_tr["C0_Prod_P2"]["t"])
    ax.plot(t_st, st_tr["C0_Prod_P2"]["u_nm"], "r-", lw=1.8, label=f"C0 Prod P2 (clip={mod_c['startup_hand_release']['summary']['C0_Prod_P2']['clip_ms_max']:.0f}ms max)")
    ax.plot(t_st, st_tr["C3b_MinLP2"]["u_nm"], "c--", lw=1.6, label=f"C3b Minimal LP2 (clip={mod_c['startup_hand_release']['summary']['C3b_MinLP2']['clip_ms_max']:.0f}ms)")
    ax.plot(t_st, st_tr["C4_Prod_P2_Fixed"]["u_nm"], "g-", lw=1.7, label=f"C4 Prod P2 + Hold (clip={mod_c['startup_hand_release']['summary']['C4_Prod_P2_Fixed']['clip_ms_max']:.0f}ms)")
    ax.axhline(1.60, color="k", ls=":", lw=1.0)
    ax.axhline(-1.60, color="k", ls=":", lw=1.0)
    ax.set_xlim(0.0, 2.5)
    ax.set_xlabel("Time From Balance Entry [s]")
    ax.set_ylabel("Command Torque [Nm]")
    ax.set_title("(c) Startup Hand-Support Release (Nominal Plant, +0.187 deg Start)")
    ax.legend(loc="lower right", fontsize=7.5)

    # (d) Dynamic State Count vs Total Stress Failures
    ax = axes[1, 1]
    for idx, c in enumerate(same_c):
        st_cnt = mod_c["controllers"][c]["dynamic_states"]
        tot_fail = sum(bm[c][s]["fail_count"] for s in hard_scenes)
        ax.scatter(st_cnt, tot_fail, s=110, marker=markers[idx], color=p_cols[idx], label=f"{c} ({st_cnt} st, {tot_fail} sum fails)")
    ax.set_xlabel("Core Controller Dynamic States (Excluding Unused Legacy Loops)")
    ax.set_ylabel("Sum of Failed Runs Across 6 Stress Suites (max 1530)")
    ax.set_title("(d) Architectural Minimalism vs Worst-Case Robustness")
    ax.legend(loc="upper right", fontsize=7.3)

    fig.tight_layout()
    fig.savefig(OUT / "fig3_fair_controller_comparison.png")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Fig 4: Moving Dynamics, RHP Crossing, Turning Lean & Moving Fix Sim
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6))

    ax = axes[0]
    mfr = mod_b["moving_freq_response"]
    fm = np.array(mfr["freqs_hz"])
    ax.plot(fm, mfr["theta_deg_per_nm"], "b-", lw=2, label="Body Lean |Theta/d| [deg/Nm]")
    ax.axvline(mod_b["bode_summary"]["rhp_zero_hz_nom"], color="darkorange", ls=":", lw=1.4, label="RHP Zero f_rhp (0.69 Hz)")
    ax.axvline(0.171, color="green", ls="--", lw=1.3, label="20 rpm Half-Order (0.171 Hz)")
    ax.axvline(0.242, color="purple", ls="--", lw=1.3, label="30 rpm Half-Order (0.242 Hz)")
    ax2 = ax.twinx()
    ax2.plot(fm, mfr["wheel_rpm_per_nm"], "r-", lw=1.8, alpha=0.85, label="Wheel Speed |Omega/d| [rpm/Nm]")
    ax.set_xlabel("Periodic Disturbance Frequency [Hz]")
    ax.set_ylabel("Body Lean Sensitivity [deg/Nm]", color="b")
    ax2.set_ylabel("Wheel Speed Sensitivity [rpm/Nm]", color="r")
    ax.set_title("(a) Closed-Loop Moving Periodic Sensitivity vs f_RHP")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=6.9)

    ax = axes[1]
    R_grid = np.linspace(1.5, 10.0, 100)
    for v_ms, col in [(0.5, "#1f77b4"), (1.0, "#ff7f0e"), (1.5, "#d62728"), (2.0, "#9467bd")]:
        lean = np.degrees(np.arctan((v_ms ** 2) / (G_ACCEL * R_grid)))
        ax.plot(R_grid, lean, color=col, lw=2, label=f"v = {v_ms:.1f} m/s")
    ax.axhline(1.0, color="black", ls="--", lw=1.4, label="equilibrium.limit_deg = 1.0 deg")
    ax.set_xlabel("Turn Radius R [m]")
    ax.set_ylabel("Centrifugal Lean Angle arctan(v^2/gR) [deg]")
    ax.set_ylim(0, 4.5)
    ax.set_title("(b) Turning Lean Demand vs +/-1 deg Reference Cap")
    ax.legend(loc="upper right", fontsize=7.5)

    ax = axes[2]
    ms0 = mod_c["moving_jolt_coast_sim"]["C0_Prod_Moving"]["trace"]
    ms4 = mod_c["moving_jolt_coast_sim"]["C4_Moving_Fixed"]["trace"]
    ax.plot(ms0["t"], ms0["rpm"], "r-", lw=1.3, alpha=0.85, label="C0 Current (Jolt clears turns, Coast frozen)")
    ax.plot(ms4["t"], ms4["rpm"], "g--", lw=1.5, alpha=0.90, label="C4 Minimal Fix (Hold brief jolt, Coast updates)")
    ax.axvspan(17.5, 17.75, color="orange", alpha=0.22, label="0.25s Jolt (-1.05 Nm)")
    ax.axvspan(40.0, 42.2, color="gray", alpha=0.18, label="Rear Stop Coast")
    ax.set_xlim(10.0, 48.0)
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Reaction Wheel Speed [rpm]")
    ax.set_title("(c) Moving Jolt & Coast-Down Transition (C0 vs C4)")
    ax.legend(loc="lower right", fontsize=7.1)

    fig.tight_layout()
    p4 = OUT / "fig4_moving_dynamics_and_fixes.png"
    p4.unlink(missing_ok=True)
    fig.savefig(p4)
    plt.close(fig)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    mod_a = run_module_a()
    mod_b = run_module_b()
    mod_c = run_module_c()

    out_obj = {
        "module_a_hardware_audit": mod_a,
        "module_b_theory_and_identification": mod_b,
        "module_c_fair_benchmark": mod_c,
    }
    (OUT / "reassessment_metrics.json").write_text(
        json.dumps(clean_json(out_obj), indent=2, allow_nan=False), encoding="utf-8"
    )
    generate_figures(mod_a, mod_b, mod_c)
    print("DONE! Outputs saved to", OUT)


if __name__ == "__main__":
    main()
