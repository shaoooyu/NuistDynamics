"""Analyze balance-controller stream logs and produce a machine-readable report.

This tool is intentionally separate from analyze_debug.py.  It keeps valid
rows so that balance-specific diagnostics can be calculated while malformed
rows are skipped and reported.  The stream is decimated (normally 100 Hz),
so spectral results are diagnostic only and should be confirmed with a 500 Hz
finite capture.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

try:
    import numpy as np
except ImportError:  # pragma: no cover - the firmware repo does not require numpy
    np = None


FLOAT_COLUMNS = {
    "roll_rad", "rate_rad_s", "wheel_rpm", "torque_cmd_nm",
    "roll_ref_rad", "rate_ref_rad_s",
}
REQUIRED = {
    "tick", "ms", "cycles", "period_cycles", "work_cycles", "imu_seq",
    "imu_age_cycles", "motor_age_ms", "mode", "faults", "flags", "roll_rad",
    "rate_rad_s", "wheel_rpm", "torque_cmd_nm", "roll_ref_rad",
    "rate_ref_rad_s", "iq_cmd_ma", "iq_ma", "foc_status", "ilimit_ma",
    "tx_seq", "ack_seq",
}
MODES = {0: "STOP", 1: "ARMING", 2: "BALANCE", 3: "FAULT", 4: "PREPARING"}


def finite(values):
    return all(math.isfinite(float(x)) for x in values)


def stats(rows, key, scale=1.0):
    values = [float(row[key]) * scale for row in rows]
    if not values:
        return {"n": 0}
    mean = sum(values) / len(values)
    variance = sum((x - mean) ** 2 for x in values) / len(values)
    return {
        "n": len(values), "mean": mean, "std": math.sqrt(variance),
        "min": min(values), "max": max(values), "p2p": max(values) - min(values),
    }


def parse_header(lines):
    stream = next((line for line in lines if line.startswith("# debug_stream_v1 ")), None)
    if stream is None:
        raise ValueError("missing # debug_stream_v1 header")
    meta = dict(token.split("=", 1) for token in stream.split()[2:])
    config = {}
    for line in lines:
        if line.startswith(("# motor_config ", "# tuning ")):
            section = line.split()[1]
            config[section] = dict(token.split("=", 1) for token in line.split()[2:])
    if set(config) != {"motor_config", "tuning"}:
        raise ValueError("missing # motor_config or # tuning header")
    return meta, config


def parse_capture(path):
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    meta, config = parse_header(lines)
    header = None
    rows, rejected = [], []
    footer = None
    for number, line in enumerate(lines, 1):
        if line.startswith("tick,"):
            header = line.split(",")
            continue
        if line.startswith("# stream_end "):
            footer = dict(token.split("=", 1) for token in line.split()[2:])
            continue
        if not line or line.startswith("#"):
            continue
        if header is None:
            rejected.append({"line": number, "reason": "sample before CSV header"})
            continue
        try:
            values = next(csv.reader([line]))
            if len(values) != len(header):
                raise ValueError(f"expected {len(header)} fields, got {len(values)}")
            row = dict(zip(header, values))
            if not REQUIRED.issubset(row):
                raise ValueError("missing required column")
            for key in row:
                row[key] = float(row[key]) if key in FLOAT_COLUMNS else int(row[key])
            if not finite(row[key] for key in FLOAT_COLUMNS):
                raise ValueError("non-finite measurement")
            if row["mode"] not in MODES or row["flags"] > 255:
                raise ValueError("invalid mode or flags")
            rows.append(row)
        except (ValueError, csv.Error) as exc:
            rejected.append({"line": number, "reason": str(exc)})
    if not rows:
        raise ValueError("no valid sample rows")
    return meta, config, rows, footer, rejected


def peak_frequencies(rows, key, sample_s):
    if np is None or len(rows) < 32:
        return []
    x = np.asarray([float(row[key]) for row in rows], dtype=float)
    if not np.all(np.isfinite(x)):
        return []
    t = np.asarray([float(row["ms"]) for row in rows], dtype=float) / 1000.0
    dt = np.diff(t)
    if len(dt) == 0 or abs(float(np.median(dt)) - sample_s) > sample_s * 0.1:
        return []
    x = x - np.polyval(np.polyfit(t, x, 1), t)
    window = np.hanning(len(x))
    magnitude = np.abs(np.fft.rfft(x * window))
    frequencies = np.fft.rfftfreq(len(x), sample_s)
    magnitude[0] = 0.0
    candidates = np.argsort(magnitude)[::-1]
    answer = []
    for index in candidates:
        frequency = float(frequencies[index])
        if frequency <= 0.05:
            continue
        if any(abs(frequency - item["hz"]) < max(0.05, frequency / len(x) * 2) for item in answer):
            continue
        answer.append({"hz": frequency, "magnitude": float(magnitude[index])})
        if len(answer) == 5:
            break
    return answer


def current_lag(rows, sample_s, max_lag=25):
    if np is None or len(rows) < max_lag + 10:
        return {"available": False}
    command = np.asarray([float(row["iq_cmd_ma"]) for row in rows], dtype=float)
    measured = np.asarray([float(row["iq_ma"]) for row in rows], dtype=float)
    result = []
    for lag in range(max_lag + 1):
        a, b = command[:-lag or None], measured[lag:]
        error = b - a
        result.append({"lag_samples": lag, "lag_s": lag * sample_s,
                       "rmse_ma": float(np.sqrt(np.mean(error * error)))})
    best = min(result, key=lambda item: item["rmse_ma"])
    return {"available": True, "best": best, "tested": result,
            "note": "diagnostic only; stream current feedback is delayed and decimated"}


def build_report(meta, config, rows, footer, rejected, bin_s):
    active = [row for row in rows if row["mode"] == 2 and row["flags"] & 128]
    if not active:
        active = [row for row in rows if row["mode"] == 2]
    start_ms = active[0]["ms"] if active else rows[0]["ms"]
    tuning = config["tuning"]
    torque_limit = float(tuning.get("rate_limit_nm", "nan"))
    report = {
        "source": None,
        "metadata": meta,
        "configuration": config,
        "quality": {"valid_rows": len(rows), "rejected_rows": len(rejected),
                     "rejected": rejected[:20], "footer": footer},
        "duration_s": (rows[-1]["ms"] - rows[0]["ms"]) / 1000.0,
        "active_rows": len(active),
        "active_duration_s": ((active[-1]["ms"] - start_ms) / 1000.0 if active else 0.0),
        "active": {
            "roll_deg": stats(active, "roll_rad", 180.0 / math.pi),
            "roll_ref_deg": stats(active, "roll_ref_rad", 180.0 / math.pi),
            "rate_deg_s": stats(active, "rate_rad_s", 180.0 / math.pi),
            "rate_ref_rad_s": stats(active, "rate_ref_rad_s"),
            "wheel_rpm": stats(active, "wheel_rpm"),
            "torque_nm": stats(active, "torque_cmd_nm"),
            "iq_cmd_a": stats(active, "iq_cmd_ma", 0.001),
            "iq_measured_a": stats(active, "iq_ma", 0.001),
        },
        "saturation": {
            "torque_count": sum(abs(row["torque_cmd_nm"]) >= torque_limit - 1e-6 for row in active)
            if math.isfinite(torque_limit) and torque_limit > 0 else None,
            "torque_limit_nm": torque_limit,
            "torque_fraction": (sum(abs(row["torque_cmd_nm"]) >= torque_limit - 1e-6 for row in active) / len(active)
                                if active and math.isfinite(torque_limit) and torque_limit > 0 else None),
            "roll_reference_limit_count": sum(abs(row["roll_ref_rad"]) >= float(tuning["ref_limit_rad"]) - 1e-6 for row in active),
            "rate_reference_limit_count": sum(abs(row["rate_ref_rad_s"]) >= float(tuning["roll_limit_rad_s"]) - 1e-6 for row in active),
        },
        "bins": [],
        "spectral_peaks": {},
        "current_tracking": current_lag(
            active,
            float(meta.get("control_period_ms", "2")) * int(meta.get("divider", "1")) / 1000.0,
        ),
    }
    if active:
        bin_count = math.ceil(report["active_duration_s"] / bin_s)
        for index in range(bin_count):
            begin = index * bin_s
            group = [row for row in active if begin <= (row["ms"] - start_ms) / 1000.0 < begin + bin_s]
            if group:
                report["bins"].append({
                    "start_s": begin, "end_s": begin + bin_s, "rows": len(group),
                    "roll_deg": stats(group, "roll_rad", 180.0 / math.pi),
                    "rate_deg_s": stats(group, "rate_rad_s", 180.0 / math.pi),
                    "wheel_rpm": stats(group, "wheel_rpm"),
                    "torque_nm": stats(group, "torque_cmd_nm"),
                })
        sample_s = float(meta.get("control_period_ms", "2")) * int(meta.get("divider", "1")) / 1000.0
        for key in ("roll_rad", "rate_rad_s", "wheel_rpm", "torque_cmd_nm"):
            report["spectral_peaks"][key] = peak_frequencies(active, key, sample_s)
    return report


def write_plot(path, rows, report):
    if np is None:
        return False
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    active = [row for row in rows if row["mode"] == 2 and row["flags"] & 128]
    if not active:
        return False
    t = np.asarray([(row["ms"] - active[0]["ms"]) / 1000.0 for row in active])
    deg = 180.0 / math.pi
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
    axes[0].plot(t, [row["roll_rad"] * deg for row in active], label="roll")
    axes[0].plot(t, [row["roll_ref_rad"] * deg for row in active], label="roll ref", alpha=.8)
    axes[0].set_ylabel("deg"); axes[0].legend(); axes[0].grid(alpha=.2)
    axes[1].plot(t, [row["rate_rad_s"] * deg for row in active], label="roll rate")
    axes[1].plot(t, [row["rate_ref_rad_s"] * deg for row in active], label="rate ref", alpha=.8)
    axes[1].set_ylabel("deg/s"); axes[1].legend(); axes[1].grid(alpha=.2)
    axes[2].plot(t, [row["wheel_rpm"] for row in active], color="tab:orange")
    axes[2].set_ylabel("wheel rpm"); axes[2].grid(alpha=.2)
    axes[3].plot(t, [row["torque_cmd_nm"] for row in active], label="torque Nm")
    iq_ma_per_nm = float(report["configuration"]["motor_config"].get("iq_ma_per_nm", "31250"))
    axes[3].plot(t, [row["iq_cmd_ma"] / iq_ma_per_nm for row in active],
                 label=f"iq cmd / {iq_ma_per_nm:g}", alpha=.7)
    axes[3].set_ylabel("Nm"); axes[3].set_xlabel("s"); axes[3].legend(); axes[3].grid(alpha=.2)
    fig.savefig(path, dpi=160)
    plt.close(fig)
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--out-dir", type=Path,
                        help="Output directory; raw/<name>.csv defaults to analysis/<name> in the same experiment")
    parser.add_argument("--bin-s", type=float, default=5.0)
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args(argv)
    if args.bin_s <= 0:
        parser.error("--bin-s must be positive")
    try:
        meta, config, rows, footer, rejected = parse_capture(args.capture)
        report = build_report(meta, config, rows, footer, rejected, args.bin_s)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Invalid capture: {exc}\n")
    if args.out_dir is not None:
        output = args.out_dir
    elif args.capture.parent.name == "raw":
        output = args.capture.parent.parent / "analysis" / args.capture.stem
    else:
        output = args.capture.parent / f"{args.capture.stem}_balance_analysis"
    output.mkdir(parents=True, exist_ok=True)
    report["source"] = str(args.capture)
    json_path = output / "summary.json"
    json_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    plot_path = output / "overview.png"
    plotted = False if args.no_plot else write_plot(plot_path, rows, report)
    print(json.dumps({"summary": str(json_path), "plot": str(plot_path) if plotted else None,
                      "valid_rows": len(rows), "rejected_rows": len(rejected),
                      "active_rows": report["active_rows"],
                      "spectral_peaks": report["spectral_peaks"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
