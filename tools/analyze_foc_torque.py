"""Analyze app_foc_test calibration CSV. No serial port or motor commands.

Standard library for fitting/reporting; --plot requires matplotlib.
Iq is the driver's measured current, not bus current. Inertia is kg*m^2.
"""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import statistics


COLUMNS = "ms,rx_count,stage,target_ma,iq_ma,id_ma,rpm_x10,sequence,flags".split(",")
VOLTAGE_COLUMNS = "ms,rx_count,stage,target_ma,iq_ma,vq_mv,vbus_mv,rpm_x10,sequence,flags".split(",")
RAD_PER_RPM = 2 * math.pi / 60


def metadata(line):
    return dict(token.split("=", 1) for token in line.split() if "=" in token)


def read_capture(text):
    """Accept surrounding status text, but require exactly one complete block."""
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    starts = [i for i, line in enumerate(lines) if line.startswith(("# foc_cal_v1 ", "# foc_cal_v2 "))]
    ends = [i for i, line in enumerate(lines) if line.startswith("# foc_cal_end ")]
    if len(starts) != 1 or len(ends) != 1 or ends[0] <= starts[0]:
        raise ValueError("Save exactly one complete # foc_cal_v1/v2 ... # foc_cal_end block")
    block = lines[starts[0]:ends[0] + 1]
    if len(block) < 4 or not block[1].startswith("# result "):
        raise ValueError("Missing result metadata")
    meta = metadata(block[0]) | metadata(block[1])
    reader = csv.DictReader(io.StringIO("\n".join(block[2:-1])))
    voltage = block[0].startswith("# foc_cal_v2 ")
    if reader.fieldnames != (VOLTAGE_COLUMNS if voltage else COLUMNS):
        raise ValueError("Unexpected CSV columns")
    rows = []
    for row in reader:
        if None in row or None in row.values():
            raise ValueError("Malformed CSV row (possibly interleaved UART text)")
        rows.append({key: int(value) for key, value in row.items()})
    if not rows or len(rows) != int(meta["samples"]) or len(rows) != int(metadata(block[-1])["samples"]):
        raise ValueError("Empty, truncated or inconsistent capture")
    for row in rows:
        if not 0 <= row["ms"] <= 6000 or row["stage"] not in (0, 1, 2, 255):
            raise ValueError("Invalid time or stage")
        if not 0 <= row["sequence"] <= 65535 or not 0 <= row["flags"] <= 65535:
            raise ValueError("Invalid sequence/flags")
        if not -32768 <= row["target_ma"] <= 32767 or not -65536 <= row["iq_ma"] <= 65534:
            raise ValueError("Invalid current")
        if voltage:
            if not -32768 <= row["vq_mv"] <= 32767 or not 0 <= row["vbus_mv"] <= 65535:
                raise ValueError("Invalid voltage")
        elif not -65536 <= row["id_ma"] <= 65534:
            raise ValueError("Invalid current")
        if row["stage"] != 255:
            expected = int(meta["current_ma"]) if row["stage"] == 1 else 0
            if row["target_ma"] != expected:
                raise ValueError("Stage/target disagrees with capture metadata")
    for a, b in zip(rows, rows[1:]):
        if b["ms"] < a["ms"] or ((b["rx_count"] - a["rx_count"]) & 0xffffffff) != 1:
            raise ValueError("Missing, repeated or reordered capture rows")
    return meta, rows


def slope_fit(rows):
    times = [r["ms"] / 1000 for r in rows]
    speeds = [r["rpm_x10"] * 0.1 * RAD_PER_RPM for r in rows]
    mt, mw = statistics.mean(times), statistics.mean(speeds)
    sxx = sum((t - mt) ** 2 for t in times)
    if sxx <= 0 or len(rows) < 3:
        raise ValueError("Not enough distinct sample times")
    slope = sum((t - mt) * (w - mw) for t, w in zip(times, speeds)) / sxx
    residual = sum((w - mw - slope * (t - mt)) ** 2 for t, w in zip(times, speeds))
    syy = sum((w - mw) ** 2 for w in speeds)
    return slope, math.sqrt(residual / (len(rows) - 2) / sxx), 1 - residual / syy if syy else 1.0


def time_mean(rows, key):
    span = rows[-1]["ms"] - rows[0]["ms"]
    return sum((a[key] + b[key]) * 0.5 * (b["ms"] - a["ms"])
               for a, b in zip(rows, rows[1:])) / span


def fit_windows(rows, stage, inertia, trim_ms, window_ms, min_rpm):
    segment = [r for r in rows if r["stage"] == stage]
    if not segment:
        return []
    first, last = segment[0]["ms"] + trim_ms, segment[-1]["ms"] - trim_ms
    fits = []
    # Overlapping windows visualize variation; they are NOT independent repeats.
    for start in range(first, last - window_ms + 1, 50):
        sample = [r for r in segment if start <= r["ms"] <= start + window_ms]
        if len(sample) < 20 or sample[-1]["ms"] - sample[0]["ms"] < window_ms * 0.9:
            continue
        if any(b["ms"] - a["ms"] > 10 for a, b in zip(sample, sample[1:])):
            continue
        if min(abs(r["rpm_x10"]) for r in sample) < min_rpm * 10:
            continue
        if min(r["rpm_x10"] for r in sample) * max(r["rpm_x10"] for r in sample) <= 0:
            continue
        alpha, se, r2 = slope_fit(sample)
        iq = time_mean(sample, "iq_ma") / 1000
        torque = inertia * alpha
        fits.append({
            "stage": stage, "start_ms": sample[0]["ms"], "end_ms": sample[-1]["ms"],
            "samples": len(sample), "rpm": time_mean(sample, "rpm_x10") / 10,
            "alpha_rad_s2": alpha, "slope_se": se, "speed_r2": r2,
            "iq_a": iq,
            **({"vq_v": time_mean(sample, "vq_mv") / 1000,
                "vbus_v": time_mean(sample, "vbus_mv") / 1000} if "vq_mv" in sample[0]
               else {"id_a": time_mean(sample, "id_ma") / 1000}),
            "net_torque_nm": torque,
            "net_nm_per_a": torque / iq if abs(iq) >= 0.1 else None,
        })
    return fits


def analyze(meta, rows, inertia=0.006632096, trim_ms=100, window_ms=200,
            min_rpm=10.0, match_rpm=5.0):
    if not math.isfinite(inertia) or inertia <= 0:
        raise ValueError("Inertia must be finite and positive, in kg*m^2")
    if trim_ms < 0 or window_ms < 50 or not math.isfinite(min_rpm) or min_rpm <= 0:
        raise ValueError("Invalid fitting window/low-speed exclusion")
    if not math.isfinite(match_rpm) or match_rpm <= 0:
        raise ValueError("Speed matching tolerance must be finite and positive")
    warnings = []
    if meta.get("reason") != "completed" or meta.get("stop_ok") != "1":
        warnings.append("Run did not finish normally with STOP confirmed: no calibration fit is accepted.")
    valid, previous_seq, previous_stage = [], None, 0
    for row in rows:
        flags = row["flags"]
        if flags & 0xE7 != 0xE7 or flags & 0xFF18 or row["stage"] == 255:
            continue  # Require armed/aligned/RUN/sequence/speed/powered-current validity.
        if previous_seq is not None:
            delta = (row["sequence"] - previous_seq) & 0xffff
            if delta == 0:
                continue
            if delta >= 0x8000:
                raise ValueError("Accepted control sequence moved backwards")
        if row["stage"] < previous_stage:
            raise ValueError("Accepted command stages moved backwards")
        previous_seq, previous_stage = row["sequence"], row["stage"]
        valid.append(row)
    fits = []
    if not warnings:
        for stage in (1, 2):
            fits.extend(fit_windows(valid, stage, inertia, trim_ms, window_ms, min_rpm))
    drive = [f for f in fits if f["stage"] == 1]
    coast = [f for f in fits if f["stage"] == 2]
    pairs = []
    for active in drive:
        if active["speed_r2"] < 0.9 or abs(active["alpha_rad_s2"]) <= 3 * active["slope_se"]:
            continue
        if active["net_nm_per_a"] is None or active["net_nm_per_a"] <= 0:
            continue
        candidates = [f for f in coast if f["rpm"] * active["rpm"] > 0 and
                      abs(f["rpm"] - active["rpm"]) <= match_rpm and abs(f["iq_a"]) < 0.2]
        if not candidates:
            continue
        passive = min(candidates, key=lambda f: abs(f["rpm"] - active["rpm"]))
        di = active["iq_a"] - passive["iq_a"]
        da = active["alpha_rad_s2"] - passive["alpha_rad_s2"]
        if abs(di) < 0.2 or abs(da) <= 3 * math.hypot(active["slope_se"], passive["slope_se"]):
            continue
        kt = inertia * da / di
        if kt > 0:
            pairs.append({"drive_start_ms": active["start_ms"], "coast_start_ms": passive["start_ms"],
                          "rpm_difference": abs(active["rpm"] - passive["rpm"]), "kt_nm_per_a": kt})
    if not drive:
        warnings.append("No usable drive window: check motion, duration, flags and fitting exclusions.")
    if drive and "id_a" in drive[0] and max(abs(f["id_a"]) for f in drive) > 0.2:
        warnings.append("Mean |Id| exceeds 0.2 A in a drive window; inspect alignment/current tracking.")
    requested = abs(int(meta["current_ma"])) / 1000
    if drive and any(abs(f["iq_a"] - int(meta["current_ma"]) / 1000) > max(0.2, 0.2 * requested) for f in drive):
        warnings.append("Iq differs substantially from target; inspect current tracking and available voltage telemetry.")
    if not pairs:
        warnings.append("No reliable same-speed drive/zero-current pair; do not treat net acceleration/Iq as Kt.")
    return {"metadata": meta, "inertia_kg_m2": inertia, "samples": len(rows),
            "valid_advancing_samples": len(valid), "windows": fits, "matched_pairs": pairs,
            "kt_median_nm_per_a": statistics.median(p["kt_nm_per_a"] for p in pairs) if pairs else None,
            "warnings": warnings}


def plot_capture(rows, result, destination):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise ValueError("--plot requires matplotlib: python -m pip install matplotlib") from exc
    times = [r["ms"] / 1000 for r in rows]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8), constrained_layout=True)
    for key, label in (("target_ma", "Iq target"), ("iq_ma", "Iq measured"), ("id_ma", "Id measured")):
        if key not in rows[0]:
            continue
        axes[0].plot(times, [r[key] / 1000 for r in rows], label=label, linewidth=0.9)
    axes[0].set_ylabel("Current (A)")
    axes[0].legend()
    axes[1].plot(times, [r["rpm_x10"] / 10 for r in rows], linewidth=1)
    axes[1].set_ylabel("Speed (rpm)")
    for stage, label in ((1, "Drive"), (2, "Powered zero Iq")):
        windows = [f for f in result["windows"] if f["stage"] == stage]
        axes[2].plot([(f["start_ms"] + f["end_ms"]) / 2000 for f in windows],
                     [f["net_torque_nm"] for f in windows], ".-", label=label)
    axes[2].set_ylabel("J * acceleration (N m)")
    axes[2].set_xlabel("Host complete-feedback time (s)")
    axes[2].legend()
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.suptitle(f"FOC calibration: {result['metadata']['reason']}; inertia={result['inertia_kg_m2']:.9g} kg m^2")
    fig.savefig(destination, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--inertia", type=float, default=0.006632096,
                        help="Total rotating inertia kg*m^2; default is the user's FLYWHEEL ONLY")
    parser.add_argument("--trim-ms", type=int, default=100, help="Exclude both ends of each observed stage")
    parser.add_argument("--window-ms", type=int, default=200)
    parser.add_argument("--min-rpm", type=float, default=10)
    parser.add_argument("--match-rpm", type=float, default=5)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--plot", type=Path, help="Optional PNG/PDF/SVG plot (matplotlib)")
    args = parser.parse_args()
    try:
        meta, rows = read_capture(args.capture.read_text(encoding="utf-8-sig"))
        result = analyze(meta, rows, args.inertia, args.trim_ms, args.window_ms, args.min_rpm, args.match_rpm)
        print(f"Inertia: {args.inertia:.9g} kg*m^2 (default excludes rotor/hub); "
              f"valid advancing samples: {result['valid_advancing_samples']}/{len(rows)}")
        print("stage  window_ms   rpm       Iq_A      alpha_rad/s2  net_Nm    net_Nm/A")
        for fit in result["windows"]:
            ratio = f"{fit['net_nm_per_a']:.6f}" if fit["net_nm_per_a"] is not None else "n/a"
            print(f"{fit['stage']:5d} {fit['start_ms']:4d}-{fit['end_ms']:<4d} {fit['rpm']:9.3f} "
                  f"{fit['iq_a']:9.4f} {fit['alpha_rad_s2']:12.5f} {fit['net_torque_nm']:9.6f} {ratio}")
        if result["matched_pairs"]:
            values = [p["kt_nm_per_a"] for p in result["matched_pairs"]]
            print(f"Same-speed effective Kt: median={result['kt_median_nm_per_a']:.6g}, "
                  f"range={min(values):.6g}..{max(values):.6g} N*m/A")
            print("Overlapping windows are correlated. Repeat both directions and include total inertia before configuring control.")
        for warning in result["warnings"]:
            print("NOTE:", warning)
        if args.json:
            args.json.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        if args.plot:
            plot_capture(rows, result, args.plot)
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f"error: {exc}\n")


if __name__ == "__main__":
    main()
