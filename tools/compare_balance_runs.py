"""Compare stream_v1 runs using the validated debug parser; never fill gaps.

PSD windows must contain contiguous, valid samples. Spectra remain subject to
aliasing from the firmware's unfiltered stream decimation. Torque is commanded,
not measured. Per-run means are not estimates of the physical upright angle.
"""
import argparse
import contextlib
import io
import json
from pathlib import Path

import numpy as np

from analyze_debug import StreamAnalysis, StreamRowError, analyze_all


def read_run(path):
    source = path.read_text(encoding="utf-8-sig", errors="replace")
    audit = io.StringIO()
    with contextlib.redirect_stdout(audit):
        analyze_all(source)
    stream = None
    rows = []
    with contextlib.redirect_stdout(io.StringIO()):
        for line in source.splitlines():
            if line.startswith("# debug_stream_v1 "):
                if stream is not None:
                    raise ValueError("Only one stream per input is supported")
                stream = StreamAnalysis(line)
            elif stream is not None and line and not line.startswith("# R") and line != "#":
                if line == "# end":
                    break
                before = stream.count
                try:
                    stream.feed(line)
                except StreamRowError:
                    continue
                if stream.count != before:
                    rows.append(stream.previous.copy())
    samples, drops, lost = stream.checked_totals(recover=True)
    data = {k: np.array([r[k] for r in rows]) for k in stream.columns}
    valid = ((data["mode"] == 2) & (data["faults"] == 0)
             & ((data["flags"] & 159) == 159)
             & ((data["foc_status"] & 192) == 192))
    for key in ("roll_rad", "rate_rad_s", "wheel_rpm", "torque_cmd_nm", "roll_ref_rad", "rate_ref_rad_s"):
        valid &= np.isfinite(data[key])
    data = {k: v[valid] for k, v in data.items()}
    if len(data["ms"]) < 2:
        raise ValueError("Not enough valid balancing samples")
    data["t"] = (data["ms"] - rows[0]["ms"]) / 1000.0
    data["roll_deg"] = np.rad2deg(data["roll_rad"])
    data["rate_deg_s"] = np.rad2deg(data["rate_rad_s"])
    data["iq_a"] = data["iq_ma"] / 1000.0
    quality = dict(board_samples=samples, board_dropped=drops, unavailable=lost,
                   retained=len(rows), valid_active=int(valid.sum()),
                   footer=stream.footer, audit=audit.getvalue())
    return stream, data, quality


def metrics(d, mask):
    t = d["t"][mask]
    result = {"n": len(t)}
    if len(t) < 2:
        return result
    for key in ("roll_deg", "rate_deg_s", "wheel_rpm", "torque_cmd_nm", "iq_a"):
        x = d[key][mask]
        result[key] = dict(mean=float(x.mean()), std=float(x.std()),
                           rms=float(np.sqrt(np.mean(x*x))), min=float(x.min()),
                           max=float(x.max()), p95_abs=float(np.quantile(abs(x), .95)))
    result["rpm_slope_per_s"] = float(np.polyfit(t-t[0], d["wheel_rpm"][mask], 1)[0])
    return result


def spectrum(d, key, dt, divider):
    # 8.192 s at 250 Hz, 50% overlap; only complete, contiguous windows.
    n = 2048
    w = np.hanning(n)
    parts = []
    for start in range(0, len(d["t"])-n+1, n//2):
        s = slice(start, start+n)
        if (not np.all(np.diff(d["tick"][s]) == divider)
                or not np.allclose(np.diff(d["t"][s]), dt, atol=1e-6)):
            continue
        x = d[key][s].astype(float)
        tx = np.arange(n)*dt
        x -= np.polyval(np.polyfit(tx, x, 1), tx)
        p = abs(np.fft.rfft(w*x))**2 * dt / np.sum(w*w)
        p[1:-1] *= 2
        parts.append(p)
    if not parts:
        return None
    f = np.fft.rfftfreq(n, dt)
    return f, np.mean(parts, axis=0), len(parts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(4, len(args.files), figsize=(5*len(args.files), 10), squeeze=False, sharex="col", sharey="row")
    specfig, specaxes = plt.subplots(1, 2, figsize=(12, 4))
    report = {}
    for col, path in enumerate(args.files):
        stream, d, quality = read_run(path)
        tuning = stream.config["tuning"]
        result = dict(quality=quality, tuning=tuning, duration_s=float(d["t"][-1]),
                      all=metrics(d, np.ones(len(d["t"]), dtype=bool)), bins=[], psd={})
        for lo in range(0, int(d["t"][-1]), 15):
            result["bins"].append(dict(start_s=lo, end_s=lo+15,
                                      **metrics(d, (d["t"] >= lo) & (d["t"] < lo+15))))
        result["saturation_counts"] = {
            key: int(np.sum(abs(d[key]) >= float(tuning[limit])-1e-6))
            for key, limit in (("torque_cmd_nm", "rate_limit_nm"),
                               ("roll_ref_rad", "ref_limit_rad"),
                               ("rate_ref_rad_s", "roll_limit_rad_s"))}
        # Plot each contiguous section separately so lost samples remain gaps.
        cuts = np.r_[0, np.flatnonzero(np.diff(d["tick"]) != stream.divider)+1, len(d["t"])]
        for row, (key, label) in enumerate((("roll_deg", "Sensor angle - run mean (deg)"),
                                           ("rate_deg_s", "Mapped gyro rate (deg/s)"),
                                           ("wheel_rpm", "Wheel speed (rpm)"),
                                           ("torque_cmd_nm", "Commanded torque (Nm)"))):
            x = d[key].copy()
            if key == "roll_deg":
                x -= x.mean()
            for a, b in zip(cuts[:-1], cuts[1:]):
                axes[row, col].plot(d["t"][a:b], x[a:b], lw=.55, color="#1976a3")
            axes[row, col].grid(alpha=.2)
            if col == 0:
                axes[row, col].set_ylabel(label)
        axes[0, col].set_title(path.stem + "\nP(rate, angle, speed) = " +
                               ", ".join(f"{float(tuning[k]):g}" for k in
                                         ("rate_kp", "roll_kp", "speed_kp")))
        axes[-1, col].set_xlabel("Time since recording began (s)")
        dt = stream.divider * stream.period_ms / 1000
        for key, ax in zip(("roll_deg", "rate_deg_s"), specaxes):
            spec = spectrum(d, key, dt, stream.divider)
            if spec is None:
                continue
            f, p, count = spec
            low = (f >= .2) & (f <= 5)
            result["psd"][key] = dict(windows=count, resolution_hz=float(f[1]),
                low_peak_hz=float(f[low][np.argmax(p[low])]),
                low_band_rms=float(np.sqrt(np.sum(p[low])*(f[1]-f[0]))),
                above_10hz_rms=float(np.sqrt(np.sum(p[f >= 10])*(f[1]-f[0]))))
            ax.semilogy(f[1:], p[1:], label=path.stem)
            ax.set(xlim=(0, 30), xlabel="Frequency (Hz)", ylabel=f"{key} PSD (unit squared / Hz)")
            ax.grid(alpha=.2)
        report[path.name] = result
    fig.suptitle("Balance log comparison (sensor coordinates; angle centered per run)")
    fig.tight_layout()
    fig.savefig(args.out / "comparison.png", dpi=160)
    for ax in specaxes:
        ax.legend()
    specfig.suptitle("Contiguous-window PSD; unfiltered decimation may alias high frequencies")
    specfig.tight_layout()
    specfig.savefig(args.out / "spectrum.png", dpi=150)
    (args.out / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, result in report.items():
        compact = {k: v for k, v in result.items() if k not in ("quality", "tuning")}
        print(name, json.dumps(compact, ensure_ascii=False))


if __name__ == "__main__":
    main()
