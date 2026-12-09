"""Reproduce the six-run analysis without changing firmware or source CSVs."""
import hashlib
import importlib.util
import json
from pathlib import Path
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("cal", ROOT / "tools/analyze_foc_torque.py")
cal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cal)
J = 0.006632096
summaries = []
fig, axes = plt.subplots(2, 3, figsize=(16, 8), sharex=True, constrained_layout=True)

for number, ax in zip(range(1, 7), axes.flat):
    source = OUT.parent / "raw" / f"{number}.csv"
    raw = source.read_bytes()
    meta, rows = cal.read_capture(raw.decode("utf-8-sig"))
    result = cal.analyze(meta, rows, inertia=J)
    drive = [r for r in rows if r["stage"] == 1]
    steady = [r for r in drive if drive[0]["ms"] + 100 <= r["ms"] <= drive[-1]["ms"] - 50]
    coast = [r for r in rows if r["stage"] == 2]
    direction = 1 if int(meta["current_ma"]) > 0 else -1
    sensitivity = []
    for trim, window in [(80, 200), (100, 150), (100, 200), (100, 250), (120, 200)]:
        alternative = cal.analyze(meta, rows, inertia=J, trim_ms=trim, window_ms=window, match_rpm=2)
        sensitivity.append({"trim_ms": trim, "window_ms": window, "match_rpm": 2,
                            "kt": alternative["kt_median_nm_per_a"], "pairs": len(alternative["matched_pairs"])})
    alpha, _, r2 = cal.slope_fit(steady)
    summary = {
        "file": source.relative_to(ROOT).as_posix(), "sha256": hashlib.sha256(raw).hexdigest(),
        "profile": number, "target_a": int(meta["current_ma"]) / 1000,
        "drive_ms": int(meta["drive_ms"]), "samples": len(rows),
        "all_intervals_2ms": all(b["ms"] - a["ms"] == 2 for a, b in zip(rows, rows[1:])),
        "accepted_sequence_duplicates": sum(b["sequence"] == a["sequence"] for a, b in zip(rows, rows[1:])),
        "flags_counts": {str(f): sum(r["flags"] == f for r in rows) for f in sorted({r["flags"] for r in rows})},
        "iq_mean_a": st.mean(r["iq_ma"] for r in steady) / 1000,
        "iq_std_a": st.pstdev(r["iq_ma"] for r in steady) / 1000,
        "id_mean_a": st.mean(r["id_ma"] for r in steady) / 1000,
        "alpha_rad_s2": alpha, "whole_drive_r2": r2, "net_torque_nm": J * alpha,
        "iq_95_delay_ms": next(r["ms"] - drive[0]["ms"] for r in drive
                                if r["iq_ma"] * direction >= abs(int(meta["current_ma"])) * .95),
        "rpm5_delay_ms": next(r["ms"] - drive[0]["ms"] for r in drive if abs(r["rpm_x10"]) >= 50),
        "peak_rpm": max((r["rpm_x10"] / 10 for r in rows), key=abs),
        "end_rpm": coast[-1]["rpm_x10"] / 10,
        "coast_iq_mean_a": st.mean(r["iq_ma"] for r in coast[50:]) / 1000,
        "kt_nm_per_a": result["kt_median_nm_per_a"], "matched_pairs": len(result["matched_pairs"]),
        "sensitivity": sensitivity,
    }
    summaries.append(summary)
    (OUT / f"{number}_analysis.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    t = [r["ms"] / 1000 for r in rows]
    ax.axvspan(.3, .3 + int(meta["drive_ms"]) / 1000, color="gray", alpha=.13)
    ax.plot(t, [r["target_ma"] / 1000 for r in rows], "k--", lw=.9, label="Iq target")
    ax.plot(t, [r["iq_ma"] / 1000 for r in rows], color="tab:orange", lw=.8, label="Iq feedback")
    speed = ax.twinx()
    speed.plot(t, [r["rpm_x10"] / 10 for r in rows], color="tab:blue", lw=1, label="Speed")
    ax.set_ylim(-4.6, 4.6)
    speed.set_ylim(-165, 165)
    ax.set_xlim(0, 3.35)
    ax.set_title(f"{number}.csv: {summary['target_a']:+.0f} A / {summary['drive_ms']} ms\n"
                 f"Effective Kt = {summary['kt_nm_per_a']:.4f} N m/A")
    ax.set_ylabel("Current (A)", color="tab:orange")
    speed.set_ylabel("Speed (rpm)", color="tab:blue")
    ax.set_xlabel("Time from first target (s)")
    ax.grid(alpha=.2)
    if number == 1:
        lines = ax.get_lines() + speed.get_lines()
        ax.legend(lines, [line.get_label() for line in lines], loc="lower left", fontsize=8)

fig.suptitle("Measured flywheel calibration | drive interval shaded | J = 0.006632096 kg m^2 (flywheel only)")
fig.savefig(OUT / "overview.png", dpi=180)
plt.close(fig)
(OUT / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n", encoding="utf-8")

table = ["| 文件 | 激励 | 平台 Iq 均值 / A | 峰值转速 / rpm | Kt / (N·m/A) | 匹配窗口数 |",
         "|---|---|---:|---:|---:|---:|"]
for s in summaries:
    table.append(f"| {s['profile']}.csv | {s['target_a']:+.0f} A / {s['drive_ms']} ms | "
                 f"{s['iq_mean_a']:+.4f} | {s['peak_rpm']:+.1f} | {s['kt_nm_per_a']:.5f} | {s['matched_pairs']} |")
report = """# 六次飞轮力矩标定分析（2026-10-26）

## 结论

六份原始日志均完整、reason=completed、stop_ok=1，所有相邻接收记录间隔均为 2 ms。
在此次约 0～150 rpm、±3/±4 A 条件下，FOC 反馈电流跟踪稳定，正负方向结果接近。
仅使用飞轮惯量得到有效力矩系数 **Kt ≈ 0.032 N·m/A**；这是驱动器 Iq 反馈口径下的初步值。
尚未将电机转子和连接件惯量计入，也不是独立力矩传感器标定或高速性能验收。

## 各次结果

TABLE

Iq 平台统计窗口是激励开始后 100 ms 至结束前 50 ms；Kt 使用原分析脚本默认参数：
阶段两端排除 100 ms，200 ms 速度拟合窗口，最低 10 rpm，同方向转速匹配容差 5 rpm。
这些匹配窗口有重叠，不能视为独立重复实验。

![实测电流和转速](overview.png)

## 电流、起转与阻力

- 六次采集中，首次观察到 Iq 达到目标的 95% 均在激励开始后约 6 ms；这是 2 ms CAN 遥测结果，不是电流环带宽或机械力矩建立时间的直接测量。
- 飞轮达到绝对 5 rpm 用时约 48～70 ms。该组 3/4 A 试验没有显示长时间零速等待；此前 2 A 的起转现象不能由这组数据完全反推。
- 平台 Iq 均值与请求相差约 0.2%，标准差约 0.037～0.067 A；平台 Id 均值绝对值小于 0.003 A。这些是板上 ADC 反馈，未独立验证电流绝对量程。
- 全段斜率拟合（同上述平台窗口）得到 3 A 的净加速力矩约 0.070～0.072 N·m，4 A 约 0.103 N·m。
  经同转速零电流段修正后，按 Kt=0.032 估计电机电磁力矩约 0.096 N·m（3 A）及 0.128 N·m（4 A）。两者差异说明不能忽略阻力。
- 零电流观察段 100 ms 后 Iq 均值约 −0.003～+0.003 A，可以用于本次阻力估计。
- 3.csv / 6.csv 在 STOP 前仍分别为 +80.5 / −82.6 rpm。stop_ok 表示输出关闭，不能作为机械已经停转的证据。

## 稳健性和参数建议

把阶段排除长度改为 80/100/120 ms、拟合窗口改为 150/200/250 ms、匹配容差收紧至 2 rpm，
有解的各次系数仍主要在 0.031～0.034 N·m/A。500 ms 的 3 A 试验在更长窗口下有时没有足够的可用数据；
4 A / 1 s 的正负试验支持约 0.032 的中心估计。完整敏感性结果见 summary.json，不能把窗口变化范围当作正式置信区间。

若暂以飞轮惯量为总惯量，换算为 MOTOR_IQ_MA_PER_NM ≈ **31250 mA/N·m**。
它与现有占位值 1000 相差约 31 倍；该参数应与力矩输出限幅一同评估，不能只改系数后沿用任意旧 PID 参数。
4 A 运行限流对应约 ±0.128 N·m 电磁力矩，而不是 ±4 N·m。

总惯量修正关系：Kt_total = 0.032 × J_total / 0.006632096。
因此计入转子/连接件后 Kt 应同比增加，mA/N·m 换算系数同比降低。
建议正负 4 A/1 s 各再重复至少三次，并保持车架固定、每轮近零速开始，核对跨轮次的重复性后再确定最终参数。
现有数据已足够取得初步系数，不需要为标定而继续提高电流。

本次仅分析原始日志并生成报告，没有修改固件、换算系数、PID 或运行电机。

## 可复核文件

- summary.json：源文件 SHA-256、各轮统计、窗口敏感性。
- 1_analysis.json～6_analysis.json：原脚本的全部拟合窗口和匹配结果。
- analyze_session.py：从同批次的 ../raw/ 读取 CSV，重新生成本报告与图。
""".replace("TABLE", "\n".join(table))
(OUT / "report.md").write_text(report, encoding="utf-8")
print("Saved:", OUT)
print("Run median Kt:", st.median(s["kt_nm_per_a"] for s in summaries))
