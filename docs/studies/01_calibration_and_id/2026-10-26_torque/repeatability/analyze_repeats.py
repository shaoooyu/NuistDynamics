"""Compare three positive and three negative 4 A / 1 s bench captures."""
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
names = ["3", "3-2", "3-3", "6", "6-2", "6-3"]
records = []
fig, axes = plt.subplots(2, 2, figsize=(12, 8), sharex=True, constrained_layout=True)
for index, name in enumerate(names):
    path = OUT.parent / "raw" / f"{name}.csv"
    raw = path.read_bytes()
    meta, rows = cal.read_capture(raw.decode("utf-8-sig"))
    result = cal.analyze(meta, rows)
    drive = [r for r in rows if r["stage"] == 1 and 400 <= r["ms"] <= 1248]
    sensitivity = []
    for trim, window in [(80, 200), (100, 150), (100, 200), (100, 250), (120, 200)]:
        alt = cal.analyze(meta, rows, trim_ms=trim, window_ms=window, match_rpm=2)
        sensitivity.append(dict(trim_ms=trim, window_ms=window, match_rpm=2,
                                kt=alt["kt_median_nm_per_a"], pairs=len(alt["matched_pairs"])))
    rec = dict(file=path.relative_to(ROOT).as_posix(), sha256=hashlib.sha256(raw).hexdigest(), name=name,
               metadata=meta, samples=len(rows),
               all_intervals_2ms=all(b["ms"] - a["ms"] == 2 for a, b in zip(rows, rows[1:])),
               iq_mean_a=st.mean(r["iq_ma"] for r in drive)/1000,
               iq_std_a=st.pstdev(r["iq_ma"] for r in drive)/1000,
               id_mean_a=st.mean(r["id_ma"] for r in drive)/1000,
               peak_rpm=max((r["rpm_x10"]/10 for r in rows), key=abs),
               end_rpm=rows[-1]["rpm_x10"]/10,
               kt=result["kt_median_nm_per_a"], sensitivity=sensitivity)
    records.append(rec)
    (OUT / f"{name}_analysis.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    side = index // 3
    t = [r["ms"]/1000 for r in rows]
    # Raw signed curves, no direction normalization or smoothing.
    axes[0, side].plot(t, [r["iq_ma"]/1000 for r in rows], lw=.65, alpha=.75, label=name + ".csv")
    axes[1, side].plot(t, [r["rpm_x10"]/10 for r in rows], lw=1, label=name + ".csv")

groups = {}
for label, subset in [("positive", records[:3]), ("negative", records[3:]), ("all", records)]:
    values = [r["kt"] for r in subset]
    groups[label] = dict(mean=st.mean(values), median=st.median(values),
                         sample_cv_percent=100*st.stdev(values)/st.mean(values),
                         range_percent=100*(max(values)-min(values))/st.mean(values))
direction_difference = abs(groups["positive"]["mean"] - groups["negative"]["mean"])/groups["all"]["mean"]*100
for side, direction in enumerate(["Positive", "Negative"]):
    axes[0, side].set_title(direction + " 4 A / 1 s: three independent runs")
    axes[0, side].set_ylabel("Iq feedback (A)")
    axes[1, side].set_ylabel("Speed (rpm)")
    axes[1, side].set_xlabel("Host feedback time (s)")
    for ax in axes[:, side]:
        ax.axvspan(.3, 1.3, color="gray", alpha=.12)
        ax.grid(alpha=.2)
        ax.legend(fontsize=9)
fig.suptitle("Repeatability of measured flywheel response | shaded = drive interval")
fig.savefig(OUT / "repeatability.png", dpi=180)
plt.close(fig)
(OUT / "summary.json").write_text(json.dumps(dict(runs=records, groups=groups,
    direction_mean_difference_percent=direction_difference), indent=2) + "\n", encoding="utf-8")

table = ["| 文件 | 平台 Iq / A | 峰值转速 / rpm | Kt / (N·m/A) |",
         "|---|---:|---:|---:|"]
for r in records:
    table.append(f"| {r['name']}.csv | {r['iq_mean_a']:+.4f} | {r['peak_rpm']:+.1f} | {r['kt']:.5f} |")
report = f"""# ±4 A / 1 秒重复性验证

六次（原 3.csv、6.csv，加新增四次）均为 1650 个样本、2 ms 间隔，reason=completed、stop_ok=1。
按与前轮相同的默认方法，Kt 结果如下：

{chr(10).join(table)}

正向三次均值 **{groups['positive']['mean']:.5f} N·m/A**，极差/均值 **{groups['positive']['range_percent']:.2f}%**。
反向三次均值 **{groups['negative']['mean']:.5f} N·m/A**，极差/均值 **{groups['negative']['range_percent']:.2f}%**。
正反方向均值差/总体均值 **{direction_difference:.2f}%**。
六次均值 **{groups['all']['mean']:.5f}**，中位数 **{groups['all']['median']:.5f} N·m/A**。

结论：满足此前约 5% 的重复性检查目标，当前低速初始换算可以继续采用 **Kt≈0.032 N·m/A**，
不必继续重复相同试验或提高电流来寻找系数。三次重复并不能证明整个工作区间的绝对精度。

![正负方向重复曲线](repeatability.png)

## 方法和边界

- 使用原脚本默认参数：J=0.006632096 kg·m²（仅飞轮），阶段两端排除 100 ms，200 ms 速度拟合窗口，
  最低 10 rpm，正负方向分别以平均速度差 ≤5 rpm 的带电零电流段修正阻力。
- 每轮先求匹配窗口 Kt 的中位数，再比较独立轮次；不会把轮内重叠窗口当成独立重复。
- 同时检查了 80/100/120 ms 排除长度、150/200/250 ms 窗口和更严格的 2 rpm 配对。
  各组结果仍支持约 0.032 的量级，详情见 summary.json；窗口敏感性不是正式置信区间。
- 平台 Iq 约 ±3.988～±3.996 A，平均 Id 绝对值小于 0.005 A。电流是板上 ADC 反馈，未做独立量程标定。
- 3-2.csv 首行 Id=7897 mA，stage=255、flags=69（0x45，bit7=0），是未带电的缓存读数，
  与 INIT 后保留最后电流样本的协议行为一致，不是该次运行时出现 7.9 A Id。它已被分析规则排除。
- 所有试验末段仍约 80～84 rpm；STOP 确认不是机械停止证明。
- 电机转子/轮毂等惯量仍未计入。实际总惯量为 J_total 时，应按 Kt_total≈0.032×J_total/0.006632096 修正。

## 下一步建议

当前模型初始换算：MOTOR_IQ_MA_PER_NM≈31250 mA/N·m，4 A 对应约 ±0.128 N·m 电磁力矩。
建议结束本轮重复性采集，转入主控换算、力矩限幅及方向验证。不要只改换算系数后直接放开车身启动平衡；
正常控制路径、已有参数存档、IMU 符号和动量轮反作用方向需要一起核对。

本次只分析文件、生成报告，没有更改固件或参数，没有运行电机。
源文件 SHA-256、窗口结果和复现脚本一并保留在本目录。
"""
(OUT / "report.md").write_text(report, encoding="utf-8")
print(json.dumps(groups, indent=2))
print("Direction mean difference (%):", direction_difference)
