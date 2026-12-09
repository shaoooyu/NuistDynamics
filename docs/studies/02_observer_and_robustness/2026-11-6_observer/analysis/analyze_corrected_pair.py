"""Analyze only the corrected 22:53/22:54 observer pair; raw data is read-only."""
from pathlib import Path
import hashlib
import json
import re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
BASE = OUT.parent
FILES = {
    'Shadow': '20261106_225305_121731_observer_shadow_76f018.csv',
    'ON': '20261106_225449_937149_observer_on_b68f8a.csv',
}
DEG = 180 / np.pi
results, datasets, configs = {}, {}, {}
for label, filename in FILES.items():
    path = BASE / filename
    text = path.read_text(encoding='utf-8-sig')
    cfg = dict(re.findall(r'^# cfg (\S+)=(\S+)', text, re.M))
    configs[label] = cfg
    d = np.genfromtxt((s for s in text.splitlines() if s and not s.startswith('#')),
                      names=True, delimiter=',')
    t = (d['ms'] - d['ms'][0]) / 1000
    flags = d['observer_flags'].astype(int)
    valid = (t >= 10) & (d['mode'] == 2) & ((flags & 1) != 0)
    step = valid[1:] & valid[:-1] & (np.diff(d['ms']) == 2) & (np.diff(d['tick']) == 1)
    quality = json.loads(path.with_suffix('.quality.json').read_text())
    metrics = {}
    for key, scale in [('roll_rad', DEG), ('rate_rad_s', DEG),
                       ('wheel_rpm', 1), ('base_nm', 1)]:
        x = d[key][valid] * scale
        metrics[key] = dict(mean=float(x.mean()), rms=float(np.sqrt(np.mean(x*x))),
                            std=float(x.std()), abs_p95=float(np.quantile(abs(x), .95)),
                            abs_max=float(max(abs(x))))
    delta = (d['observer_estimate_rad'] - d['roll_rad'])[valid] * DEG
    metrics['observer_delta_deg'] = dict(mean=float(delta.mean()),
        abs_p95=float(np.quantile(abs(delta), .95)), abs_max=float(max(abs(delta))))
    for key, scale in [('roll_rad', DEG), ('observer_estimate_rad', DEG), ('base_nm', 1)]:
        dx = abs(np.diff(d[key]))[step] * scale
        metrics[key + '_step'] = dict(abs_p99=float(np.quantile(dx, .99)), abs_max=float(max(dx)))

    # Full dynamic-cascade reconstruction verifies that runtime telemetry uses
    # the expected angle source, including the actual reference/torque limits.
    used = d['roll_rad'] if label == 'Shadow' else d['observer_estimate_rad']
    k, high, low = (float(cfg[x]) for x in ['dynamic.k', 'dynamic.rate_high', 'dynamic.rate_low'])
    rate_ref = np.clip(k / high * (d['dynamic_roll_ref_rad'] - used), -.5, .5)
    reconstructed = np.clip(high * (d['rate_filtered_rad_s'] - rate_ref)
                           + (low-high) * d['rate_slow_rad_s'], -1.6, 1.6)
    reconstruction_error = float(max(abs(reconstructed[valid] - d['base_nm'][valid])))
    assert reconstruction_error < 1e-5
    assert np.all(d['filter_valid'][valid] == 1)
    assert np.all((flags[valid] & 2) == (0 if label == 'Shadow' else 2))

    events = []
    for i in np.flatnonzero(step & (abs(np.diff(d['roll_rad'])) * DEG > .05)) + 1:
        j = i-1
        while j > 0 and d['roll_rad'][j-1] == d['roll_rad'][i-1] and d['mode'][j-1] == 2:
            j -= 1
        # Endpoint at the last held sample: excludes the new-angle update itself.
        # Trapezoidal integration uses MCU timestamps; rare gaps are interpolated.
        integral = float(np.trapezoid(d['rate_rad_s'][j:i], t[j:i]) * DEG)
        raw_step = float((d['roll_rad'][i] - d['roll_rad'][i-1]) * DEG)
        events.append(dict(t_s=float(t[i]), hold_s=float(t[i-1]-t[j]),
            gyro_integral_deg=integral, raw_step_deg=raw_step,
            closure_error_deg=raw_step-integral,
            observer_drift_during_hold_deg=float((d['observer_estimate_rad'][i-1]-d['observer_estimate_rad'][j])*DEG),
            observer_step_deg=float((d['observer_estimate_rad'][i]-d['observer_estimate_rad'][i-1])*DEG),
            projection_step_deg=float((d['observer_estimate_rad'][i]-d['observer_predicted_rad'][i]-d['observer_correction_rad'][i])*DEG),
            torque_step_nm=float(d['base_nm'][i]-d['base_nm'][i-1]),
            flagged_stale_percent=float(np.mean((flags[j:i]&8)!=0)*100),
            observer_flags=int(flags[i]),
            missing_ticks_in_hold=int(np.sum(np.maximum(np.diff(d['tick'][j:i])-1, 0)))))
    windows = []
    for start in range(10, 90, 10):
        m = valid & (t >= start) & (t < start+10)
        windows.append(dict(start_s=start, rate_rms_deg_s=float(np.sqrt(np.mean(d['rate_rad_s'][m]**2))*DEG),
            torque_rms_nm=float(np.sqrt(np.mean(d['base_nm'][m]**2))),
            roll_std_deg=float(np.std(d['roll_rad'][m])*DEG)))
    results[label] = dict(file=filename, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        rows=len(d), duration_s=float(t[-1]), samples_used=int(valid.sum()),
        balance_start_s=float(t[np.flatnonzero(d['mode']==2)[0]]), quality=quality,
        metrics=metrics, events=events, windows=windows,
        controller_reconstruction_max_error_nm=reconstruction_error,
        flags={str(b):int(np.count_nonzero(flags[valid]&b)) for b in [8,16,64,128,256]},
        torque_saturation_samples=int(np.count_nonzero(valid & ((d['dynamic_flags'].astype(int)&16)!=0))),
        fault_samples=int(np.count_nonzero(d['faults'])))
    datasets[label]=(d,t,valid)

diff={k:[configs['Shadow'].get(k),configs['ON'].get(k)] for k in configs['Shadow']
      if configs['Shadow'].get(k)!=configs['ON'].get(k)}
assert len(configs['Shadow']) == len(configs['ON']) == 48
assert diff == {'observer.mode':['1','2']}
results['config_diff']=diff
errs=np.array([e['closure_error_deg'] for label in FILES for e in results[label]['events']])
results['hold_closure']={'n':len(errs),'rmse_deg':float(np.sqrt(np.mean(errs**2))),
    'max_abs_deg':float(max(abs(errs))),'note':'gyro integral over each constant-angle plateau vs subsequent angle step; not ground-truth angle accuracy'}
(OUT/'observer_ab_metrics.json').write_text(json.dumps(results,indent=2,ensure_ascii=False),encoding='utf-8')

# Exportable plots: identical axes for the pair; MCU time relative to recording.
fig, axes=plt.subplots(4,2,figsize=(14,10),sharex=True,sharey='row',layout='constrained')
for col,label in enumerate(FILES):
    d,t,m=datasets[label]
    axes[0,col].plot(t[m],d['roll_rad'][m]*DEG,label='CH040 roll',lw=.8)
    axes[0,col].plot(t[m],d['observer_estimate_rad'][m]*DEG,label='observer',lw=.8)
    axes[1,col].plot(t[m],d['rate_rad_s'][m]*DEG,lw=.6)
    axes[2,col].plot(t[m],d['base_nm'][m],lw=.7)
    axes[3,col].plot(t[m],d['wheel_rpm'][m],lw=.8)
    axes[0,col].set_title(label)
    axes[0,col].legend(loc='lower left')
    axes[3,col].set_xlabel('Seconds since recording start')
for row,name in enumerate(['Angle (deg)','Gyro (deg/s)','Torque (N m)','Wheel (rpm)']):
    axes[row,0].set_ylabel(name)
    for a in axes[row]: a.grid(alpha=.25); a.set_xlim(10,90)
fig.savefig(OUT/'corrected_pair_overview.png',dpi=150); plt.close(fig)

d,t,m=datasets['ON']; center=65.192
fig,axes=plt.subplots(3,1,figsize=(12,9),layout='constrained')
for ax,limits in zip(axes,[(59.8,65.4),(65.18,65.205),(65.18,65.205)]):
    ax.set_xlim(*limits); ax.grid(alpha=.25)
axes[0].plot(t,d['roll_rad']*DEG,label='CH040 roll')
axes[0].plot(t,d['observer_estimate_rad']*DEG,label='observer')
i=np.searchsorted(t,center); j=i-1
while j > 0 and d['roll_rad'][j-1] == d['roll_rad'][i-1]:
    j-=1
ti=t[j:i+1]; qi=d['rate_rad_s'][j:i+1]
integ=np.r_[0,np.cumsum((qi[1:]+qi[:-1])*.5*np.diff(ti))]
axes[0].plot(ti,(d['roll_rad'][j]+integ)*DEG,'--',label='gyro integral anchored at plateau start')
axes[0].set_ylim(-.5,.35); axes[0].set_ylabel('Angle (deg)'); axes[0].legend()
axes[1].plot(t,d['roll_rad']*DEG,'o-',label='raw')
axes[1].plot(t,d['observer_estimate_rad']*DEG,'o-',label='observer')
axes[1].plot(t,(d['observer_predicted_rad']+d['observer_correction_rad'])*DEG,'o--',label='before final projection')
axes[1].set_ylim(-.5,.35); axes[1].set_ylabel('Angle (deg)'); axes[1].legend()
axes[2].plot(t,d['base_nm'],'o-'); axes[2].set_ylim(.65,1.7)
axes[2].set_ylabel('Torque (N m)'); axes[2].set_xlabel('Seconds since recording start')
fig.savefig(OUT/'on_jump_65s.png',dpi=150); plt.close(fig)

s,o=results['Shadow'],results['ON']; sm,om=s['metrics'],o['metrics']
rows=[]
for title,key,stat,unit in [('roll 去均值标准差','roll_rad','std','°'),
    ('角速度 RMS','rate_rad_s','rms','°/s'),('指令力矩 RMS','base_nm','rms','N·m'),
    ('飞轮转速 RMS','wheel_rpm','rms','rpm'),('飞轮最大绝对转速','wheel_rpm','abs_max','rpm')]:
    a,b=sm[key][stat],om[key][stat]
    rows.append(f'|{title}|{a:.5g} {unit}|{b:.5g} {unit}|{b/a:.2f}×|')
erows=[]
for e in o['events']:
    erows.append(f"|{e['t_s']:.3f}|{e['hold_s']:.3f}|{e['gyro_integral_deg']:.4f}|{e['raw_step_deg']:.4f}|{e['observer_step_deg']:.4f}|{e['torque_step_nm']:.4f}|")
ratio=[b['torque_rms_nm']/a['torque_rms_nm'] for a,b in zip(s['windows'],o['windows'])]
report=f'''# 修正配置后的 Observer 对照分析

仅使用 22:53 Shadow 与 22:54 ON 两份新数据。22:42、22:44 参数设置错误的两份记录明确排除，未参与任何指标或结论。原始数据保持不变。

## 结论

当前 ON 未通过无扰动基线：角速度 RMS 为 Shadow 的 {om['rate_rad_s']['rms']/sm['rate_rad_s']['rms']:.2f} 倍、指令力矩 RMS 为 {om['base_nm']['rms']/sm['base_nm']['rms']:.2f} 倍，飞轮峰值占 2000 rpm 保护阈值的 {om['wheel_rpm']['abs_max']/20:.2f}%。保持 OFF/SHADOW，不再原样重复 ON，不以加大激励或改 K/W 来处理这一问题。

已定位两个相互叠加的实现缺陷：① 把 IMU 新数据包当成新的角度观测，即便角度持续相同仍反复向旧角度校正；② 最后的“离 raw 不超过 0.1°”投影绕过前面的校正限速，将 raw 的集中更新重新注入控制。两者足以确定下一版改动方向。

## 数据、实际参数与统计口径

- Shadow：[原始 CSV](../{FILES['Shadow']})，{s['rows']} 行，90 s。
- ON：[原始 CSV](../{FILES['ON']})，{o['rows']} 行，90 s。
- 两份完整质量报告均已生成、正常结束：Shadow 缺 33/45000=0.0733%，ON 缺 32/45000=0.0711%。CRC 错误分别 25/19，语义错误均 0，主控主动丢样均 0。少量传输缺样不构成这些秒级保持与毫秒级跳变的解释。
- 48 个配置字段仅 `observer.mode=1/2` 不同。dynamic=ON，K=106，W=0.00420039985，Rhigh=8，Rlow=14，fc=2.5 Hz，rate LP=ON/8 Hz；slow=OFF；trim=−0.35°。
- observer fc=0.6 Hz、配置 innovation limit=0.5°、校正 slew=0.35°/s、bias Ki=0。另有代码硬限制：估计角相对 raw 偏差 ≤0.1°；两个 limit 不是同一个限制。
- Shadow/ON 分别在记录后 {s['balance_start_s']:.3f}/{o['balance_start_s']:.3f} s 进入平衡。所有主指标使用记录后 10–90 s、mode=2、observer valid 的样本，并非“进入平衡后再等 10 s”。跳变只使用相邻 2 ms 且 tick 连续的有效样本。
- 以实际 telemetry 重建动态控制律，最大指令残差为 {s['controller_reconstruction_max_error_nm']:.3g}/{o['controller_reconstruction_max_error_nm']:.3g} N·m，验证 Shadow 使用 raw、ON 使用 observer；两组滤波有效标记均正常。

## 结果

|指标|Shadow|ON|ON/Shadow|
|---|---:|---:|---:|
{chr(10).join(rows)}

roll 的绝对 RMS 含每次平衡零点，不能作为主摆动指标，所以这里报告去均值标准差。角速度和力矩报告 RMS。轮速 RMS 同时含均值偏置与波动，均值分别 {sm['wheel_rpm']['mean']:.1f}/{om['wheel_rpm']['mean']:.1f} rpm，去均值标准差分别 {sm['wheel_rpm']['std']:.1f}/{om['wheel_rpm']['std']:.1f} rpm。

共同的 8 个 10 s 时间窗中，ON 力矩 RMS 每窗都更大，倍数范围 {min(ratio):.2f}–{max(ratio):.2f}。这表明结果不是只由一个尖峰决定。这个范围是本轮分窗差异，不是重复试验置信区间；只有每模式一次运行，无法估计跨运行方差或给出失败概率。

ON 的力矩饱和共 {o['torque_saturation_samples']} 个已采样控制点，按 2 ms/点计 {o['torque_saturation_samples']*2} ms。两组 fault 字段均为 0；最高 1893.7 rpm 没有触发 2000 rpm 保护，仅剩约 106 rpm（5.3%）余量。

![同尺度对比](corrected_pair_overview.png)

## 跳变的直接原因

代码每个 2 ms 控制周期先预测，再做有 slew 限制的校正，最后强制：

`estimate = raw + clamp(estimate - raw, -0.1°, +0.1°)`

若两端都满足此限制，必有 `|Δestimate| ≥ |Δraw| − 0.2°`。因此 raw 跳变 0.6615° 时，估计角至少要跳 0.4615°，不可能靠前面的 0.35°/s 校正限速保持平滑。

在记录后 65.192 s：

- raw 跳变 +0.661459°；
- estimate 跳变 +0.463780°；
- 最后的安全投影相对“预测+正常校正”额外加了 +0.463908°；
- 指令力矩跳变 +0.843939 N·m，占 1.6 N·m 限幅的 52.75%；
- 前面的单周期校正允许量只有 0.35×0.002=0.0007°。可见大的跳变来自最后投影，不能靠继续减小 slew 解决。

本轮 10–90 s，Shadow 的 slew/limit 计数均 0；ON 分别为 {o['flags']['128']}/{o['flags']['256']} 个样本。计数表示带该标记的控制周期，不表示这么多独立事件。ON 共 7 次 raw 单步变化超过 0.05°，7 次都伴随末级投影。

![65秒事件与限幅](on_jump_65s.png)

## 为什么预测提前没有跟上

`fresh` 只看 IMU 包序号改变。`stale_angle` 还要求 `|gyro|>0.3°/s`；角度相同、但缓慢运动时不会被认为 stale，即便被认为 stale 也只是将校正减为 10%，没有停止拉向旧角度。

raw 保持常数时，当前滤波近似满足 `e_dot=q−λe`，`e=estimate−raw`、`λ=2π×0.6≈3.77/s`。对缓慢的近恒定 q，e 会趋近 q/λ，而真实累计角度可继续增加。因此这是对过时观测的反复融合，而不只是 gyro 随机噪声。随后 ±0.1°投影进一步阻止估计角离开被保持的 raw。

|ON 事件时间 s|保持时长 s|保持期 gyro 积分 °|随后 raw 更新 °|估计角单步 °|力矩单步 N·m|
|---:|---:|---:|---:|---:|---:|
{chr(10).join(erows)}

Shadow 9 个、ON 7 个大更新前都有相同 raw 平台。ON 平台持续 2.166–5.308 s，stale 标记仅覆盖这些平台的约 2.2%–18.5%。所有 16 个事件，平台 gyro 梯形积分与随后 raw 更新的闭合误差 RMS={results['hold_closure']['rmse_deg']:.5f}°，最大绝对值={results['hold_closure']['max_abs_deg']:.5f}°。积分结束于最后一个保持样本，未包含跳变样本；少量缺样用时间戳梯形插值。

这验证了这些平台上 gyro 包含有用的累计运动信息，并支持 raw 集中更新与真实运动相关。它不是外部倾角真值标定，不能据此宣称任意工况下 gyro 积分绝对准确。

65.192 s 前的平台 gyro 积分约 0.660°，raw 随后更新约 0.661°；当前 estimate 在整个平台仅移动约 0.098°。这正是“预测通道有信息，但被旧角度校正和硬限制压回”的证据。

还需纠正量级：此处有效角度增益为 K=106 N·m/rad，0.1°角度偏差等效 0.185 N·m；不能只乘 angle P=11.765 而漏掉后级增益。即使偏差听起来很小，对控制也不小。

## 下一版与上机步骤

1. 当前恢复 `observer=off`，保留本轮其余配置。如果继续记录诊断，可用 Shadow。电脑端停稳后执行 `python tools/bike.py set observer=off`，再执行 `python tools/bike.py show` 核对。
2. 下一版先在离线回放中修改角度观测有效性：包更新与角度观测更新分开；在 raw 持续相同但 gyro 累计运动明确时，冻结对旧角度的校正，保留 gyro 传播。不能用 0.3°/s 瞬时阈值作为识别缓慢运动的唯一条件。
3. 把 innovation 限幅、校正速度限制与“相对陈旧 raw 的距离”分开。正常融合不再无条件以陈旧 raw 为投影中心。传感器异常判定改为数据年龄、陀螺偏置不确定度、累计预测时间和新观测残差的联合条件；超时后的策略需独立验证，不能简单跳回 raw，因为跳回正是当前故障机制之一。
4. 用本轮全部 16 个保持后更新事件先验收离线重放：原始事件保留不变，要求在最终融合层也遵守设定的校正限速；列出更新到来前的残差与平台积分闭合误差；用正常连续角度段检查积分漂移与额外延迟。离线指标不能代表新控制器实机效果。
5. 再烧录新版本，只用同配置 Shadow→ON 的 90 s 无推车基线验证。现版本不再增加激励，也暂不做 ON 手推；下一次需要的是经过上述修正的新版本，不是更多同算法数据。慢参考保持这轮的 OFF，等观测器分支独立验收后再叠加。

本次仅新增分析脚本、指标和图表，没有修改固件或原始数据。结论针对本轮配置 K106/W0.0042004，不将其等同于 K100 的结果。
'''
(OUT/'report.md').write_text(report,encoding='utf-8')
print(json.dumps({'metrics':{k:results[k]['metrics'] for k in FILES},
    'closure':results['hold_closure'],'window_torque_ratios':ratio},ensure_ascii=False,indent=2))
