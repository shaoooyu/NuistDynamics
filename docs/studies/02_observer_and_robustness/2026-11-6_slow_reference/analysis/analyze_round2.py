import io, json, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
EXP = ROOT / 'experiments' / '2026-11-6_slow_reference'
sys.path.insert(0, str(ROOT / 'tools'))
from debug_binary import CaptureDecoder

DEG = 180 / np.pi

def load(path):
    sink = io.BytesIO(); dec = CaptureDecoder(sink)
    dec.feed(path.with_suffix('.bin').read_bytes())
    lines = sink.getvalue().decode().splitlines()
    header = next(x for x in lines if x.startswith('tick,')).split(',')
    rows = [x for x in lines if x and x[0].isdigit()]
    a = np.loadtxt(io.StringIO('\n'.join(rows)), delimiter=',', ndmin=2)
    d = dict(zip(header, a.T))
    valid = ((d['mode'] == 2) & (d['faults'] == 0) &
             (d['filter_valid'] == 1) & ((d['flags'].astype(int) & 159) == 159))
    t = (d['ms'] - d['ms'][0]) * .001
    return lines, d, valid, t, dec.quality()

def event_metrics(d, valid, t, center, number):
    angle = d['roll_rad'] * DEG
    q = abs(d['rate_filtered_rad_s']) * DEG
    pre = valid & (t >= center - 3) & (t < center - 1)
    baseline = float(np.median(angle[pre]))
    onset_candidates = np.flatnonzero(valid & (t >= center - 1) & (t < center + 1) & (q >= .3))
    window = valid & (t >= center - 1) & (t < center + 1)
    if len(onset_candidates): onset = float(t[onset_candidates[0]])
    else:
        ii = np.flatnonzero(window); onset = float(t[ii[np.argmax(q[ii])]])
    direction = np.sign(np.mean(d['rate_filtered_rad_s'][valid & (t >= onset) & (t < onset + .15)])) or 1
    first_mask = valid & (t >= onset) & (t < onset + .8)
    first = float(np.max(direction * (angle[first_mask] - baseline)))
    reverse_mask = valid & (t >= onset + .1) & (t < onset + 2.8)
    reverse = float(np.max(-direction * (angle[reverse_mask] - baseline)))
    good = valid & (abs(angle - baseline) <= .05) & (q <= .3)
    recovery = None
    for i in np.flatnonzero(good & (t >= onset) & (t < onset + 8)):
        j = np.searchsorted(t, t[i] + 2)
        if j < len(t) and good[i:j+1].all() and np.max(np.diff(t[i:j+1]), initial=0) < .035:
            recovery = float(t[i] - onset); break
    span = valid & (t >= onset) & (t < onset + 8)
    wheel0 = float(np.median(d['wheel_rpm'][pre]))
    return dict(number=number, onset_s=onset, baseline_deg=baseline,
                first_peak_deg=first, reverse_peak_deg=reverse,
                reverse_over_first=reverse / first if abs(first) > 1e-9 else None,
                recovery_s=recovery, rate_peak_deg_s=float(q[span].max()),
                wheel_excursion_rpm=float(np.max(abs(d['wheel_rpm'][span] - wheel0))),
                torque_peak_nm=float(np.max(abs(d['torque_cmd_nm'][span]))))

def main():
    records=[]
    for path in sorted(EXP.glob('*.csv')):
        lines,d,v,t,q=load(path)
        mode = 'shadow' if 'slow_shadow' in path.name else 'on'
        # The later shadow file contains "impact" in its filename by mistake,
        # but the operator confirmed it was a quiet 180 s baseline.  Only the
        # two explicitly named slow_on_impact files are disturbance records.
        impact = 'slow_on_impact' in path.name
        f=d['slow_flags'].astype(int)
        def stat(k):
            x=d[k][v]; return dict(mean=float(x.mean()),std=float(x.std()),min=float(x.min()),max=float(x.max()))
        rec=dict(file=path.name,mode=mode,impact=impact,duration_s=float(t[-1]),
                 quality=q,metrics={k:stat(k) for k in ['wheel_rpm','roll_rad','roll_ref_rad','slow_applied_rad','slow_next_rad','slow_wheel_rad_s','torque_cmd_nm']},
                 flags={str(b):int(np.count_nonzero(f[v]&b)) for b in [2,4,8,16,32,64,128,256]})
        if impact:
            rec['events']=[event_metrics(d,v,t,c,n) for n,c in enumerate((31,51,71,91,111,131),1)]
        records.append(rec)
    (Path(__file__).parent/'results_round2.json').write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    on_base=[r for r in records if r['mode']=='on' and not r['impact']]
    impacts=[r for r in records if r['impact']]
    report=['# 慢参考第二轮分析 — 2026-11-06','',
            '## 文件识别','',
            '本轮顺序为 On 基线、On 抗扰、On 抗扰、On 重复基线；随后补做了 `slow.mode=1` 的 Shadow 180 s 无扰动基线。新增 Shadow 文件名虽含 `impact`，但用户确认本次没有做推击。', '',
            '## 数据质量','',
            '新增记录 MCU dropped、overrun、UART error 均为 0，但传输丢帧约 43–107 帧，比例约 0.05%–0.12%。趋势和事件分析可用，但不能标为无损记录。','']
    for r in records:
        m=r['metrics']; report.append(f"- `{r['file']}`：mode={r['mode']}，平均飞轮 {m['wheel_rpm']['mean']:.1f} rpm，慢修正均值 {m['slow_applied_rad']['mean']*DEG:.3f}°，范围 {m['slow_applied_rad']['min']*DEG:.3f}°…{m['slow_applied_rad']['max']*DEG:.3f}°，有效样本 {r['quality']['received_samples']}。")
    report += ['', '## 结论','',
            '1. 四个 On 文件可用于评估慢参考 On 的重复性和抗扰表现。','2. 两次 On 基线状态差异较大：平均飞轮约 358 rpm 与 117 rpm；不能直接把两次平均。','3. 新增 Shadow 文件是无扰动基线，平均飞轮约 764 rpm；它不能提供 Shadow 的抗扰恢复指标。','4. 现在只有 On 的短推记录，没有真正的 Shadow 短推记录，因此不能计算 On 相比 Shadow 的抗扰改善百分比。','5. 下一步必须补做 Shadow 六次短推，并尽量匹配 On 组的初始飞轮状态、roll 基线和推击节奏。','', '## 下一步','', '暂不扫 Ki。先做一对严格配对：Shadow 与 On 都等待相近的初始飞轮转速（建议差异不超过 100 rpm），再按相同的 30/50/70/90/110/130 s 六次短推。']
    (Path(__file__).parent/'report_20261106_round2.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    print('\n'.join(report))

if __name__ == '__main__': main()
