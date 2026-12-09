"""Session audit: original CSV/bin remain untouched; no missing-sample interpolation."""
from pathlib import Path
import io
import json
import re
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'tools'))
from debug_binary import CaptureDecoder

def read(path):
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    header = next(x for x in lines if x.startswith('tick,'))
    a = np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and not x.startswith('#') and x != header)), delimiter=',', ndmin=2)
    d = dict(zip(header.split(','), a.T))
    tuning = next(x for x in lines if x.startswith('# tuning '))
    tuning = {k: float(v) for k,v in re.findall(r'(\w+)=([^ ]+)', tuning)}
    sink = io.BytesIO()
    decoder = CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as f:
        while block := f.read(65536): decoder.feed(block)
    q = decoder.quality()
    decoded_rows = [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]
    original_rows = [x for x in lines if x and x[0].isdigit()]
    assert decoded_rows == original_rows, path
    q['end'] = decoder.end
    q['begin'] = decoder.begin
    return d, tuning, q

def stats(x):
    return dict(mean=float(np.mean(x)), std=float(np.std(x)), rms=float(np.sqrt(np.mean(x*x))),
                min=float(np.min(x)), max=float(np.max(x)), p95_abs=float(np.percentile(np.abs(x),95)))

def window(d, t0, t1, clock='ms'):
    t = d[clock] * (.001 if clock=='ms' else .002)
    return (t >= t0) & (t < t1)

def metrics(d,m):
    return {k:stats(d[k][m]*scale) for k,scale in [('roll_rad',180/np.pi),('rate_rad_s',180/np.pi),
        ('wheel_rpm',1),('torque_cmd_nm',1),('iq_ma',.001)]}

records=[]; datasets={}; events=[]
for folder in ['2026-11-1_balance_baseline','2026-11-1_identification']:
    for path in sorted((ROOT/'experiments'/folder/'raw').glob('*.csv')):
        d,tuning,q=read(path)
        ident='ident_phase' in d
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
        m=valid & ((d['ident_phase']==2) if ident else np.ones(len(valid),bool))
        r=dict(file=str(path.relative_to(ROOT)), name=path.stem, identification=ident,
               tuning=tuning, quality=q, samples=len(valid), valid_balance_samples=int(valid.sum()),
               duration_s=float((d['tick'][-1]-d['tick'][0])*.002), metrics=metrics(d,m),
               balance_metrics=metrics(d,valid), missing_fraction=q['unavailable_transmitted']/q['end']['samples'],
               max_gap_ms=float(np.max(np.diff(d['tick']))*2),
               faults=sorted(set(d['faults'].astype(int).tolist())))
        K=tuning['rate_kp']*tuning['roll_kp']; W=K*tuning['speed_kp']
        predicted=K*(d['roll_rad']-tuning['upright_rad'])+(tuning['rate_kp']+W)*d['rate_rad_s']+W*d['wheel_rpm']*np.pi/30
        base=d['base_nm'] if ident else d['torque_cmd_nm']
        r['controller_identity_max_error_nm']=float(np.max(np.abs(predicted[valid]-base[valid])))
        r['dt_ms_values']=np.unique(np.diff(d['ms'])[np.diff(d['tick'])==1],return_counts=True)[0].tolist()
        r['ack_lag']=stats((d['tx_seq'][valid]-d['ack_seq'][valid])%65536)
        if ident:
            r['phase_counts']={str(int(p)):int(np.sum(d['ident_phase']==p)) for p in np.unique(d['ident_phase'])}
            r['reasons']=np.unique(d['ident_reason']).tolist()
            r['sum_error_nm']=float(np.max(np.abs(d['torque_cmd_nm'][valid]-base[valid]-d['applied_nm'][valid])))
            r['requested_applied_error_nm']=float(np.max(np.abs(d['requested_nm']-d['applied_nm'])))
            r['events']=[]
            for onset in (5000,15120):
                run=(d['run_id']==9003)
                t=(d['ident_tick']-onset)*.002
                pre=valid&run&(t>=-1)&(t<0)
                pulse=valid&run&(t>=0)&(t<.24)
                response=valid&run&(t>=0)&(t<.5)
                sign=float(np.sign(np.mean(d['applied_nm'][pulse])))
                e=dict(file=path.stem,onset_tick=onset,sign=sign,pulse_samples=int(pulse.sum()),
                    pulse_missing=120-int(pulse.sum()),peak_nm=float(np.max(np.abs(d['applied_nm'][pulse]))),
                    observed_impulse_nm_s=float(np.sum(d['applied_nm'][pulse])*.002), responses={})
                # 100 ms bins; average observed points only, preserve missing counts.
                curves={}
                for key,scale in [('roll_rad',180/np.pi),('rate_rad_s',180/np.pi),('wheel_rpm',1),('torque_cmd_nm',1),('iq_ma',.001)]:
                    y=d[key]*scale
                    y0=float(np.mean(y[pre]))
                    val=sign*(float(np.mean(y[response]))-y0)
                    # Quiet pre-excitation pseudo-onsets, same pre/post windows.
                    placebo=[]
                    for pseudo in np.arange(1.,9.01,.5):
                        b=valid&run&window(d,pseudo-1,pseudo,'ident_tick')
                        a=valid&run&window(d,pseudo,pseudo+.5,'ident_tick')
                        if a.sum()>200 and b.sum()>400: placebo.append(float(np.mean(y[a])-np.mean(y[b])))
                    e['responses'][key]=dict(signed_mean_0_to_0_5=val, placebo_std=float(np.std(placebo)))
                    curves[key]=[sign*(float(np.mean(y[valid&run&(t>=b)&(t<b+.1)]))-y0) for b in np.arange(-1,4,.1)]
                e['curves']=curves
                r['events'].append(e); events.append(e)
        else:
            r['last_40s']=metrics(d,valid&(d['tick']>=d['tick'][0]+10000))
        records.append(r); datasets[path.stem if ident else 'base_'+path.stem]=d

groups={}
for r in records:
    if r['identification']: continue
    t=r['tuning']; group='A' if t['rate_kp']==8 and t['speed_kp']>4e-5 else ('B' if t['rate_kp']==8 else 'C')
    r['group']=group; groups.setdefault(group,[]).append(r)
summary={g:{k:float(np.median([r['metrics'][k]['std'] for r in runs])) for k in ['roll_rad','rate_rad_s','wheel_rpm','torque_cmd_nm']} for g,runs in groups.items()}
aggregate={}
for key in events[0]['responses']:
    # Paired events are not independent; uncertainty uses six run means.
    vals=np.array([np.mean([e['responses'][key]['signed_mean_0_to_0_5'] for e in r['events']]) for r in records if r['identification']])
    aggregate[key]=dict(run_means=vals.tolist(),mean=float(vals.mean()),run_sd=float(vals.std(ddof=1)),
                        ci95_halfwidth=float(2.571*vals.std(ddof=1)/np.sqrt(6)))

result=dict(records=records,group_median_std=summary,pulse_aggregate=aggregate,
            methodology='CRC checked raw replay equals CSV; observed samples only; baseline masks require BALANCE/fresh feedback/no fault; relative pulse response subtracts preceding 1 s mean; CI uses 6 independent run-pair means, exploratory, no model fit.')
(OUT/'summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
fig,ax=plt.subplots(3,3,figsize=(14,9),sharex=True,sharey='row')
for i,(key,scale,label) in enumerate([('roll_rad',180/np.pi,'Roll relative to run mean (deg)'),('wheel_rpm',1,'Wheel speed (rpm)'),('torque_cmd_nm',1,'Command torque (Nm)')]):
    for r in records:
        if r['identification']: continue
        d=datasets['base_'+r['name']]; t=(d['tick']-d['tick'][0])*.002
        y=d[key]*scale
        if key=='roll_rad': y=y-y.mean()
        # Plot block means, not interpolated rows.
        tx=[]; yy=[]
        for b in np.arange(0,60,.2):
            mask=(t>=b)&(t<b+.2)
            if mask.any():tx.append(b+.1);yy.append(float(np.mean(y[mask])))
        col='ABC'.index(r['group'])
        ax[i,col].plot(tx,yy,alpha=.8,label=r['name'])
    ax[i,0].set_ylabel(label)
    for col in range(3):ax[i,col].grid(alpha=.25)
for col,g in enumerate('ABC'):
    ax[0,col].set_title('Group '+g);ax[0,col].legend(fontsize=8)
    ax[-1,col].set_xlabel('Time from capture start (s)')
fig.tight_layout();fig.savefig(OUT/'baseline.png',dpi=160);plt.close(fig)
fig,ax=plt.subplots(3,1,figsize=(10,9),sharex=True)
for i,key in enumerate(['roll_rad','rate_rad_s','wheel_rpm']):
    curves=np.array([e['curves'][key] for e in events]); x=np.arange(-1,4,.1)+.05
    for c in curves:ax[i].plot(x,c,color='gray',alpha=.3,linewidth=.7)
    ax[i].plot(x,curves.mean(axis=0),color='navy',label='Mean of 12 sign-aligned pulses')
    ax[i].axvspan(0,.24,color='orange',alpha=.2);ax[i].axhline(0,color='black',linewidth=.5)
    ax[i].set_ylabel({'roll_rad':'Relative roll (deg)','rate_rad_s':'Relative rate (deg/s)','wheel_rpm':'Relative speed (rpm)'}[key]);ax[i].grid(alpha=.25)
ax[0].legend();ax[-1].set_xlabel('Time from pulse onset (s), 100 ms observed-sample bins')
fig.tight_layout();fig.savefig(OUT/'pulse_response.png',dpi=160);plt.close(fig)
print('BASELINE medians std',json.dumps(summary))
for r in records:
    print(r['name'],r.get('group','ident'), 'loss',round(100*r['missing_fraction'],3),'gap_ms',r['max_gap_ms'],
          'roll_std_deg',round(r['metrics']['roll_rad']['std'],5),'rate_std_deg_s',round(r['metrics']['rate_rad_s']['std'],4),
          'rpm_mean_std',round(r['metrics']['wheel_rpm']['mean'],1),round(r['metrics']['wheel_rpm']['std'],1),
          'torque_std',round(r['metrics']['torque_cmd_nm']['std'],4),'identity_err',r['controller_identity_max_error_nm'])
print('PULSE AGGREGATE',json.dumps(aggregate))
print('PULSE MISSING',[(e['file'],e['onset_tick'],e['pulse_missing']) for e in events])

report=['# 2026-11-01 基线与小激励数据分析',
    '', '## 结论', '',
    '9 次基线和 6 次辨识均已检查，原始 BIN 重新进行 CRC/序号校验并解码，数值行与原 CSV 完全一致。用户确认基线在进入平衡后开始，几乎没有外部扰动。未纳入旧 0013。',
    '6 次辨识均到达 DONE，原因码为 0。小激励已按记录正确叠加，但这批 ±0.005 Nm、240 ms 脉冲还未给出稳定可重复的车身响应。暂不据此发布 J、h、闭环极点或“最优增益”。',
    '这是数据审计、基线比较及脉冲可辨识性初筛；没有把低信噪比数据强行拟合成物理参数，也没有进行完整的系统辨识模型选择。',
    '', '## 数据质量', '',
    '|记录|丢失样本/提交样本|CRC错误|最大相邻样本间隔 ms|元数据完整|',
    '|---|---:|---:|---:|---|']
for r in records:
    q=r['quality'];report.append(f"|{r['name']}|{q['unavailable_transmitted']}/{q['end']['samples']} ({100*r['missing_fraction']:.3f}%)|{q['crc_errors']}|{r['max_gap_ms']:.0f}|{q['metadata_complete']}|")
report += ['', '全部有正常 END；板端 dropped、overruns、uart_errors、tx_aborts 均为 0。全部 complete_without_loss=false。损坏发生在端到端传输/接收链路，现有统计不能定位到无线、线缆、USB 或电脑中的具体环节。',
    '基线 run_002 丢失了 debug_stream_v1 元数据；BEGIN、tuning 和列名仍在，允许在明确披露缺头的条件下做数值描述，本报告没有补写原始文件。',
    '有效片段可继续使用，不能把所有数据一律作废；也不能删除缺样后把剩余点当成严格 500 Hz 连续序列。拟合须按 tick/ms 时间轴或按无缺样片段进行。',
    '', '## 基线参数与表现', '',
    '下表为每组三次运行各自去均值标准差的中位数。角度是 IMU roll，不等于已经标定的真实车身倾角。',
    '|组|文件|rate P|roll P|speed P|roll 标准差 °|角速度标准差 °/s|轮速标准差 rpm|力矩指令标准差 Nm|',
    '|---|---|---:|---:|---:|---:|---:|---:|---:|']
for g,runs in groups.items():
    t=runs[0]['tuning'];s=summary[g]
    report.append(f"|{g}|{', '.join(r['name'] for r in runs)}|{t['rate_kp']:g}|{t['roll_kp']:.2f}|{t['speed_kp']:.5f}|{s['roll_rad']:.4f}|{s['rate_rad_s']:.4f}|{s['wheel_rpm']:.1f}|{s['torque_cmd_nm']:.4f}|")
report += ['', 'B 相对 A 的三项中位数：roll 标准差约低 16%，角速度约低 14%，力矩指令约低 13%；轮速标准差约高 29%。这些是本批描述统计，不是随机配对实验得出的因果收益。只有三次独立运行，不应把每个 2 ms 样本当成独立重复来计算极小的 p 值。',
    'C 未表现出明确优势。B 值得作为后续候选，但不能称为局部或全局最优。特别是 run_005 平均轮速约 898 rpm、最大约 1070 rpm，说明降低 speed P 的同时必须关注轮速储备。不同初始平衡点导致的平均轮速差异不能归因于参数本身。',
    '逐次均值和标准差见 summary.json。谱密度、稳定裕度、物理参数尚未由本次初筛确定。',
    '', '![基线比较](baseline.png)', '', '## 小激励执行与响应', '',
    '全部辨识使用 C 参数：rate P=9，roll P≈11.56，speed P≈0.00005，I/D=0。profile 1 是先正后负，profile 2 是先负后正；每个文件都包含两个脉冲，不能只按文件名给整个运行乘一个符号。',
    '每次辨识的基线为 10 s，第一次脉冲从 ident_tick=5000 开始，第二次从 15120 开始。单脉冲 240 ms，含 20 ms 上升、200 ms 平台和 20 ms 下降；两脉冲之间及最后各恢复 20 s，总实验约 50.48 s。',
    '12 段脉冲中 11 段完整；profile_002 第一个脉冲丢 1 点。记录中 requested_nm=applied_nm；BALANCE 段 torque_cmd_nm=base_nm+applied_nm，最大残差约 6e-9 Nm。证明软件注入和记录一致，不等于电机物理输出力矩已验证。',
    'applied_nm 是限幅检查后的附加力矩指令，不是测得的轴力矩。实际轴力矩还受电流跟踪、力矩常数、延迟等影响。',
    '5 mNm 按现用 0.032 Nm/A 对应约 0.156 A 附加电流指令。辨识内部基线力矩指令标准差约 0.039–0.092 Nm；脉冲幅值比这个背景小约 8–18 倍。该比值只是信噪比警示，不能单独证明不可辨识。',
    '下面再检验实际重复性：每个脉冲减去前 1 s 均值，按该脉冲正负方向对齐，取后 0–0.5 s 均值；先在每次运行内平均两个脉冲，再用六次运行给出探索性 t 区间。未插值；区间依赖运行独立和近似分布假设，并非全时间响应的同时置信带。',
    '|量|符号对齐后的平均变化|探索性约95%区间|', '|---|---:|---:|']
for k,label in [('roll_rad','roll / °'),('rate_rad_s','角速度 / °/s'),('wheel_rpm','轮速 / rpm')]:
    a=aggregate[k];v=a['mean'];h=a['ci95_halfwidth'];report.append(f'|{label}|{v:.5f}|[{v-h:.5f}, {v+h:.5f}]|')
report += ['', '三个区间均跨零，各次响应正负不一致。这个窗口检验无法排除某些频率存在可测响应，但不足以支持当前直接进行可信的车身参数估计。曲线中较晚的峰值也不能直接认定为系统脉冲响应。',
    '', '![正负对齐的脉冲响应](pulse_response.png)', '', '## 对前述理论与操作建议的修正', '',
    '1. 减去每次平均 roll 仅消除常量偏置，不能消除缓慢漂移、IMU 旋转/比例误差，或轮胎/车头姿态改变的动力学。基线角度目前用于保护与分析参考，并不会自动标定物理零点或改写控制器 upright。',
    '2. 独立激励 v=applied_nm 用于辨识闭环“激励→状态”响应；被控对象的输入应区分总力矩指令 u=torque_cmd_nm 和实际电机力矩。闭环中直接回归 u 与状态容易受反馈相关噪声影响。后续可使用已知独立激励作工具变量，或进行周期平均、闭环预测误差拟合。频域比值 S_yv/S_uv 可用于估计总指令到输出的对象响应，但要验证输入相关性、相干性、线性与噪声假设；若用总指令作为输入，模型包含执行器。',
    '3. 即使取得有效系数，也不一定能唯一分离 h、车身惯量、IMU 比例与 Kt。质量 15.8 kg、g=9.7949 已知；h 未知，不代入 0.4 m。当前 0.008352841 kg·m² 只是飞轮，转子与连接件未计入。',
    '4. 现有多正弦档位的 5/10 mNm 是保守峰值上界，不是每个频点的幅值，更不是 RMS。10 个正弦按 1/10.01 缩放，稳态总 RMS 理论约 1.12/2.23 mNm，因此不能指望直接换 profile 5 就有更大的响应。',
    '', '## 下一步操作', '',
    '先保持 C 参数继续辨识，便于与这六次记录比较；这不表示 C 最优。普通基线已足够进行本轮描述分析，无需把相同九次全部重做。',
    '先用当前链路做 20–30 s 普通 bin 采集检查。目前源码 APP_DEBUG_UART 已为 1，即工程定义的有线 DAPLink 通道，但记录不能证明当时烧录的版本和实际链路。若本批已经走有线，优先检查或对比 USB 线、USB 端口、串口桥及接收链路，不要把缺帧先归因于无线。若本批仍走无线，再比较有线。主机与板端波特率须匹配；只有台架核实后才能定位环节。不要为掩盖缺帧而把辨识采样率降到不支持的 250 Hz。',
    '链路确认后先做一次 profile 3（±0.01 Nm），检查保护是否触发、响应是否比背景清楚，再决定 profile 4 及重复。沿用 C 参数、相同安装/胎压/车头姿态，启动辨识时轮速绝对值须低于 500 rpm，试验中 800 rpm 保护保持不变。保证防倒装置不在正常平衡时施加接触力。',
    '```powershell',
    'python tools/record_identification.py COM12 experiments/2026-11-1_identification_next/raw/profile_003.csv --profile 3',
    '```',
    'COM12 换实际端口。STOP 下启动脚本，用原方式进入平衡，稳定后按 Enter；先观察本次完成状态再增加次数。若 10 mNm 仍被背景淹没，下一版应设计更长的独立重复激励/重新分配多正弦各频点能量和稳态平均周期，而不是继续大量复制 5 mNm 短脉冲，或立即大幅加力矩。',
    '对参数优劣的下一轮实验，应另做 A/B/C 交错顺序、相近轮速与基线条件的重复比较，评估 roll/rate、控制量、轮速储备和扰动恢复；不应在同一辨识文件内修改增益。',
    '', '## 文件与复现', '',
    '本目录 summary.json 保存逐次统计、END 计数、脉冲样本数量和响应统计；analyze_session.py 可复算。原始 CSV/BIN/quality.json 未改写；未改固件或控制参数。',
    '```powershell', 'python experiments/2026-11-1_identification/analysis/analyze_session.py', '```', '', '原始来源：']
for r in records:
    p=ROOT/r['file'];report.append(f"- [{r['file']}]({p.as_posix()})，以及同名 .bin（原始重解码校验）。")
(OUT/'report.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
