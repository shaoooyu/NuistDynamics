"""Compare both D50 trials with RF2; report repeatability without causal claims."""
import json
import numpy as np
import analyze as s
P=s.OUT/'repeat';r=json.loads((P/'metrics.json').read_text());ss=json.loads((P/'sensitivity.json').read_text())
first_s=json.loads((s.OUT/'sensitivity.json').read_text())
names={'RF2':r['files']['RF2'],'D50_1':r['first_D50'],'D50_2':r['files']['D50']}
labels={'load_L':'第一侧加载','release_L':'第一侧撤载','load_R':'第二侧加载','release_R':'第二侧撤载'}
data={n:s.a.load(s.Path(v['path'])) for n,v in names.items()}
table=[];decay=[];holds=[]
for en,label in labels.items():
    e=[v['events'][en] for v in names.values()]
    table.append('| '+label+' | '+' / '.join(f"{x['wheel_peak_rpm']:.1f}" for x in e)+' | '+' / '.join(f"{x['recovery']['joint_filtered']['recovery_s']:.3f}" for x in e)+' | '+' / '.join(f"{x['clip_occupancy_s']*1000:.0f}" for x in e)+' |')
for en in ['release_L','release_R']:
    vals=[first_s['RF2']['events'][en]['decay80to20_s'],first_s['D50']['events'][en]['decay80to20_s'],ss['D50']['events'][en]['decay80to20_s']]
    decay.append('| '+labels[en]+' | '+' | '.join(f'{v:.3f}' for v in vals)+' |')
for n,v in names.items():
    for side,h in v['holds'].items():holds.append(f"| {n}/{side} | {h['duration_s']:.2f} | {h['wheel_mean_rpm']:+.2f} | {h['wheel_abs_p95_rpm']:.1f} | {h['control_error_rms_deg']:.5f} |")
# Explicit baseline-window sensitivity for the newly observed precursor.
d=data['D50_2'];ev=names['D50_2']['events']['load_L'];start=ev['onset_s'];tail=names['D50_2']['holds']['L']['reference_mean_deg'];t=s.a.time(d)
baseline=[]
for a,b in [(start-12,start-2),(start-4,start-1),(start-2,start-.5)]:
    q=s.h.state(d,a,b);mask=s.a.mask(d,start-2,start+8);inc=float(max(abs(d['wheel_rpm'][mask]-q['wheel_mean_rpm'])))
    baseline.append(dict(window_s=[a,b],wheel_mean_rpm=q['wheel_mean_rpm'],reference_step_deg=tail-q['reference_mean_deg'],normalized_wheel_increment=inc/abs(tail-q['reference_mean_deg'])))
(P/'baseline_sensitivity.json').write_text(json.dumps(baseline,indent=2),encoding='utf8')
text='''# D50第二条持载记录：重复性与取舍更新

2026-12-02。用户确认仍是前几次同一件较重物品、同一放置位置、左右各约60秒，放稳后完全松手，除放上/取下外未碰车，配置未变。时间顺序为RF2→D50_1→D50_2。

**判断：D50可以作为当前静止持载方向的工作配置继续推进。第二组没有重现第一侧1041rpm高峰值及400ms限幅，四次撤载均自主恢复且无长尾。可重复的优势是峰后衰减更快；撤载峰值并不保证更低。** RF2仍保留为对照，原D50_1加载事件不剔除。

## 本次记录可信度

新记录22:27:48开始、末尾67d376，时长303.538秒，平衡从8.266秒持续到记录结束。正常结束、故障字段始终0，未启用激励。66项配置与D50_1完全一致，与RF2仅feedback_profile不同。主递推/记忆/参考/输出选择审计通过，2914对fast同tick样本重构最大残差4.63微牛米；无observer硬拒绝或预测超时。

有效样本145131，缺6639tick约4.37%，最大间隙24ms；MCU丢样5264、传输不可用1375、CRC错误982。坏帧已剔除。下述峰值为已记录峰值，限幅占用为已记录样本×2ms，不是无缺样连续波形的严格结论。

## 三条记录直接比较

顺序均为RF2 / D50_1 / D50_2。恢复标准仍为轮速≤100rpm、控制角误差≤0.05°、滤后角速度≤0.3°/s，连续满足5秒已观测样本，计起始时间。事件峰值窗口是响应起点前2秒至后8秒。

| 事件 | 轮速峰值rpm | 联合恢复秒 | 限幅名义占用ms |
|---|---:|---:|---:|
'''+ '\n'.join(table)+'''

新D50主响应起点约66.784/125.100/185.188/247.688秒，两侧持载约58.32/62.50秒。

**第一侧加载：** D50由1041.4降到675.1rpm，降低35.2%；fast峰值由0.600降到0.394Nm，主限幅名义占用由400降到0ms。反向预摆由约−252降至−35rpm，说明此前强反向过程不是每次都出现。这不能证明旧事件完全由手法引起，也不能估算其发生概率；它仍是模型接触压力应保留的实测边界。

**第二侧加载：** 两条D50为766.7/750.8rpm，都低于RF2的925.8rpm约17.2%/18.9%。第二条恢复快0.816秒；按参考迁移幅度部分归一化后，两条D50轮速增量仍比RF2低约14.1%/11.7%，但没有独立测量输入力，不能称为严格因果收益。

**撤载峰值的判断需要修正：** 新D50第一侧为657.1rpm，比RF2的604.1rpm高8.77%，因此不再笼统称D50撤载峰值更小。该次参考迁移幅度0.6085°，RF2为0.5362°，差13.5%；轮速增量/迁移幅度归一化后新D50反而低4.52%。原始峰值增加是真实观测，归一化只是描述有效偏载变化，不能替代输入力测量。

## 恢复优势是否重复

峰后轮速相对各自尾段均值，从80%幅度降到20%的时间：

| 事件 | RF2 | D50_1 | D50_2 |
|---|---:|---:|---:|
'''+ '\n'.join(decay)+'''

四次D50撤载的相对缩短约16.6%～19.3%，同方向两次D50的衰减时间相差最多14ms。该描述支持峰后衰减的重复性；它不是完整恢复时间改善16%～19%，也不是已经识别了物理极点。

默认联合恢复：D50第一侧两次3.514/3.726秒，RF2为3.836秒；第二侧两次3.574/3.612秒，RF2为3.682秒。实际缩短0.07～0.322秒、约1.9%～8.4%。不继续用仿真整体16.1%代替实机联合恢复收益。

新D50在75/100/125rpm与0.04/0.05/0.06°九组恢复阈值下，两侧都比RF2快：第一侧0.032～0.276秒、第二侧0.066～0.424秒。起点阈值0.08/0.12/0.16Nm敏感性下，新第一侧恢复3.704～3.742秒，RF2为3.814～3.854秒；新第二侧3.594～3.696秒，RF2为3.678～3.764秒，有小范围重叠。故第二侧几十毫秒的绝对优势精度有限，峰后衰减对时间原点更不敏感。

两侧撤载后继续观测约57.1/52.85秒，默认联合恢复条件未再次失守，15秒后记录到的越界样本数均为0。5秒改10秒驻留结论不变。未见原模型边界的10秒以上额外长尾，但测试未覆盖所有模型压力条件。

## 第一侧主加载前的小波动

约60.3秒有一次独立的小波动：58～63秒内命令峰值0.247Nm、轮速峰值33.8rpm、参考变动约0.036°，随后约66.8秒才出现主要加载响应。用户确认无额外触碰，本分析不擅自认定操作原因。

若把60.3秒作为主加载起点，算法会在大加载尚未开始时找到一个5秒安静区间，错误地报告约0.01秒“恢复”。因此明确分开这段小波动和主要加载，前者保留为记录事实，不能把自动阈值首次触发机械地当作物品加载时刻。

第一侧主动作前的短窗轮速与旧10秒均值不同，已单独复算基线窗口，见baseline_sensitivity.json；本报告的主要决策依赖原始峰值、同配置重复和撤载衰减，不依赖该事件单一归一化数值。

## 持载与高频

统一取撤载前25～5秒：

| 配置/侧 | 持载时长s | 轮速均值rpm | 绝对P95 rpm | 控制误差RMS° |
|---|---:|---:|---:|---:|
'''+ '\n'.join(holds)+'''

新D50持载末段与此前接近，没有持续单向积累；卸载后尾段轮速绝对P95为24.7/24.2rpm。不能用末段略有差别推算更高承重上限。

五阶段等权平均功率的新D50命令频带RMS为：0.2～3Hz 12.871mNm、3～8Hz 4.585mNm、8～20Hz 1.963mNm、20～80Hz 0.897mNm；相对RF2约+6.0%、−0.7%、−10.7%、+2.1%。前值保持替代线性插值后分别约+6.0%、−0.8%、−10.8%、+2.6%。未见明显高频指令放大，但20～80Hz不是每条D50都降低，不能宣称稳定降噪。

## 相比历史J1

J1两次撤载联合恢复4.490/4.470秒；两条D50范围3.514～3.726/3.574～3.612秒。观测上约快17.0%～21.7%/19.2%～20.0%。J1跨日且trim−0.3°，本轮−0.2°，不能全归因于反馈。

第一侧加载J1为608rpm，两条D50为1041/675rpm；第二侧J1为836rpm，两条D50为767/751rpm。此重复组削弱了“D50必然强烈放大第一侧加载”的推断，尚不能证明D50加载峰值全面优于J1。

## 当前决定与后续

按用户持续受力优先、允许少数性能退化的目标，采用D50为当前静止持载方向的工作配置继续分析，保持profile3、response1、wheel1、LP8、equilibrium0.5Hz、fast2 ON。本轮不改任何固件/设备参数，不继续加反馈，不扩大负载。

不要求再补第三条同样记录；目前RF2一次、D50两次已足够支持这个工程选择。下一项离线工作是将D50_1强反向预摆和D50_2轻接触两种轨迹纳入加载约束，同时保留卸载恢复目标。仍需保留RF2/J1回退入口；行进或更强持续扰动不能自动套用本次静止结果。

两条D50不是大量独立随机重复，也没有已知输入力。本报告给重复范围、阈值和缺样处理敏感性，不给无依据的95%收益置信区间。约60秒前置小波动也不被自动删除或误当主加载。

![三条记录事件比较](three_records.png)

来源：[新增D50原始记录](../../20261202_222748_585621_D50_hold60_67d376.csv)；[首轮报告及原始来源](../REPORT.md)。metrics.json保留三条记录的路径、SHA256、全部配置和指标；sensitivity.json保留本轮阈值/频谱复算。

复算：从工程根目录运行 `python experiments/2026-12-02_feedback_pair/analysis/repeat.py`，再运行 `python experiments/2026-12-02_feedback_pair/analysis/repeat_report.py`。首轮metrics.json和报告不被覆盖。
'''
(P/'REPORT.md').write_text(text,encoding='utf8')
fig,axs=s.plt.subplots(2,4,figsize=(15,7),sharex=True,layout='constrained')
for col,en in enumerate(labels):
    for name,v in names.items():
        d=data[name];t=s.a.time(d)-v['events'][en]['onset_s'];ii=np.flatnonzero((t>=-2)&(t<12))[::3]
        axs[0,col].plot(t[ii],d['wheel_rpm'][ii],label=name)
        axs[1,col].plot(t[ii],d['torque_cmd_nm'][ii],label=name)
    axs[0,col].set_title(en);axs[1,col].set_xlabel('Seconds from main response onset')
    for row,label in enumerate(['Wheel rpm','Command Nm']):axs[row,col].set_ylabel(label);axs[row,col].grid(alpha=.2)
axs[0,0].legend();fig.savefig(P/'three_records.png',dpi=150);s.plt.close(fig)
print('Repeat report and plot written; preload baseline sensitivity:',baseline)
