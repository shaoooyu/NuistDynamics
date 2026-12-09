from pathlib import Path
import json,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
d=json.loads((OUT/'full.json').read_text())
o=json.loads((OUT/'observer_timing.json').read_text())
v=json.loads((OUT/'runtime_verification.json').read_text())
noise=d['synthetic_rate_noise_gain'];base=noise['P2_current']
labels={'P2_current':'原P2','J1_LP8':'上一轮J1','J1_f6_s1.2':'J2（J1＋LP6＋response1.2）',
        'firm_f6_s1':'更强主反馈＋LP6','firm_f4_s1.2':'更强主反馈＋LP4＋response1.2',
        'damped_f6_s1':'更强角速度反馈＋LP6','J1_f4_s1.2':'J1＋LP4＋response1.2'}
rows=[]
for name,s in d['summary'].items():
    rows.append(f"| {labels[name]} | {s['failed']} | {s['new_failures']} | {s['peak_rpm_change_pct'][1]:+.2f}% | {s['recovery_s_change_pct'][1]:+.2f}% | {(noise[name]['20.0']/base['20.0']-1)*100:+.2f}% |")
obs=[]
for r in o['records']:
    case=Path(r['path']).stem
    case='EQ2' if 'EQ2' in case else 'P1' if '_P1_' in case else 'P2_heavy' if 'heavy' in case else 'P2'
    a=r['strata'];obs.append(f"| {case} | {a['all']['angle_updates_per_retained_second']:.1f} | {a['motion']['scheduled_equivalent_hz']:.3f} | {a['quiet']['scheduled_equivalent_hz']:.3f} | {a['all']['held_fraction']*100:.1f}% | {r['missing_fraction']*100:.2f}% |")
sens=[]
for mode in v['sensors']:
    sub=[r for r in v['sensitivity_rows'] if r['sensor']==mode]
    counts=[sum(r['trip_s']>=0 for r in sub if r['candidate']==n) for n in ('P2_current','J1_LP8','J1_f6_s1.2')]
    lookup={(r['candidate'],r['scene'],r['model']):r for r in sub}
    new=sum(lookup['J1_LP8',r['scene'],r['model']]['trip_s']<0<=r['trip_s'] for r in sub if r['candidate']=='J1_f6_s1.2')
    sens.append(f"| {mode} | {counts[0]} | {counts[1]} | {counts[2]} | {new} |")

freq=np.geomspace(.1,100,800);z=np.exp(-2j*np.pi*freq*.002)
fig,ax=plt.subplots(2,2,figsize=(12,8),layout='constrained')
colors={'P2':'#666666','J1':'#336B87','J2':'#D47A30'}
for name,fc,response,mult in [('P2',8,1,1),('J1',8,1,1.15),('J2',6,1.2,1.15)]:
    a=1-response*(1-.9624025050933873);t=math.tan(math.pi*fc*.002)
    lp=t/(1+t)*(1+z)/(1-(1-t)/(1+t)*z)
    H=1.1485699847787554*response*mult/(1-a*z)*lp
    ax[0,0].semilogx(freq,20*np.log10(abs(H)),label=name,color=colors[name])
    ax[0,1].semilogx(freq,np.unwrap(np.angle(H))*180/np.pi,label=name,color=colors[name])
ax[0,0].set(ylabel='Rate feedback gain (dB)',title='Actual discrete LP + output memory (isolated q branch)')
ax[0,1].set(ylabel='Phase (deg)',title='Filter and memory must be evaluated together')
for a in ax[0]:a.set_xlabel('Frequency (Hz)');a.grid(alpha=.2);a.legend()
ns=['P2_current','J1_LP8','J1_f6_s1.2'];cols=['#666666','#336B87','#D47A30']
ax[1,0].bar(['P2','J1','J2'],[d['summary'][n]['failed'] for n in ns],color=cols)
ax[1,0].set(ylabel='Failed combinations / 3070',title='Model sensitivity counts, not probabilities')
for i,n in enumerate(ns):
    ax[1,1].plot([float(f) for f in noise[n]],[(g/base[f]-1)*100 for f,g in noise[n].items()],marker='o',label=['P2','J1','J2'][i],color=cols[i])
ax[1,1].set(xscale='log',xlabel='Frequency (Hz)',ylabel='Noise gain change vs P2 (%)',title='Synthetic rate noise, full kernel, fixed reference')
ax[1,1].legend();ax[1,1].grid(alpha=.2)
fig.savefig(OUT/'filter_memory.png',dpi=160);plt.close(fig)

text='''# 补齐有效路径、observer时间特性与联合滤波设计

日期：2026-12-01。此报告接续上一轮联合设计，明确纠正其遗漏：上一轮改变了主反馈与输出记忆，但角速度滤波固定8Hz，observer时间特性也未完成定量审计。因此不能称三项约定已全部完成。

## 1. 当前有效路径与旧滤波去向

以LQR ON、observer ON、equilibrium ON、fast ON/profile2为例：

```text
CH040 roll＋原始q → 姿态observer → θ估计 ─────────────────┐
原始q → 一阶双线性角速度低通（原8Hz） → qf ──────────────┤
相对飞轮速度＋原始q → 绝对轮速Ω ────────────────────────┤
                         u[k]=a·u限幅[k−1]+bθ(θ−r)+bq·qf+bΩ·Ω
θ、原始q、Ω → 平衡点估计滤波 → 参考r、残差修正和约束 ────┤
θ、原始q、Ω → fast两级滤波 → 有界补偿×(1−a) ─────────────┘
                    共用力矩限幅 → 辨识注入 → 最终限幅 → 电机
```

| 旧/现有环节 | 在LQR ON下的作用 | 本轮处理 |
|---|---|---|
| PID各环D滤波 | 旧比较支路；不串在LQR执行通道 | 保留比较用途，不据此调LQR |
| dynamic.cutoff_hz及高低频角速度架构 | 旧比较支路；不串在LQR执行通道 | 已隔离运行故障，本轮补齐启动/ARMING检查隔离 |
| filter.rate.cutoff_hz，原LP8 | 真实q反馈，亦影响安静/运动门控 | 4/6/8/10/12Hz参与交叉筛选；固件、验证器解除等于8的硬锁 |
| LQR输出记忆a | 控制器内部执行状态，对所有反馈增量产生动态作用 | response0.8/1/1.2参与研究；运行范围仍1～1.5，未开放研究值0.8 |
| 姿态observer的0.6Hz | 新角度事件上的校正系数；非全程固定实际带宽 | 审计真实更新时间、弱保持及限速，未直接换算法 |
| equilibrium.cutoff_hz | θ/q/Ω共同滤波和匹配导数估计，不是额外串在q主反馈上的低通 | 上一轮已筛参考带宽，J2沿用J1的0.5Hz |
| fast两级2Hz滤波 | 快扰动补偿估计的内部动态，含q/Ω路径 | 沿用已验证profile2；本轮噪声测试包含其作用 |
| slow.cutoff_hz | 静止残差轮速低通及行进fallback，仍然有效 | 不能当停用旧字段删除；未纳入本轮主回路筛选 |
| 两圈行进均值、保持/fallback | 行进参考支路 | 未被静止数据验证，仍待单独审计 |

LQR ON时旧dynamic诊断故障现在既不会在运行中重置LQR，也不会阻止启动/ARMING。LQR SHADOW或旧控制器执行时仍检查旧支路。输入、姿态、通信、力矩等共用保护未被绕过。存储字段的有限值与单字段范围仍要求有效。

## 2. Observer时间审计

生产代码每2ms预测：`θpred=θprev+(q−bias)·0.002`。只有新包且raw角度数值变化才执行新角度校正，`α=1−exp(−2π·0.6·0.002)`。角度长期保持且满足安静条件8秒后，采用最多0.02Hz、0.003°/s的弱先验校正；运动/辨识/限幅时不使用它。

若新角度每N个周期出现一次、没有其它校正/限幅，小信号误差每秒收缩对应`f_eff=0.6/N`。生产C验证：更新间隔2/10/20/100ms时，对应0.600002/0.120000/0.060000/0.012000Hz。这是校正误差收缩率，不是整个姿态估计器的输入输出带宽；陀螺预测仍每周期运行。

四份已有持载记录，按遥测标志统计保留样本；缺样不插补、不跨缺口验证递推：

| 记录 | 每保留秒新角度次数 | 运动时校正强度Hz | 安静时校正强度Hz | 弱保持占比 | 全记录缺样 |
|---|---:|---:|---:|---:|---:|
'''+ '\n'.join(obs)+'''

运动分组采用原observer的motion标志。上述强度由每周期`−log(1−α)`累计，包含弱保持校正，是时变调度暴露量，不能宣称为实测传感器带宽。校正公式最大残差<4e−11rad；相邻完整周期的陀螺预测最大残差<1e−9rad。源文件及SHA256、裁剪比例、更新时间间隔分位数见observer_timing.json。

结论：主要运动时新角度更新率约465～480Hz，校正强度接近0.6Hz；安静时大量角度保持，使有效校正显著减弱。不能把所有工况一律等效成0.6Hz低通。接收时间和包序号不能识别CH040内部欧拉角计算延迟，当前没有独立角度真值，不能给出该延迟的实测置信区间。

不把距上次“数值变化”的整段时间直接塞入alpha：相同角度可能是真实静止、量化或内部保持，数值变化并非可靠的测量时钟。长时间保持后的首个变化会因此产生大校正，尤其在载荷改变时容易把错误先验拉回。下一版observer若改，应明确预测时钟、测量就绪时钟、保持观测可信度及校正限速；本轮先纳入敏感性，不同时部署另一套observer。

## 3. 卸载模型交叉验证的状态

上一轮已完成4份记录8次撤载、整份记录留出。共同动力学使用每事件独立零点，名义跨记录RMS34.68rpm，旧模型35.70rpm，改善2.85%；8事件4好4坏。不同角度源与起算时间下，48个事件/分析选择的RMS为7.17～120.33rpm。因此保留旧255模型，并增加52个成对参数/延迟假设模型，而非把新拟合中心当精确模型替换。

这些属于使用实测θ/q的条件角动量恒等式预测，测试零点取独立后段；不是自由闭环预测，也不是已部署的连续漂移估计器。完整证据见../../2026-12-01_control_cleanup/analysis/REPORT.md。此次复用结果，未重复宣称重新完成物理标定。

## 4. 主反馈＋角速度滤波＋输出记忆交叉筛选

初筛包括4种主反馈设计×5个低通频率×3个记忆倍率，加2个明确对照，共62候选×29模型×10场景=17980条轨迹（含重复对照）。随后7候选×307模型×10场景=21490条轨迹。使用生产C核，仅在研究副本替换候选系数。参考范围、力矩限幅和fast限幅不提高。

保留原模型限制：旧模型的机体/飞轮等效执行器延迟不同，不是严格共享反作用力矩的物理实体；追加同延迟模型的4/14ms是假设。质量切换没有接触动量重置，基础全模型扫描使用理想估计角度；后节再加入生产observer。失败定义为非有限、轮速≥3000rpm或倾角≥15°，计数不是概率。

| 候选 | 失败/3070 | 比原P2新增失败 | 飞轮峰值中位变化 | 恢复时间中位变化 | 20Hz噪声增益变化 |
|---|---:|---:|---:|---:|---:|
'''+ '\n'.join(rows)+'''

首测建议更新为J2：`feedback_profile=1、filter.rate.cutoff_hz=6、response_scale=1.2、wheel_scale=1.75、equilibrium.cutoff_hz=0.5`。J2是操作组合名称，不是新枚举，仍使用profile1。相对上一轮J1挽回22个组合，没有新增失败；相对原P2挽回116个。

J2相对原P2的共同成功飞轮峰值变化−57.19%～−0.88%，中位−10.45%；恢复中位−7.83%，最差增加1.404秒/17.59%，倾角峰值最差增加0.01361°。相对J1，轮速峰值中位再降2.08%，个别组合最多增加2.56rpm；恢复时间中位增加0.323%，最差增加0.148秒。J2没有全面支配J1。

噪声按固定参考、同幅合成原始q输入测试整个生产核。J2相对P2在1/8/20/40/80Hz的增幅分别为11.28/15.63/9.63/7.92/7.58%；上一轮J1分别为10.81/11.02/11.58/11.66/11.56%。J2降低了较高频的代价，但8Hz代价更大，不能只报20Hz。它们不是实测电流噪声。

为什么LP更慢反而仍值得试：记忆极点从0.9624025降到0.9548830，等效时间常数约52.19ms降到43.32ms；角速度LP从8变6Hz，单独时间常数由约19.9变26.5ms。两者共同塑造幅频/相频，不能只看任意一个截止频率。DC反馈由response归一化保持，J1主反馈的+10%角度/+15%角速度另行显式保留。

![联合幅相与噪声取舍](filter_memory.png)

## 5. 将生产observer放入闭环的敏感性补查

从两模型族取29个代表模型，每配置/传感器假设290组合。原陀螺无随机噪声；偏置±0.005°/s、欧拉角更新/延迟、变化死区是压力假设，不是已辨识的CH040参数。使用当前生产observer完整预测、裁剪、保持和故障逻辑：

| 传感器假设 | 原P2失败 | J1失败 | J2失败 | J2比J1新增失败 |
|---|---:|---:|---:|---:|
'''+ '\n'.join(sens)+'''

fresh2ms为每2ms真实角度；update10_delay10为10ms更新且10ms延迟；update20_delay20为20ms更新且20ms延迟；bias±采用10ms更新/10ms延迟；held005/020每2ms接收包，但角度累计变化小于0.005/0.02°时保持，分别叠加10/20ms延迟及正/负偏置。实际保持机制未知，不能用这些有限场景证明全工况鲁棒性。共3×8×290=6960条代表模型轨迹，其中ideal来自全模型生产核核对，不重复计入额外仿真。

## 6. 实现、验证与下一步

已解除LQR的8Hz硬锁，运行范围4～12Hz；范围仅是允许探索的边界，不表示其中任意组合稳定。默认8Hz、旧Flash值、observer算法均不变。配置仍v17/66字段、Flash仍v18，无需再迁移字段。电脑分析按实际截止频率核验相邻完整帧的双线性滤波递推，缺帧不伪造验证。

生产核对覆盖3×3070组合：原P2与J1被比较指标完全一致；J2运行时float32乘法与研究预舍入宏的最大差为轮速峰值0.08143rpm、倾角峰值0.003179°、限幅时长2ms，失败类别和时刻一致。

13组C suites/variants＋85项Python测试通过，包含5种滤波频率×2种记忆倍率×7个频点的独立复频响对照、非法范围拒绝、启动诊断隔离、6Hz真实编码/解码/滤波递推审计。原档80000周期输出与debug共17600000字节SHA256与上一轮相同。Release编译通过：RAM124704B，Flash197244B。未烧录、未连接设备。旧历史大测试入口缺comm_policy.c的问题仍未作为本轮全量通过来报告。

你可以不采集先验收J2，先空载1～2分钟，再此前同一物品左右各20～30秒；不必先测J1再追着切J2。完整切换/回退见NEXT_TEST.md。新增持续振动时回退原P2，尤其关注8Hz附近噪声代价。行进控制、FOC、转向协同与专门启动优化均未改。

本轮补齐的是：有效滤波路径清单、observer时间审计、包含滤波的联合候选及可运行实现。尚未完成的是：连续平衡点漂移联合辨识、传感器内部延迟真值标定、行进参考路径独立再设计、J2实机收益验证；不把这些列为已交付。

## 复现

`observer_audit.py`生成observer_timing.json；`screen.py`初筛，`screen.py --full --candidates J1_LP8 J1_f6_s1.2 firm_f6_s1 firm_f4_s1.2 damped_f6_s1 J1_f4_s1.2`生成full.json；`verify_runtime.py`生成生产核对和observer压力测试；`make_report.py`生成本报告和图。源码哈希与原始记录哈希均随结果保存。数据源未改动，所有输出留在本analysis目录。
'''
(OUT/'REPORT.md').write_text(text,encoding='utf8')
print(OUT/'REPORT.md')
