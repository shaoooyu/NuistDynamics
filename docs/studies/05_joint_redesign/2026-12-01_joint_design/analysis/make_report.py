"""Summarize deterministic screening without interpreting model counts as odds."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
r=json.loads((OUT/'full.json').read_text())
runtime=json.loads((OUT/'runtime_verification.json').read_text())
base=r['summary']['P2_current'];j1=r['summary']['joint_firm']
names=['P2_current','joint_firm','joint_fast','fast_gain_0.95','runtime_joint','runtime_response']
labels=['Current P2','J1 joint feedback','Research fast joint','Fast gain 0.95','Rejected runtime joint','Response 1.2 only']
noise=lambda n:100*(r['synthetic_rate_noise_gain'][n]['20.0']/r['synthetic_rate_noise_gain']['P2_current']['20.0']-1)
table='\n'.join(f"| {label} | {r['summary'][n]['failed']} | {r['summary'][n]['new_failures']} | {r['summary'][n]['peak_rpm_change_pct'][1]:+.2f}% | {r['summary'][n]['recovery_s_change_pct'][1]:+.2f}% | {noise(n):+.2f}% |" for n,label in zip(names,labels))
scene_rows=[]
for sn in r['scenes']:
    a={x['model']:x for x in r['rows'] if x['candidate']=='P2_current' and x['scene']==sn}
    b={x['model']:x for x in r['rows'] if x['candidate']=='joint_firm' and x['scene']==sn}
    good=[(a[i],b[i]) for i in a if a[i]['trip_s']<0 and b[i]['trip_s']<0]
    peak=[100*(y['peak_rpm']/x['peak_rpm']-1) for x,y in good]
    rec=[100*(y['recovery_s']/x['recovery_s']-1) for x,y in good if x['recovery_s'] is not None and y['recovery_s'] is not None and x['recovery_s']>1e-6]
    scene_rows.append(f"| {sn} | {sum(x['trip_s']>=0 for x in a.values())} → {sum(x['trip_s']>=0 for x in b.values())} | {np.median(peak):+.2f}% | {min(peak):+.2f}～{max(peak):+.2f}% | {np.median(rec):+.2f}% |")
fig,ax=plt.subplots(1,2,figsize=(12,4.6),layout='constrained')
x=np.arange(len(names))
ax[0].barh(x,[r['summary'][n]['failed'] for n in names],color=['#777777','#007f70','#4e79a7','#9b8b62','#c65151','#7a6599'])
ax[0].set_yticks(x,labels);ax[0].invert_yaxis();ax[0].set_xlabel('Failed model/scenario combinations (out of 3070)')
ax[0].set_title('Sensitivity counts, not probabilities')
for n,label in zip(names,labels):
    ax[1].scatter(noise(n),-r['summary'][n]['peak_rpm_change_pct'][1],s=45)
    ax[1].annotate(label,(noise(n),-r['summary'][n]['peak_rpm_change_pct'][1]),xytext=(4,5),textcoords='offset points',fontsize=8)
ax[1].set(xlabel='20 Hz rate-noise gain change (%)',ylabel='Median wheel-peak reduction (%)',title='Benefit / noise tradeoff (conditional model results)')
ax[1].set_xlim(-3,58);ax[1].set_ylim(-.8,10.8);ax[1].grid(alpha=.2)
fig.savefig(OUT/'candidate_tradeoffs.png',dpi=170)
text='''# 联合反馈设计与旧方案审计

日期：2026-12-01。仅动量轮，暂不做专门启动优化、前叉协同或周期附加阻尼。不要求先补采数据。

## 结论及交付

推荐进入简单实机试验的候选是 **J1**：实际角度反馈+10%、角速度反馈+15%、轮速倍率由1.5→1.75、平衡参考截止频率由0.4→0.5Hz；输出记忆响应倍率仍为1，fast仍为ON/2档。

已实现 `lqr.feedback_profile=1` 选择两项新反馈；其它参数通过同一次STOP事务明确设置。默认及旧Flash迁移仍为profile0，不自动启用J1。它是反馈参数族筛选结果，不是重新求解Riccati方程的全局最优解。

报告使用已有模型、上一轮撤载辨识结果及生产C内核。新增52个撤载比值模型与旧255个模型合并，但不因拟合中心变了就替换固件里的观测器模型比值。

## 1. 沿用旧方案的审计结果

| 项目 | 发现 | 本轮处理 |
|---|---|---|
| 旧PID/dynamic K/W | LQR ON时只是比较支路；真正的反馈是离散LQR系数 | 继续保留独立比较，J1直接改变实际反馈；没有再调旧K/W冒充LQR改进 |
| fast与response=1绑定 | 补偿使用固定`1-APP_LQR_MEMORY`，因此以前只能禁止非单位response | 改用实际`1-memory_actual`，参考约束同步使用实际角度/记忆系数；解除实现限制 |
| 旧slow.limit约束 | equilibrium ON已接管实际参考，旧范围仍可能拒绝新配置 | 只在旧参考拥有输出时检查旧范围；equilibrium ON检查自身范围；SHADOW仍保留旧路径检查 |
| 旧momentum.slew依赖 | equilibrium ON下shadow只监测，却仍要求其限速≥旧slow限速 | 只在旧参考协调/候选实际参与运算时检查该关系；切回旧路径重新验证 |
| 候选172的角度/角速度系数 | 之前主要调轮速/response，未联合改变两项基础反馈 | 本轮两项均进入筛选，增加可选J1反馈档 |
| J/G、Jw/G、G_nom | 源自旧命令等效模型，未独立标定真实重心/总惯量 | 对新撤载中心做消融试验；直接换模型新增3个初筛失败，因此保留原系数并扩大不确定模型族 |
| 0.4Hz慢参考带宽 | 是曾经筛选出的基线，不是物理定律 | 0.3/0.5/0.6Hz均参与筛选；单独加到0.5/0.6不总有利，J1以0.5Hz联合验证 |
| fast=0.85/2Hz | 是硬件验证过的2档 | 探索0.65/0.95增益、1.6/2.4Hz；J1保留原2档，避免进一步叠加高频代价 |
| 残差Ki、leak=0.1/s | 安静条件下的小残差校正，不是主要偏载跟踪器 | Ki=0和leak=0消融未产生足够一致的收益；保留，并明确尚未独立校准 |
| 行进两圈均值、fallback、0.05°/s | 静止持载数据不验证其行进合理性；仍属现有低速工况设计 | 保留，不声称本轮J1已解决行进/转弯；后续应独立审计慢参考行进路径 |
| 力矩换算与1.6Nm | 名义命令换算及软件限值，不是完整转速/电压/温度下的已标定可用力矩包络 | 不提高限值；加入已有非线性执行器压力假设，但不把它当FOC标定 |
| 旧文档/协议分支 | 文档仍写fast只能response=1；PC配置解码是长嵌套版本判断 | 更新当前入口，历史试验标为历史；PC版本选择改为显式注册表 |

因此，既没有把全部旧实现都当成必须保留，也没有仅因“旧”就删除已有实测支撑的滤波、保护与基线。

## 2. 筛选设计与模型界限

- 初筛：27候选×29个覆盖代表模型×10场景=7830条轨迹。
- 全集复核：6候选×307模型×10场景=18420条轨迹。
- 生产实现核对：原档、J1、仅response1.2各3070条，共9210条额外轨迹。
- 当前生产内核参与所有运行；研究候选只在临时副本修改宏，不写硬件。

307模型组成：255个既有命令等效模型；52个追加模型来自整份记录留出拟合的成对G/Jw、J/Jw，以及单事件极值。后者条件采用Jw=0.0085858655，将机体和飞轮的执行器延迟设为相同4/14ms作为两档敏感性假设。追加模型没有把J与G的独立区间任意拼成角点。

**旧模型的重要结构局限**：机体和飞轮使用不同的命令等效延迟，这不是严格共享同一机械反作用力矩的物理模型。保留它用于覆盖此前频响拟合；新增同延迟模型用于检查角动量一致的另一种结构，不能将两族都视作已经精确辨识的实体。

场景覆盖0.6Nm持载、60秒负载、缓慢加载/较快卸载、接触冲击、二次接触、短推、加载引起质量/惯量变化、附加8ms延迟和非线性执行器压力。加入质量的假设为ΔG=12、ΔJ=0.635，未模拟物品接触时的动量重置；执行器压力来自历史经验假设，不是新的FOC标定。

输入角度按理想已估计角度处理；没有把CH040保持输出、姿态observer误差和行进耦合完整放入闭环。高频代价单独用同幅度合成角速度噪声、固定参考计算。该噪声传递量不是实测电流噪声。

失败定义：输出非有限、飞轮≥3000rpm或车身角度≥15°。恢复定义：卸载后轮速≤100rpm、倾角≤0.05°、滤后角速度≤0.3°/s，且后续持续满足，至少留5秒确认。**未失败不等于性能合格**，另统计未恢复、持载末段RMS和峰值。

模型/场景计数没有概率意义；中位变化是对共同成功的配对轨迹求统计，不能换算为比赛成功率。

## 3. 全模型结果

每个候选均为3070个组合。负变化表示指标下降；峰值/恢复变化只在共同成功且指标存在的轨迹中计算。

| 候选 | 失败组合 | 原档成功而候选失败 | 飞轮峰值中位变化 | 恢复时间中位变化 | 20Hz噪声增益变化 |
|---|---:|---:|---:|---:|---:|
'''+table+'''

J1将失败组合160→66，挽回94个、无新增失败。按模型族分别为旧模型48→15、新追加模型112→51；不能把大量追加边界失败解读为实机已有同等故障比例。

J1共同成功轨迹飞轮峰值变化范围−53.29%～−0.48%，中位−8.96%；恢复中位改善8.11%，但最差增加16.92%，绝对最长增加1.35秒。倾角峰值绝对变化最差+0.067°。因此推荐试验J1，但不称其所有指标都优于原档。

Research fast joint把失败降到24，但20Hz噪声增益增加36.94%，故本轮不做默认或首测档。Rejected runtime joint虽然总体失败较少，却新增41个原档成功而其失败的组合，直接排除。仅response1.2没有新增失败，但飞轮峰值中位只改善2.50%，20Hz代价19.86%，不是本轮首选。

### J1按场景分解

| 场景 | 原档→J1失败数/307 | 飞轮峰值中位变化 | 飞轮峰值变化范围 | 恢复时间中位变化 |
|---|---:|---:|---:|---:|
'''+ '\n'.join(scene_rows)+'''

持载末段不能只看百分比：60秒持载中位RMS已经从0.017rpm到0.014rpm，数值远小于实测噪声，不能宣称显著实机改善；两方案在个别模型上仍有约659rpm的持载末段RMS。0.6Nm/12秒持载末段RMS中位由30.35→26.54rpm；所有共同成功场景的持载窗口RMS最大增加29.88rpm（短推等场景的短窗口不是静态持载评价）。J1主要改善加载/卸载瞬态及部分压力模型，并未消除所有模型失配。

![候选取舍](candidate_tradeoffs.png)

## 4. 固件实现与验证

新增末尾 `lqr.feedback_profile`：0原反馈，1联合反馈。档1的基础离散角度系数5.2957656154、角速度系数1.3208554825；共享 `app_balance_lqr_coefficients()` 计算实际系数。对应J1低频角度反馈约140.855、角速度反馈35.1325、轮速反馈0.00663418（均为当前名义力矩单位）。不会改变旧dynamic的K/W字段来实现新反馈。

fast补偿与参考约束使用实际`1-memory`和实际angle系数。数学上保证改变response后，固定输入下快补偿目标的DC力矩含义不因漏乘倍率而改变；参考限幅仍使用包含快补偿非线性限幅的完整映射。新档实际ON与影子状态的记忆独立，参数仍只能STOP修改。

原档profile0/response1共80000周期，原输出及完整debug结构17,600,000字节逐字节不变。生产J1与临时筛选版本在3070个组合上的峰值、限幅时长、失败时间等被比较指标差异全为0；这是明确指标一致，不夸称所有闭环状态逐tick一致。仅response1.2的生产乘法与临时宏预舍入不同，最大轮速峰值差0.1352rpm、角度0.003064°、限幅时长2ms，失败类别和时刻无差异；该项没有声称精确相等。

配置v17/66字段、Flash v18/1624字节。旧v5～v17按原迁移规则加载，新增档位默认0，开机不写Flash。复用上一轮统一存储框架，只增加一条布局和字段；全部6槽、CRC及203个双字位置的中断写入通过。没有退回为每个版本新建一份永久缓存。

13组C测试＋85项Python测试通过；另测response编译关闭变体。覆盖新档影子输出不变、快补偿各档与response1/1.25/1.5组合的限幅、准确参考约束、配置保存、实际编码→解码→系数与补偿审计。Release编译通过：RAM124704B/131072B，Flash197068B。此处不是实机栈高水位或周期时间测量。

当前提供的是新候选和可回退实现，没有烧录、没有自动开启。旧模型名`incremental_172_v1`仍描述同一递推形式，新的配置字段和实际系数明确区分J1；`analyze_lqr.py`已经按反馈档核验系数，旧数据默认profile0。

## 5. 接下来怎么做

可以不采集先简单测试。烧录后先用原档确认参数恢复；STOP下切换完整J1组合，空载1～2分钟，再同一物品左右各20～30秒，关注新增振动、加载/撤载飞轮峰值和恢复。无需先测profile21/22，也不需要加重物品或做极限推车。

完整切换、回退及可选采集命令见 [NEXT_TEST.md](NEXT_TEST.md)。当前不同时改变FOC、observer、trim或行进门控。原参数导出后可随时恢复。先静止验收J1；其行进性能并非本轮仿真已验证结论。

后续重点仍是共同动力学与变化平衡点的联合估计，以及真实噪声、执行器约束下的闭环验证。此次复用了上一轮按事件消除零点的模型族，并完成联合控制筛选；尚未把连续平衡点漂移估计器部署到主控，也没有把静止数据当作行进辨识。

## 复现及来源

- `screen.py`：初筛及全模型扫描；`pilot.json`、`full.json`包含全部候选、模型、场景、逐条指标和源码哈希。
- `verify_runtime.py`、`runtime_verification.json`：生产实现对照，三组共9210条。
- 新模型来源：`../../2026-12-01_control_cleanup/analysis/cross_validation.json`，其中包含4份实测来源路径和SHA256。
- 旧模型来源：`../../2026-11-27_lqr_trial/analysis/lqr_reserve_scan.json`；系统离散化复用`2026-11-29_equilibrium_v2/analysis/verify.py`。
- 原场景及C试验台复用`2026-11-30_fast_design/analysis/joint_screen.py`与第二轮独立评估，只扩展指标，不改原报告。

```
python -X utf8 experiments/2026-12-01_joint_design/analysis/screen.py --full --candidates joint_firm joint_fast fast_gain_0.95 runtime_joint runtime_response
python -X utf8 experiments/2026-12-01_joint_design/analysis/verify_runtime.py
python -X utf8 experiments/2026-12-01_joint_design/analysis/make_report.py
```

本工程tools/tests/experiments受既有.gitignore排除，本轮文件都已写入磁盘；不能用普通git diff是否显示它们来判断是否完成。
'''
(OUT/'REPORT.md').write_text(text,encoding='utf8')
print(OUT/'REPORT.md')
