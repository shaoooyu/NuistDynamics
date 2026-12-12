# 快扰动补偿与行进参考交接：操作说明

2026-12-02 更新：新增可选`fast.profile=3`，在2档基础上对平衡点估计加4Hz/0.5的有界超前校正，增益0.85、补偿上限0.60Nm不变。元数据为`momentum_fast_v3`，配置/Flash布局不变，旧档保持原行为。新候选T2及其边界见[联合瞬态报告](../studies/05_joint_redesign/2026-12-02_joint_transient/analysis/REPORT.md)，实际操作以[本轮步骤](../studies/05_joint_redesign/2026-12-02_joint_transient/analysis/NEXT_TEST.md)为准。`fast=shadow`不施加任何fast输出，并不保留旧2档ON；当前已实测基准仍为J1。

2026-12-01 更新：当前配置v17、Flash v18。fast已支持有效范围内的LQR响应倍率，补偿与参考约束使用实际记忆系数；当前联合候选J1仍取response=1。下方旧试验命令保留作历史参考，当前操作见 [JOINT_FEEDBACK.md](LQR.md)。

## 快补偿参数档（当前 v3，四档）

`fast.profile` 与辨识激励的 profile 编号无关；`fast=off/shadow/on` 决定是否施加补偿。

| `fast.profile` | 增益 | 两级低通截止频率 | 附加环节与用途 |
| ---: | ---: | ---: | --- |
| `0` | 0.65 | 1.6 Hz | 原实测档，默认及旧 Flash 迁移档 |
| `1` | 0.65 | 2.0 Hz | 缩短快估计滞后 |
| `2` | 0.85 | 2.0 Hz | 当前 J1 / RF2 / D50 配套工作档 |
| `3` | 0.85 | 2.0 Hz | 叠加 4 Hz / 0.5 单位直流有界超前校正（T2 离线候选，待实机验证） |

四个档的补偿限幅均为 ±0.60 N·m，总输出仍受 ±1.60 N·m 限幅约束，且均支持 `shadow`；行进源或辨识激活时，`blend` 按 2/s 线性退场（满值退尽约需 0.5 s）。切换仍须停止平衡、结束并排空采集。当前固件支持 `lqr.response_scale` 在 `1～1.5` 内与 `fast` 组合（历史测试主动选用 `1`，不构成编译约束）。UI：`REFERENCE → Equilibrium → Fast profile`。

当前固件配置为 **v17（66 字段）**、Flash **v18**（读取 v5～v17 旧 Flash；v16 补入 `fast.profile=0`，v17 补入 `lqr.feedback_profile=0`），快补偿元数据标为 `momentum_fast_v3`，实际档位由配置字段 `fast.profile` 给出，配套上位机见 `tools/`。下方 2026-11-30 命令为历史首测记录，显式使用了原档 `fast.profile=0`。

本轮模型筛选、实际C内核一致性结果及新命令位于：
`experiments/2026-11-30_fast_design/analysis/REPORT.md`、`NEXT_TEST.md`。

2026-11-30 的实测记录使用原档。档 1 和档 2 为模型筛选候选。
分析与生产C模型筛选在 `experiments/2026-11-30_fast_balance/analysis/REPORT.md`。

## 本版两个开关

|参数|OFF|SHADOW|ON|
|---|---|---|---|
|`fast.mode`（短名 `fast`）|原LQR输出|计算快补偿和独立限幅输出记忆，不施加|施加有界快扰动补偿|
|`equilibrium.moving_mode`|保留原行进冻结行为|计算独立行进参考候选，实际参考不变|行进轮速均值接管同一个参考状态|

两者出厂及从 Flash v5～v15 迁移时为 OFF，Flash v16 保留原模式。均要求 `equilibrium=on`；快补偿使用实际 `lqr.response_scale`，出厂仍为1。
保留 `lqr.wheel_scale=1.5`。首次不混合固定1.5倍响应，不叠加条件响应调度。
屏幕位置：`REFERENCE → Equilibrium → Fast disturbance / Moving handover`。
宏 `APP_FAST_BALANCE_ENABLE`、`APP_EQ_MOVING_ENABLE` 默认1；设0后拒绝对应非OFF运行参数。
所有配置修改仍要求停止平衡、结束并排空采集。不会自动启动平衡或后轮。

## 先测试静止快补偿

使用 Debug 或 Release 构建主控。
在工程根目录PowerShell执行：

```powershell
$fastOut = 'experiments/2026-11-30_fast_balance'
$fastCommon = @(
    'lqr=on', 'lqr.wheel_scale=1.5', 'lqr.response_scale=1', 'fast.profile=0',
    'filter=on', 'lp=8', 'slow=on', 'momentum=shadow',
    'slow.cutoff_hz=0.1', 'slow.rate_gate_deg_s=0.3',
    'slow.angle_gate_deg=0.25', 'slow.quiet_ms=2000',
    'equilibrium=on', 'equilibrium.cutoff_hz=0.4',
    'equilibrium.ki=0.0000044', 'equilibrium.limit_deg=1',
    'equilibrium.slew_deg_s=1.5', 'equilibrium.residual_limit_deg=0.04'
)
python tools/bike.py record --out $fastOut --name FAST_shadow_baseline --moving --seconds 90 --progress 5 --observer on --set @fastCommon fast=shadow equilibrium.moving_mode=off
```

第一组空载自主平衡，不启动后轮、不加profile。Shadow只是同一测量轨迹上的候选，不代表另一辆车的真实闭环。
结束该组并停止平衡、排空采集后，第二组：

```powershell
python tools/bike.py record --out $fastOut --name FAST_on_baseline --moving --seconds 90 --progress 5 --observer on --set @fastCommon fast=on equilibrium.moving_mode=off
```

空载没有新增连续振动或明显摆动后，停止平衡并结束采集，再做第三组：

```powershell
python tools/bike.py record --out $fastOut --name FAST_on_hold20 --moving --seconds 240 --progress 5 --observer on --set @fastCommon fast=on equilibrium.moving_mode=off
```

约45秒空载→同一物品第一侧持载20秒→取下恢复40秒→第二侧持载20秒→取下再恢复至少40秒。
仍用原物品和位置，记录质量、物品重心高度与横向距离。不要刻意制造二次碰撞，不用更重物品寻找极限。
可在采集终端输入 `m L_load`、`m L_release`、`m R_load`、`m R_release` 标记。
沿用此前1200rpm提前撤载观察点；这是测试操作阈值，主控轮速保护没有改成1200rpm。
`--moving`只是启用联合遥测；到达采集时间上限或输入 `q` 不会自动停止平衡/后轮。

## 行进交接：单独测试，先不加物品

这是另一个开关，静止快补偿试验不要求同时测试行进。首次保持 `fast=off`，只比较交接：

```powershell
python tools/bike.py record --out $fastOut --name MOVE_shadow_20 --moving --seconds 160 --progress 5 --observer on --set @fastCommon fast=off equilibrium.moving_mode=shadow
```

沿用原来的后轮INIT及停桥确认流程。Recording ready、车身自主平衡后静止30秒，在同一采集终端输入：

```text
m move_start
rear speed 20
```

行进约30秒后输入 `rear stop`，随后继续静止平衡约40秒。此处是关闭后轮，不是速度环保持0rpm。
停止平衡并结束采集后，采用同样流程测试ON：

```powershell
python tools/bike.py record --out $fastOut --name MOVE_on_20 --moving --seconds 160 --progress 5 --observer on --set @fastCommon fast=off equilibrium.moving_mode=on
```

本版没有主动转向，没有后轮平衡控制。后轮仅执行你输入的速度指令。
先做20rpm，暂不把历史80～160rpm工况与偏载同时加到新控制上。

## 算法与可观测性

快估计沿用角动量模型，在角度、车身角速度、绝对飞轮角速度上使用相同的两级低通（0档1.6Hz，1/2档2.0Hz）：

```text
beta_fast = LP2(theta) - J/G * dLP2(q)/dt - Jw/G * dLP2(omega_abs)/dt
d_uncomp = G_nom * (reference - beta_fast)
ff = blend * clip(gain * d_uncomp, ±0.60 Nm)  # gain: 0/1档0.65，2档0.85
u_raw = a*u_previous_limited + ktheta*(theta-reference) + kq*q_filtered + kw*omega_abs + (1-a)*ff
```

`±0.60Nm`是滤波前的补偿目标界，不是总力矩可突破1.6Nm。总输出仍限幅并回写输出记忆。
启动、选中行进源或激励辨识时，blend以2/s上升或下降，至多0.5秒完成切换；进入行进/辨识后不是瞬间截断补偿。
参考约束按含补偿限幅的完整参考→力矩关系计算，不使用旧线性系数代替，也不因“向手动零点返回”绕开约束。
快估计和慢参考共享模型假设，存在相关误差；尚不是物理载荷测量或全状态可恢复性证明。

行进ON时：冻结静态残差学习；优先使用有效、允许更新的两圈均值，窗口无效时使用连续轮速低通。
后轮反馈必须新鲜、输出使能、无故障；有效反馈连续满2秒，且无辨识、饱和和过大姿态运动，才允许更新。
固定Ki=4.4e-6，参考变化率≤0.05°/s；沿用当前平衡参考范围、总倾角、力矩与方向性轮速约束。
旧两圈估计器的15～60rpm范围未改变；范围以外可以走新的连续低通候选，不等于高速行进已完成实机验证。
停车退出源的第一tick保持，随后静态估计受原变化率约束接管同一个参考，不清零，不新增第二个实际积分。

## 文件与版本

- 配置v17、66字段；Flash v18。Flash v5～v17可迁移，新增feedback_profile默认为0；不在启动时写Flash。
- schema8主帧不扩容；type14/10Hz `.fast.csv`布局保持，momentum_fast_v2从配置读取参数档，旧v1仍支持解码。
- type13格式不变，算法名改为 `momentum_equilibrium_v3`，新增行进更新标志。使用本工程新版tools解析。
- `.bias.csv`仍表示旧两圈估计器；其门控关闭不代表新低通交接也关闭，请看 `.fast.csv` 与 `.equilibrium.csv`。
- `analyze_lqr.py`在fast ON时只验证主帧可独立验证的补偿增量界和记忆/限幅/选择关系，明确输出 `raw_formula_verified=false`。10Hz旁路可与主帧同tick核对补偿；不能把丢样后的完整快估计状态当成已重建。

## 回退

停止平衡并结束、排空采集后：

```powershell
python tools/bike.py set --out $fastOut fast=off equilibrium.moving_mode=off lqr.response_scale=1
```

这恢复本次改动前已验证的静止控制组合。若已启用新交接但只回退快补偿，可只设置 `fast=off`。
不必重复旧控制器的60秒持载。下一次分析比较空载噪声、加载轮速/倾角峰值、限幅时长、持载末段和撤载恢复，手工输入差异仍单独记录。
