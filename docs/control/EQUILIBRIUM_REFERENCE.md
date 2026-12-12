# 仅动量轮：平衡参考 v2 与联合反馈试验

当前固件使用 `momentum_equilibrium_v3`、配置 v17（66 个字段）和 Flash v18。下文的静止试验来自 2026-11-29 的 v2 记录，复现时将快补偿和行进交接设为 OFF。分析报告见 [2026-11-29 平衡参考 v2 报告](../studies/04_lqr_and_equilibrium/2026-11-29_equilibrium_v2/analysis/REPORT.md)。 [增量 LQR](LQR.md) · [快速扰动补偿与行进交接](FAST_BALANCE.md)

## 本版行为

- 对角度、车身角速度、绝对飞轮角速度使用相同的两级低通，估计有效平衡位置。
- 参考跟踪不再统一等待安静2秒；运动期间允许受约束的参考跟踪。
- 残差积分保留独立的运动、饱和、辨识、行进源及quiet门控，并带弱泄漏、范围及方向性抗饱和。
- 撤力后跟随估计的新平衡位置，不用绝对roll=0判断撤力，不强制回零。
- 参考变化受范围、变化率、当前状态的力矩增量和方向性轮速余量约束。
- 新参数 `lqr.wheel_scale` 调整轮速反馈；这是LQR172的状态反馈变体，不是宣称重新求得最优LQR。

`equilibrium=off` 使用原慢参考。`shadow` 沿实际轨迹计算独立候选，不改变原慢参考、力矩或协调历史。
`on` 通过同一个slow offset出口应用新参考，原慢参考积分不叠加；要求 `momentum=shadow/off`。
原动量监测继续运行。模式不会自动启动平衡或后轮。

**倍率是独立参数：equilibrium=shadow时改变lqr.wheel_scale，也会改变LQR ON实际输出。**
因此下方旧方案对照明确设倍率1。Shadow候选不是另一条完整的ON闭环轨迹。

## 算法与约束

```text
absolute_wheel_rate = cached relative wheel rate + current body gyro
beta = LP2(angle) - 0.052483054085 * dLP2(body_rate)/dt
                  - 0.000143251770164 * dLP2(absolute_wheel_rate)/dt
eta_dot = -equilibrium.ki * LP(wheel) - 0.10 * eta  [仅残差门控允许时]
target_offset = beta - manual_trim + eta
candidate = range + slew + torque/headroom constrained tracking(target_offset)
actual_reference = manual_trim + selected_offset
LQR wheel coefficient = 0.00014253052374603898 * lqr.wheel_scale
```

每级低通 `a=1-exp(-2π*fc*0.002)`。cutoff_hz是每一级极点频率，不是串联整体的-3dB频率。
只差分滤波状态，不直接差分原始传感器。模型比值仍是命令等效参数，不是物理重心标定。
eta泄漏只作用于小残差，不作用于beta、manual trim或无载平衡角。
首次candidate从当前slow offset初始化，首tick保持；不把初始测量角与trim之差写成永久残差。

参考增量对应 `delta_u = -k_theta_act * delta_reference + (1 - a_act) * delta_u_fast`。
约束使用当前 theta、rate、wheel 及 LQR memory 对应的 raw 输出；已有饱和时允许保持原值或向改善方向移动，不允许因改变参考进一步加深饱和（该投影约束仅限制参考变化，不限制当拍基础 LQR 输出本身）。运动与饱和门控抑制残差学习 `eta`，但不自动冻结 `beta` 通向 `candidate` 的全部路径（因此遥测中 `MOTION`/`SATURATION` 可与 `UPDATING` 同时置位）。
正反轮速余量分别按 `0.00835 * remaining_rad_s / 0.5s` 折算短时名义力矩界，与命令力矩上限取较小者。
允许零增量，不为满足约束跳过变化率限制。这是局部参考约束，不是已证明的可恢复区域，
也不替代原轮速、倾角、电机保护。下一 tick 状态变化仍可能造成限幅。

辨识激励期间继续估计，参考应用冻结。选中行进参考源时，静止参考冻结。启用行进交接 ON 后，可在行进门控满足时更新同一参考。下文只测试静止工况。

## 参数与迁移

|参数|出厂值|首测建议|允许范围|
|---|---:|---:|---:|
|equilibrium.mode|off|shadow→on|off/shadow/on|
|equilibrium.cutoff_hz|0.4|0.4|0.05～0.8 Hz|
|equilibrium.ki|0.0000044|0.0000044|0～0.0000044|
|equilibrium.limit_deg|1|1|0.01～1.2°|
|equilibrium.slew_deg_s|1.5|1.5|0.001～3°/s|
|equilibrium.residual_limit_deg|0.04|0.04|0.01～0.2°|
|lqr.wheel_scale|1|1.5，之后可比较2|1～2|

残差门控沿用 `slow.rate_gate_deg_s=0.3`、`slow.angle_gate_deg=0.25`、`slow.quiet_ms=2000`。
它们不再统一阻止参考跟踪。参数仍只允许STOP且采集排空、停机确认后修改。
屏幕 `DYNAMIC → LQR wheel x` 可改倍率；`REFERENCE → Equilibrium` 可改参考参数。

当前 Flash v18 可只读迁移 v5～v17。旧 Flash v13 的平衡参考恢复为默认 OFF，原 LQR、observer 和慢参考配置保留；v14 起保留已有平衡参考设置，后续版本仅对新增尾部字段补默认值（v15 补 `response_scale=1`、v16 补 `fast.profile=0`、v17 补 `lqr.feedback_profile=0`）。显式保存时写入 v18。
编译宏仍为 `APP_EQUILIBRIUM_ENABLE=1`。保持当前构建预设，例如 `cmake --build --preset Debug`，
输出在 `build/Debug/`；不要为启用本功能改 CAN 相位/时序预设。

## 历史测试命令（2026-11-29 v2 首测）

工程根目录PowerShell：

```powershell
$eqOut = 'experiments/2026-11-29_equilibrium_v2'
```

`--moving`仅启用联合遥测与标记，不启动后轮。没有 `--profile`，Enter不注入激励。

**1. Shadow对照，倍率1。** 首30～60秒不碰车，再轻载保持。

```powershell
python tools/bike.py record --out $eqOut --name EQ2_shadow_hold --moving --seconds 300 --progress 5 --observer on --set fast=off equilibrium.moving_mode=off lqr=on lqr.wheel_scale=1 lqr.response_scale=1 filter=on lp=8 slow=on momentum=on equilibrium=shadow slow.ki=0.0000022 slow.cutoff_hz=0.1 slow.limit_deg=0.2 slow.slew_deg_s=0.006 slow.rate_gate_deg_s=0.3 slow.angle_gate_deg=0.25 slow.quiet_ms=2000 equilibrium.cutoff_hz=0.4 equilibrium.ki=0.0000044 equilibrium.limit_deg=1 equilibrium.slew_deg_s=1.5 equilibrium.residual_limit_deg=0.04
```

左右交替各两次：约1秒建立轻力，先保持3秒，约0.5～1秒撤力，等待30～40秒恢复。
同一点、尽量同一力，有测力计更好；不要用手固定车身角度。
首次不照仿名义N·m换算实际手推力。达到1200rpm便提前撤力，先不测试极限。
可输入 `m L1_load`、`m L1_hold`、`m L1_release`、`m L1_free` 标记，右侧改R1。

**2. 停止平衡、结束并排空采集后，ON+1.5倍做180秒基线。**

```powershell
python tools/bike.py record --out $eqOut --name EQ2_W15_baseline --moving --seconds 180 --progress 5 --observer on --set fast=off equilibrium.moving_mode=off lqr=on lqr.wheel_scale=1.5 lqr.response_scale=1 filter=on lp=8 slow=on momentum=shadow equilibrium=on slow.cutoff_hz=0.1 slow.rate_gate_deg_s=0.3 slow.angle_gate_deg=0.25 slow.quiet_ms=2000 equilibrium.cutoff_hz=0.4 equilibrium.ki=0.0000044 equilibrium.limit_deg=1 equilibrium.slew_deg_s=1.5 equilibrium.residual_limit_deg=0.04
```

**3. 基线正常后保持参数，做相同轻载程序。**

```powershell
python tools/bike.py record --out $eqOut --name EQ2_W15_hold --moving --seconds 300 --progress 5
```

该条沿用读回参数，核对文件头 `equilibrium.mode=2, lqr.wheel_scale=1.5`。
3秒保持正常后，后两次可延长至5秒。先发这批即可，不必立即上更大力度。

**4. 可选：之后比较偏重持载恢复的2倍候选。先基线，再持载。**

```powershell
python tools/bike.py record --out $eqOut --name EQ2_W20_baseline --moving --seconds 180 --progress 5 --set equilibrium=on momentum=shadow lqr=on slow=on lqr.wheel_scale=2
python tools/bike.py record --out $eqOut --name EQ2_W20_hold --moving --seconds 300 --progress 5
```

2倍不是所有指标都更好：持载峰值更低、恢复更快，但部分短推倾角峰值更大。

**恢复原控制组合：STOP且排空后，明确恢复倍率1与旧慢参考。**

```powershell
python tools/bike.py record --out $eqOut --name EQ2_restore_original --moving --seconds 180 --progress 5 --set fast=off equilibrium.moving_mode=off equilibrium=off lqr=on lqr.wheel_scale=1 lqr.response_scale=1 slow=on momentum=on slow.ki=0.0000022 slow.cutoff_hz=0.1 slow.limit_deg=0.2 slow.slew_deg_s=0.006 slow.rate_gate_deg_s=0.3 slow.angle_gate_deg=0.25 slow.quiet_ms=2000
```

只关equilibrium不会恢复倍率；回退必须写 `lqr.wheel_scale=1`。采集结束仍不自动停止平衡。

## 遥测

主帧仍schema8、500Hz；`.equilibrium.csv`仍type13、10Hz、8float+flags。
当前算法元数据为 `momentum_equilibrium_v3`，配套上位机工具可解码历史 v1/v2。
LQR头 `wheel=` 输出倍率后的实际系数，`analyze_lqr.py`与配置倍率交叉核验。

|flags位值|含义|
|---:|---|
|1/2/4|VALID/SHADOW/ON|
|8/16|READY/UPDATING，本tick执行跟踪计算，步长可能为零|
|32/64/128/256|辨识/运动/饱和/跟踪保持；v2中运动、饱和可与UPDATING并存|
|512/1024|参考范围/变化率约束|
|2048/4096/8192|行进源/首次种子/残差幅度约束|
|16384|残差学习暂停，参考仍可能跟踪|
|32768|力矩或余量约束限制参考步长|
|65536|方向性轮速余量开始收紧允许力矩|
|131072|行进交接更新参考，允许与行进源和 UPDATING 同时出现|

beta是绝对测量坐标；target/candidate/applied是相对trim偏移。applied属于当前tick，candidate用于下一tick。
Shadow的力矩判断沿用实际轨迹LQR memory，不能解释为另一条完整闭环轨迹。

## 验证入口

```powershell
python -X utf8 tests/run_equilibrium_tests.py
python -X utf8 experiments/2026-11-29_equilibrium_v2/analysis/verify.py --full
python -X utf8 experiments/2026-11-29_equilibrium_v2/analysis/validate_extra.py
python -X utf8 experiments/2026-11-29_equilibrium_v2/analysis/plot_comparison.py
```

覆盖Shadow输出不变、门控分离、坐标偏移、范围/限速、方向约束、倍率、迁移、STOP事务、实际编码解码和系数审计。
实机收益仍需本轮数据确认。
