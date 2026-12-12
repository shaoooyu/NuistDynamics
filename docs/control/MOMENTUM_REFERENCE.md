# 飞轮余量监测与慢参考协调 v1

2026-11-21 首次引入（算法标识 `reserve_reference_v1`，当时配置 v10 / Flash v11；当前固件已演进至配置 **v17 / Flash v18**）。

> **现行互斥约束**：当启用平衡位置参考（`equilibrium=on`）时，**必须**将 `momentum` 设为 `shadow` 或 `off`（`app_config.c` 禁止 `equilibrium=on` 与 `momentum=on` 同时启用）。此时 `momentum` 仅执行转速余量监测，不走传统慢参考协调路径；方向性轮速余量约束由平衡位置参考模块自行执行。

这版在原有 `slow_correction` 上协调，只有一个慢参考积分状态。没有附加飞轮力矩，也不改 K/W、阻尼、observer、后轮目标或转向。默认 `momentum=shadow`，原有主控制和 slow 参数保留。

## 行为和参数

| 参数 | 新增默认值 | 作用 |
|---|---:|---|
| `momentum.mode` / `momentum` | shadow | off 仅监测；shadow 同步算单步候选；on 将候选用于现有慢参考 |
| `momentum.start_fraction` | 0.4 | 开始增强的转速占软件超速门限比例 |
| `momentum.full_fraction` | 0.7 | 达到最大增强的比例 |
| `momentum.gain_max` | 2 | 慢参考积分增益的最大倍率，允许 1～2 |
| `momentum.slew_max_deg_s` | 0.01°/s | 协调变化率上限，必须不低于原 `slow.slew_deg_s` |

这些是本轮实现的初始工程参数，并非已由实测证明的最优值。门限 3000 rpm 时，对应 1200～2100 rpm；低于开始门限时，ON 仍走原有慢参考。两组都低于门限，没有差异就是预期行为，不必为了触发而人为积累高转速。

监测在每个正常平衡周期更新，独立于采集是否开启。用编码器相对转速计算正、负方向余量：

```
positive_margin = max(0, wheel_limit_rpm - wheel_rpm)
negative_margin = max(0, wheel_limit_rpm + wheel_rpm)
```

0.1 Hz 一阶低通估计平均转速，均值变化率再经同截止频率低通得到趋势。开始平衡后先积累 5 s。若趋势与当前转速及均值同向、且绝对趋势 >1 rpm/s，输出相应方向余量 / 趋势作为 `outward_horizon_s`；其它情况为 NaN。它是按当前趋势到**软件超速门限**的线性外推，不是剩余稳定时间。未标定高速力矩包络，因此不把转速余量标成力矩余量。

协调沿用原慢参考源：静止时使用原轮速低通，行进时使用经过原门控的两转均值。必须满足原有辨识/运动/饱和/安静时间/行进均值有效性条件，且监测均值、慢参考轮速源、当前编码器转速同号，才增强。监测本身在冻结期间继续运行。

令 `rho = min(abs(monitor_mean_rpm), abs(slow_source_rpm)) / wheel_limit_rpm`，则：

```
x = clamp((rho - start_fraction) / (full_fraction - start_fraction), 0, 1)
gain = 1 + (gain_max - 1) * x*x*(3 - 2*x)
velocity = -slow.ki * gain * slow_source_rad_s
slew = min(slow.slew_rad_s * gain, momentum.slew_max_rad_s)
```

将速度限幅后更新同一个 slow 状态，继续投影到原 `slow.limit_deg` 和总参考范围。没有隐藏积分累积；速度反向可从限幅处退回。Ki=0 时仍不积分；gain_max=1 可让 ON 退化为原行为。5 s 未完成或方向不一致时只使用原慢参考，不冻结它。

例：若原 slow.slew=0.006°/s，最大协调变化率为 0.01°/s；原 slow.limit=±0.2° 时仍为 ±0.2°。如果顶到角度限幅，增强不会继续扩大参考，记录会明确标识。它改善持续偏置下的慢调节能力，不承诺提高短推恢复极限。

`shadow` 的候选是从**当前同一个积分状态出发的下一步**，包含门控、限速和限幅；不演算另一个长期虚拟轨迹。实际参考仍由原 slow 算法更新，候选不能被解释为 ON 的实机长期预测。`applied_rate_rad_s` 包括原慢参考本身的实际变化，所以 shadow 时也可以非零。

## 开关与兼容

`APP_MOMENTUM_ENABLE` 在 `config.h` 中默认 1；设 0 会编译关闭该能力并拒绝非零模式。日常比较用电脑端 off/shadow/on，不需重编译。

参数修改沿用 STOP、停止确认、无活动采集的事务约束；不能在平衡中切换。`momentum=on` 要求已经 `slow=on` 且 `equilibrium!=on`，不会自动打开 slow。若要开启 `equilibrium=on` 或关闭 `slow`，须先将 `momentum` 切为 `shadow`/`off` 或在同一事务内同时设置。修改任何参数仍采用现有的配置/状态复位流程。

历史版本说明：引入时的 Flash v11 支持从 v5～v10 只读迁移；当前固件 Flash v18 统一支持 v5～v17 只读迁移，详见 [固件架构与开发说明](../architecture.md#参数界面与-flash-存储)。

## 首轮操作

使用本次编译产物 `build/Debug/NuistDynamics.hex`，按原方式烧录。下列命令在工程根目录运行，默认串口 COM11；不同串口加 `--port COMx`。命令不主动启动平衡。

先看读回，确认 K/W、observer 和 slow 是你要继续使用的实测参数：

```powershell
python tools/bike.py show --group momentum
python tools/bike.py show --group slow
```

第一组：shadow，保持现有 slow=on，采集 300 s（含准备时间）。即使只测静止也用 `--moving`，它是联合采集开关，不是行进命令。

```powershell
python tools/bike.py record --moving --name reserve_shadow --seconds 300 --out experiments/2026-11-21_momentum_reference --set momentum=shadow --progress 5
```

可按熟悉流程静止约 90 s → 后轮 20 或 30 rpm 行进约 60 s → `rear stop` 后继续平衡约 60 s。首轮不叠加短推或额外改变龙头；若研究已有的偏转工况，记录开始前固定好同一姿态并写入 `--note`。采集中可输入 `m moving_start` 等标记。

第二组：停车并结束第一组采集后，使用相同机械姿态和速度顺序测 ON。保留现有 slow 设定；若 slow 不为 ON，固件会拒绝而不隐式修改。

```powershell
python tools/bike.py record --moving --name reserve_on --seconds 300 --out experiments/2026-11-21_momentum_reference --set momentum=on --progress 5
```

两组优先比较相近起始飞轮转速下的平均漂移、参考限幅时间、摆动 RMS、控制输出饱和及停车后的慢恢复，不以原始飞轮峰值单独判胜负。

停车后回到原参考行为，仍保留监测：

```powershell
python tools/bike.py set momentum=off --out experiments/2026-11-21_momentum_reference
```

`q` 只结束记录，不停止车辆。`rear stop` 关闭后轮，平衡仍按原操作停止。

## 遥测

`--moving` 新增 10 Hz `.momentum.csv`，每条对齐 MCU tick/ms，不扩大 500 Hz 样本结构。采集窗口 `status` 或 `--progress 5` 显示余量、漂移、外推时间、候选/实际参考变化率和门控；超过 1 s 没有新余量帧则标记无有效新样本。

直接串口也支持 `balance momentum off|shadow|on|status`。status 只读；pos/neg 单位 rpm，trend_rpm_s 为 rpm/s，eta_s 为秒，cand_rad_s/act_rad_s 为 rad/s。

屏幕 `CONTROL → Reference → Reserve control` 可编辑相同参数；MARGINS 页显示 Reserve 模式、Drift、Trend ETA，以及倍率/HOLD/LIMIT。与电脑端共用配置校验和停车事务。

NDX1 type=12，44 字节 payload，little-endian `<II8fI>`：

```
tick, ms, mean_rpm, trend_rpm_s, positive_margin_rpm, negative_margin_rpm,
outward_horizon_s, gain, candidate_rate_rad_s, applied_rate_rad_s, flags
```

主数据中的 wheel_rpm 是瞬时转速。慢参考限幅/候选对应本周期计算的下一状态；控制仍使用上周期已提交的状态。饱和标志包含本周期动态力矩限幅、慢参考原门控或上周期最终输出限幅，不代表高速电机力矩能力已经识别。

新增帧占 640 B/s，8N1 时约占 921600 baud 的 0.69%；不增加主采样环形缓冲长度，辅助队列仍满则丢新帧并计数。

| flags 位值 | 含义 |
|---:|---|
| 1 / 2 | 监测有效 / 5 s 预热完成 |
| 4 / 8 | 配置 shadow / on |
| 16 | 监测均值已达到开始协调门限 |
| 32 | 本周期协调实际改变下一参考，相对于同状态的原算法 |
| 64 | 慢参考更新未获准（含 slow 关闭），候选/实际变化率为零 |
| 128 / 256 | 原角度范围已限制更新 / 候选变化率被限速 |
| 512 / 1024 / 2048 | 饱和 / 辨识 / 运动门控 |
| 4096 / 8192 | 行进源无效或不允许更新 / 预热或安静等待 |
| 16384 / 32768 | 有有效向外漂移外推 / 方向不一致，不增强 |

停止或无有效控制样本时 flags=0、数值清零，外推时间编码为 NaN；不能把此时的零余量解释为耗尽。记录不支持把无效帧插值成有效值。旧 .bin 可继续重解码，新帧若损坏会计入 aux 丢失，不会伪造数据。

## 验证方式

核心测试 `tests/test_momentum.c` 覆盖 shadow 逐点一致、低转速 ON 一致、正反转余量/趋势、速度换向、门控、限速、限幅及复位；集成测试覆盖参数持久化、旧槽迁移、采集中参数拒绝、辅助帧损坏和采集开关不影响控制。构建与主机测试不代替实机协调效果验证。
