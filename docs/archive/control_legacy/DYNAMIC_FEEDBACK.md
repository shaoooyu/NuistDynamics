> 2026-11-05 配置 v5 重构已实施。当前操作、存档、schema 5 和测试入口见 [重构操作说明](../engineering_notes/CONTROL_REFACTOR_OPERATIONS_20261105.md)。下文保留历史接口/实验说明，与新版冲突时以上述说明为准。

# 固定 K100 动态角速度反馈：2026-11-04

已直接加入当前工程，正常 Debug 固件位于 `build/Debug/NuistDynamics.hex`。动态功能默认 **off**，LP8 默认也为 off；烧录不会自动启动电机。shadow、on 基线和 on p17 已完成实车记录，[分析结果](../../studies/01_calibration_and_id/2026-11-4_dynamic/analysis/report_20261104.md)已保存。当前下一步为 [profile 21 同次 6/18 mN·m 幅值对照](../identification/AMPLITUDE_BLOCK_IDENTIFICATION.md)。

## 这版实际控制什么

启用动态 on 后，在参考和力矩均未限幅时：

```text
u = 100*(roll-upright) + 8*qf + 2.5*qb + 0.0036414*Omega
qf = LP8(raw_rate)
qb[n] = 0.009337054754*(qf[n]+qf[n-1]) + 0.981325890493*qb[n-1]
Omega = 编码器相对轮速(rad/s) + 原始车身角速度(rad/s)
```

K 固定为 100。动态的是角速度反馈状态：低频增益趋于 10.5，高频增益在 LP8 之前趋于 8；额外支路截止频率 1.5 Hz，控制周期 2 ms。不是在线改变 K，也不是自适应辨识。慢平衡参考、新动量管理不在本次实现范围。

动态目标直接由固件给定，不需要在屏幕输入难以设置的 `speedP=0.000036414`。屏幕中保存的三环 PID 仍为 **nominal** 参数，供 off 实际控制及 shadow 对照使用；on 使用上述固定候选。upright 和三个输出限幅、总参考限幅继续取保存值。首页显示 `DYN ON` / `DYN SH`，off 时显示 `STATUS`。

当前静态试验 `rateP=8.5, rollP=11.765, speedP=0.000035` 对应 K=100.0025、W=0.0035000875；动态目标 W=0.0036414，比它高约 **4.04%**。因此两次实测比较的是这两个完整控制器，不能把差别全部归因于新增的低通支路。旧 B 的 W 正好为 0.0036414。

## 简单开关

`User/config.h`：

```c
#define APP_DYNAMIC_ENABLE 1U       /* 编入功能；0 只允许 off */
#define APP_DYNAMIC_DEFAULT_MODE 0U /* 上电：0 off，1 shadow，2 on */
```

若确需上电默认 shadow/on，必须同时将 `APP_RATE_FILTER_DEFAULT_MODE` 改为 2；否则编译拒绝。日常测试用下面的串口开关，无需重复编译。

```text
rate filter on
balance dynamic shadow
balance dynamic status
balance dynamic on
balance dynamic off
```

| 动态模式 | 实际输出 | 记录候选 |
| --- | --- | --- |
| off / 0 | 保存的三环 PID，按独立 LP8 开关执行 | 无 |
| shadow / 1 | 保存的三环 PID + LP8 | 完整动态候选 |
| on / 2 | 固定 K100/W0.0036414 动态候选 | 实际动态基准与 nominal 对照 |

切换只允许 STOP、启动请求已撤销、电机确认停止、无故障、无活动辨识和运行/排空中的采集。shadow/on 要求 LP8 on、三个保存的 P 均为正且 I/D 均为零；不满足时返回明确错误。动态非 off 时不能关闭 LP8。修改保存参数后若不再满足条件，启动会返回 `DYNAMIC_CONFIG`。

**退出采集脚本不会停止平衡或关闭动态模式。** `balance dynamic off` 也不会关闭 LP8。断电/复位恢复各自的默认模式，运行时开关不写 Flash。停机、故障、改参和切换模式会清空滤波历史；重新控制时用当前测量初始化。

## 首轮操作记录与复测

下面保留已经完成的首轮流程，复测时换用新文件名。当前新增的 348 秒幅值对照请使用 [profile 21 操作说明](../identification/AMPLITUDE_BLOCK_IDENTIFICATION.md)。保存每次的 CSV、BIN、quality.json；烧录和电脑工具需同步更新。下面 `COM5` 换成实际串口，从工程根目录运行；文件名必须未存在。

每次先停车并结束、排空上一轮采集。脚本出现 `Recording ready` 后，再用原有按键进入自主平衡。脚本不启动电机。

1. **shadow 基线**：保持当前静态参数，记录自主平衡约 30–60 秒，输入 `q` 结束记录，再用原有按键停车。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-4_dynamic/K100_shadow.csv --profile 17 --dynamic shadow --baseline --seconds 120
```

2. **on 基线**：记录约 30–60 秒。`--dynamic on` 会先设置 LP8 on，再设置动态 on，并核验回复及文件头。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-4_dynamic/DYN100_baseline.csv --profile 17 --dynamic on --baseline --seconds 120
```

上面两条都带 `--baseline`，Enter **不会注入激励**；profile 17 只提供同一采集格式。`--seconds` 从脚本启动计时，不是从松手计时。

3. **on 的 profile 17**：在动态基线能够正常自主平衡后做。自主平衡稳定后按 Enter，沿用现有 6 mN·m、184 秒相位分段激励。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-4_dynamic/DYN100_p17.csv --profile 17 --dynamic on --seconds 360
```

4. **回到静态对照**，停车后运行：

```powershell
python tools/record_identification.py COM5 experiments/2026-11-4_dynamic/K100_off_repeat.csv --profile 17 --dynamic off --rate-filter on --baseline --seconds 120
```

首轮使用 6 mN·m；新增 profile 21 在同次记录内对照 6/18 mN·m，控制参数不变。比较原始角速度、实际电流、高频振动和背景表现，再比较受迫响应；shadow 力矩不是实际运动改善的证据。

## 限幅与记录

动态计算采用独立的受限参考链：`speedP=W/K`、`rollP=K/8`，依次执行速度修正限幅、总 roll 参考限幅、rate 参考限幅，再计算 `8*(qf-rate_ref)+2.5*qb`，最后执行总力矩限幅。没有用裸 ΔK/ΔW 绕过参考限幅。

动态后的完整基准力矩传给原辨识保护，再叠加辨识激励并执行总限幅。辨识基准力矩阈值仍为 0.8 N·m；现配置执行器总限幅仍为 1.6 N·m。原始 roll/rate、轮速、通信和电机故障保护继续生效。

shadow/on 的 `ident record` 使用 **NDB2、128 字节/帧、schema 4、500 Hz**。所有 schema 3 字段保留，另加：

| CSV 字段 | 定义 |
| --- | --- |
| `rate_slow_rad_s` | qb，1.5 Hz 支路状态 |
| `nominal_raw_nm` | 保存 PID 经过参考限幅、尚未最终力矩限幅的输出 |
| `dynamic_added_nm` | 动态候选限幅前力矩减 nominal 限幅前力矩；包含 K/R/W 的完整变化 |
| `dynamic_shadow_nm` | 动态候选经过所有限幅后的完整基准力矩，不含激励；on 时即实际 `base_nm` |
| `dynamic_roll_ref_rad`、`dynamic_rate_ref_rad_s` | 候选参考，用于 shadow 审核和 on 限幅检查 |
| `dynamic_flags` | bit0 有效；bit1 速度修正限幅；bit2 roll 参考限幅；bit3 rate 参考限幅；bit4 候选总力矩限幅；bit5 nominal 总力矩限幅；bit6 本样本初始化状态 |

限幅发生时，不能用“限幅后 nominal + 限幅前 delta”当作最终输出。应直接读取 `dynamic_shadow_nm`。`roll_ref_rad/rate_ref_rad_s` 始终对应实际使用的控制器。新元数据 `# dynamic version=1 ...` 冻结模式、目标及递推系数；`# tuning` 保留保存参数。

每秒样本载荷连帧共 64000 字节，约占 921600 baud、8N1 理论吞吐的 **69.4%**，回复/元数据另占少量。采集不阻塞控制；积压、掉样和控制超时仍有诊断及辨识互锁。普通旧格式采集只标记动态模式，不含完整动态状态；这轮使用 `record_identification.py`。

离线核验：

```powershell
python tools/analyze_dynamic_feedback.py experiments/2026-11-4_dynamic/K100_shadow.csv --output experiments/2026-11-4_dynamic/analysis/K100_shadow_audit.json
python tools/analyze_rate_filter.py experiments/2026-11-4_dynamic/DYN100_baseline.csv --output experiments/2026-11-4_dynamic/analysis
python tools/analyze_phase_blocks.py experiments/2026-11-4_dynamic/DYN100_p17.csv --output experiments/2026-11-4_dynamic/analysis
```

核验包括 BIN/CSV 一致性、两级滤波递推、完整 K/R/W 与参考链、附加力矩、总限幅以及实际模式的输出。轮速采用相邻采样关系核对控制输入，不把这个顺序解释为电机的物理延迟。掉帧处不插值补状态。

## 验证范围

主机 C 测试覆盖 shadow 逐点输出透明、精确控制目标、0.55/0.7/1.5/8/22 Hz 幅相、所有参考与总力矩限幅、故障复位、停车互锁、辨识 0.8 N·m 保护和编译开关。真实 C 编码由 Python 解码并核验公式；测试还覆盖逐字节接收、坏 CRC/丢帧、错误模式/目标/元数据拒绝。旧 schema 1–3 保持兼容。构建和主机测试不能代替这版的实车试验。
