# 已知惯量的力矩标定方法

本页维护数据格式、计算方法和适用边界。模式切换、单字节命令、六档激励和停机规则统一见 [独立 FOC 测试](FOC_CURRENT_TEST.md)，不在此重复操作流程。采集/分析工具不会自动写入固件或 Flash 参数。

## 已有标定与新实验条件

2026-10-26 六档及正负 4 A 重复性试验得到初始 `Kt≈0.032 N·m/A`，对应代码换算 `MOTOR_IQ_MA_PER_NM=31250`。原始数据、标定和重复性报告见 [实验批次](../experiments/2026-10-26_torque/notes.md)。

该次电机为 X6215 KV330、24 槽 28 极，使用旧飞轮 CAD 惯量 **0.006632096 kg·m²**，未计电机转子及连接件；当时电源记录为 24 V / 5 A。这些是历史实验条件，不应默认套用到之后换轮的实验。2026-10-31 研究记录的新飞轮 CAD 惯量为 **0.008352841 kg·m²**，仍不含转子和连接件，见 [研究报告](../docs/research/balance_theory_20261031/report.md)。

当前正常应用配置和软件力矩上限见 [FOC 接入说明](FOC_INTEGRATION.md)。低速 ±4 A 标定不验证更高电流下的力矩、温升或整车稳定性。电源母线电流也不等于 Iq。

新实验应固定机壳/车架、让飞轮自由旋转，使编码器相对速度可近似用于绝对角加速度；记录总旋转惯量、安装、电源、主控和 FOC 版本。换飞轮后必须使用匹配的惯量复算，不能只沿用工具默认值。

## 当前标定 CSV

当前 CAN v4 的导出格式为 foc_cal_v2，历史 foc_cal_v1 仍由分析器兼容：

```text
# foc_cal_v2 samples=... profile=... current_ma=... drive_ms=... baseline_ms=300 coast_ms=2000 slew_ma_s=0
# result reason=completed stop_ok=1 limit_ma=4000 trip_rpm_x10=3000 time=host_complete_rx_ms
ms,rx_count,stage,target_ma,iq_ma,vq_mv,vbus_mv,rpm_x10,sequence,flags
...
# foc_cal_end samples=...
```

| 字段 | 含义 |
| --- | --- |
| ms | 相对首帧目标的主控完整反馈接收时间；不是 FOC ADC 内部采样时间 |
| rx_count | 完整快照计数，uint32 可回绕；部分/重复分片不单独生成样本 |
| stage | 0 基线、1 激励、2 带电零电流观察、255 无法映射本次目标 |
| target_ma | 该回执序号对应的目标，不是接收时刻最新目标；stage=255 时不使用 |
| iq_ma | 电流反馈，mA；线上 2 mA 单位已换回 |
| vq_mv / vbus_mv | 限幅后的电压指令 / ADC 母线电压，mV；非带电时可能是缓存 |
| rpm_x10 | 带符号转速乘 10，例如 1649 为 164.9 rpm |
| sequence | 已接受控制序号，不代表力矩已经建立 |
| flags | FOC 状态字的十进制值，bit6 速度有效、bit7 带电 |

每组新完整反馈在接收中断采集，按各段首个已发送序号标记阶段，避免延迟反馈误标。同一接受序号的多次反馈保留，分析时去重。2048×28 字节缓存约 56 KiB；停止流程结束后由主循环 DMA 导出，等结束标记后再开始下一轮。

## 保存与分析

每个文件保存一轮完整块，可包含块外状态行，不混入多轮。原始记录放 `experiments/<批次>/raw/`，结果放 `analysis/<记录名>/`。分析只需标准库，绘图额外需要 Matplotlib。

以下明确使用旧飞轮原始数据和对应旧惯量，输出放一个新的单文件分析目录：

```powershell
New-Item -ItemType Directory -Force experiments/2026-10-26_torque/analysis/single_3
python tools/analyze_foc_torque.py experiments/2026-10-26_torque/raw/3.csv --inertia 0.006632096 --json experiments/2026-10-26_torque/analysis/single_3/result.json --plot experiments/2026-10-26_torque/analysis/single_3/result.png
```

新实验把输入和 `--inertia` 换成实际值，惯量单位 kg·m²。默认值只包含旧飞轮，绝不表示已经计入转子/连接件。整批历史复算命令见该批次 notes.md。

默认排除阶段两端 100 ms、绝对转速低于 10 rpm 和过零区间，以 200 ms 窗口拟合速度斜率，不对相邻点直接微分。只用状态合法、接受序号推进的带电数据，窗口内间隔超过 10 ms 不拟合。`--trim-ms`、`--window-ms`、`--min-rpm` 可调，但不应为凑结果纳入启动/PLL 过渡。

先得到 `J × 角加速度` 的净力矩及其与 Iq 比值；它含阻力影响，不能直接当电磁力矩常数。再用同方向、平均转速接近的激励和零电流窗口修正：

```text
Kt = J × (alpha_drive - alpha_zero) / (Iq_drive - Iq_zero)
主控换算系数 mA/N·m = 1000 / Kt
```

默认速度匹配容差 5 rpm（`--match-rpm`），零电流窗口实际 |Iq| 应小于 0.2 A。结果依赖相近转速下阻力近似相同；窗口重叠，不是独立重复样本，中位数/范围不是置信区间。JSON 保留窗口和匹配时刻供复核。

观察太短、速度不匹配或信号过小可能得不到修正 Kt，不应强行补值。先检查正常 completed、stop_ok=1、完整性、正负方向重复性、总惯量和电流跟随，再考虑更新系数。Vq/Vbus 有助于诊断电压条件，但当前协议没有完整饱和标志和电源电流，仍不能只凭这些 CSV 宣称执行器带宽或整车性能已验证。
