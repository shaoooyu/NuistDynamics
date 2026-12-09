> 2026-11-05 配置 v5 重构已实施。当前操作、存档、schema 5 和测试入口见 [重构操作说明](../engineering_notes/CONTROL_REFACTOR_OPERATIONS_20261105.md)。下文保留历史接口/实验说明，与新版冲突时以上述说明为准。

# 角速度反馈滤波与双频辨识：2026-11-02 实现

2026-11-03 下一轮使用 [低频相位分段辨识 17–20](../identification/PHASE_BLOCK_IDENTIFICATION.md)：同次平衡内完成背景和两种相位对照。下文保留 11–16 的原操作说明。

本版实现可选的 8 Hz 角速度反馈低通、原始/滤波双路记录、无激励基线采集，以及 profile 13–16 双频激励。已经通过主机回归和 ARM Debug 构建，**尚未烧录或实车验证**。理论依据见 [高频约束分析](../../studies/01_calibration_and_id/high_frequency_20261102/report.md)。慢平衡参考和新增动量管理留到下一阶段。

## 开关与作用位置

`config.h` 提供两个宏：

```c
#define APP_RATE_FILTER_ENABLE 1U       /* 编入功能；0 则仅允许 off */
#define APP_RATE_FILTER_DEFAULT_MODE 0U /* 上电默认：0 off，1 shadow，2 on */
```

当前默认 **off**，烧录后不会自动启用滤波。功能编入时，可以通过串口切换，无需为每次试验重新编译：

```text
rate filter off
rate filter shadow
rate filter on
rate filter status
```

| 模式 | 控制反馈 | 双路记录 |
| --- | --- | --- |
| off / 0 | 原始角速度 | filtered 等于 raw，filter_valid=0 |
| shadow / 1 | 原始角速度 | 额外计算滤波值，但不参与反馈 |
| on / 2 | 8 Hz 滤波角速度 | 同时保留原始值与滤波值 |

切换必须处于 STOP、无启动请求、无故障且电机输出已停止，辨识和连续采集也必须先结束。切换会清除控制器/滤波历史。模式不存入 Flash，重启恢复宏默认值；保存 PID 不会保存滤波模式。没有新增屏幕菜单。

滤波器针对 500 Hz / 2 ms 控制周期，用预畸变双线性离散化：

```text
qf[n] = 0.04789820313*q[n] + 0.04789820313*q[n-1]
        + 0.90420359374*qf[n-1]
```

首个样本用当前原始角速度初始化。on 模式只把角速度环的测量反馈换成 qf；角速度参考不经过该滤波器，轮速环计算绝对轮速时使用的车身角速度仍为原始值。原始 roll、原始角速度、轮速和力矩等保护判据继续生效。改变控制周期必须重新计算系数。

约 23.4 Hz 的该反馈支路幅值变为约 0.322，0.7 Hz 约 0.996、相位约 −5°。这些是滤波器自身的频响，**不是整车闭环振幅或稳定裕度的保证**。滤波后的曲线变小也不代表车身实际振动已减少。

## 下一轮实际操作

1. 烧录本次构建的 `build/Debug/NuistDynamics.hex`，同步使用当前电脑工具。把平衡参数恢复到 **A：角速度 P=9、角度 P=11.56、轮速 P=0.00005，所有 I/D=0**；保留既有零点处理流程。不要同时提高增益。检查当前参数，Flash 中可能仍是上次 S2/S3 的值。
2. 车辆 STOP、电机已停止、其它串口工具关闭后，运行下面的 shadow 基线命令。COM5 改为实际串口。看到 `Recording ready: baseline only` 后，使用原有操作进入自主平衡，记录尽量相近的轮速、车头状态和电池条件。
3. `q` 或 180 s 到时只结束记录，**不停止平衡或电机**。等文件排空后，用原有操作停止平衡。随后运行 on 基线命令，再按同样流程进入平衡。
4. 先比较两次基线的原始角速度高频幅值、电流/力矩、低频摆动和保护事件。若启用后摆动或振动加重，结束这一轮、停止平衡，回到 off；不要直接升级激励。首次数据优先发回分析，单次差异不能证明因果，后续可做 shadow→on→shadow 对照。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_rate_filter/raw/A_shadow_baseline.csv --profile 11 --rate-filter shadow --baseline --seconds 180
python tools/record_identification.py COM5 experiments/2026-11-2_rate_filter/raw/A_lp8_baseline.csv --profile 11 --rate-filter on --baseline --seconds 180
```

这两条命令分两次操作，先完成上一条并停机，再运行下一条。`--baseline` 下 Enter/s 均不会注入激励，profile 只作为采集配置；时间从电脑脚本启动计，不是从松手计。每次生成同名 CSV、BIN、quality.json，已有文件拒绝覆盖，复测使用新文件名。

基线确认后，先用原 profile 11 在 on 模式复测，建立与旧数据的联系；再做 13、14。下面每一条也都要分别从 STOP 配置，平衡稳定后人工 Enter 启动：

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_rate_filter/raw/A_lp8_p11.csv --profile 11 --rate-filter on --seconds 240
python tools/record_identification.py COM5 experiments/2026-11-2_rate_filter/raw/A_lp8_p13.csv --profile 13 --rate-filter on --seconds 240
python tools/record_identification.py COM5 experiments/2026-11-2_rate_filter/raw/A_lp8_p14.csv --profile 14 --rate-filter on --seconds 240
```

每档自 Enter 起需 152 s，240 s 的脚本时限包括之前准备时间，应给完整波形留够时间。启动轮速仍要求绝对值低于 500 rpm；运行轮速、原始角速度、角度偏离、心跳等辨识保护未放宽。`IDENT_TORQUE` 的基线力矩退出阈值仍为 0.8 Nm。辨识 ABORT 只取消注入，平衡继续；不能将它当成电机停机。

## 新增双频档位

| profile | 频率 Hz | 各分量峰值 mN·m | 总峰值上界 mN·m |
| --- | --- | --- | --- |
| 13 | 0.55 + 1.6 | 6 + 6 | 12 |
| 14 | 0.55 + 2.2 | 6 + 6 | 12 |
| 15 | 0.55 + 1.6 | 6 + 9 | 15 |
| 16 | 0.55 + 2.2 | 6 + 9 | 15 |

共同保留 0.55 Hz 作为跨记录对照点，将另一分量集中到此前待补充的频段。15/16 只把目标频率分量提高 50%，不会整体放大所有分量；先完成 13/14、检查重复性和邻频噪声，再决定是否使用。所有数值都是指令量，不是轴端力矩实测值。

各档均为零相位、20 s 周期、6 周期，10 s 基线、带平滑渐入/渐出的 122 s 激励和 20 s 恢复；稳态分析使用 30–130 s 的五个完整周期。原 1–12 档波形保留，无自动增幅或自动切档。

## 数据与分析

`ident record` 现在输出 schema 3，仍为每帧 100 字节、500 Hz。`rate_rad_s` 是原始角速度，新增 `rate_filtered_rad_s`、`filter_valid` 和 `# rate_filter` 元数据。为保持吞吐量，用原 `imu_age_cycles` 的位置记录滤波值；schema 3 **没有逐样本 IMU 年龄**，保留 imu_seq 和新鲜度标志。普通 `capture stream` 仍是 schema 1，不含双路数据；所以本轮无激励基线也使用辨识采集器的 `--baseline`。

新诊断工具可处理基线、已完成或中止的 schema 3 记录，需要同名 BIN 核验 CSV：

```powershell
python tools/analyze_rate_filter.py experiments/2026-11-2_rate_filter/raw/A_shadow_baseline.csv experiments/2026-11-2_rate_filter/raw/A_lp8_baseline.csv --output experiments/2026-11-2_rate_filter/analysis/baseline
```

输出每份记录的双路图和 `filter_summary.json`，包括逐 5 s 高频幅值、原始/滤波角速度 RMS、基线力矩峰值、平均轮速、传输质量及滤波递推误差。丢样处不插值；只在连续有效样本上核验递推。比较实车改善时使用 **raw 高频量、电流和低频响应**，不要只看 filtered。当前工具不自动判定哪组参数最优。

完整激励可继续用：

```powershell
python tools/analyze_identification.py experiments/2026-11-2_rate_filter/raw/A_lp8_p13.csv --output experiments/2026-11-2_rate_filter/analysis/p13
```

schema 1/2 历史文件仍可由新版解码器读取。旧电脑工具不能正确解释 schema 3，必须同步更新。启用滤波后的记录属于新的闭环结构，不能把它与 off/shadow 的频响混合当成同一反馈器进行模型拟合。

## 验证边界

已检查滤波生命周期、影子模式控制输出不变、正确的反馈支路、频率增益/相位、关闭功能宏、双频幅值/频率/保护、真实控制路径下的跌倒保护、新协议打包解码、丢帧与错误元数据阻止启动、基线 Enter 不注入，以及历史 Python 回归。ARM Debug 构建成功，尚需上板确认实际时序、采集完整性和闭环表现。本版没有调整电机 FOC、修复机械振动根因或证明鲁棒稳定。
