# 公开实验数据与字段说明

[书稿首页](../README.md)　·　[复算命令与算例](../full/B_计算与实验复现索引.md)　·　[第六章](../full/06_实验验证与系统评价.md)　·　[输入清单与 SHA-256](manifest.csv)

这里保留重绘实测图和复算事件指标所需的片段。五张结果表可直接浏览。[第六章脚本](../full/scripts/ch06_public.py)读取短推和挂撤载的压缩 CSV 重新计算，随后逐字段核对结果表。只读表时，无需解压或安装 Python。

## 数据怎样读

- [timeseries](timeseries/) 内为 UTF-8、逗号分隔、带列名的 gzip 文件。可用 NumPy 直接读，例如在本目录执行 `import numpy as np` 后运行 `np.genfromtxt("timeseries/RF2.csv.gz", delimiter=",", names=True)`。清单的行数不含表头，摘要针对压缩文件。
- 时间序列保留解码值及单位换算后的浮点精度。结果表用 UTF-8 BOM，浮点数最多保留 9 位有效数字。比较阈值时使用时间序列，表格舍入不代表传感器精度。
- 有行而某列为 `nan` 表示该字段在此处没有导出。事件窗口内控制拍跳号表示缺样。不同事件之间还会跳过未选区间，不能跨窗口统计丢样率。结果表中的空白单元格表示规定范围内无法确认，不能作零处理。
- 所有角度均为度、角速度为度每秒，单独标注 `rad` 的列除外。轮速为相对转速 rpm，力矩为 N·m，电流为 A。时间窗默认含左端、不含右端。相邻样本没有插值。

<a id="j1-j2"></a>

## 图 3-1 与图 4-6

两图来自 [J1/J2 挂载对照](../../studies/05_joint_redesign/2026-12-01_J1_J2_compare/analysis/REPORT.md)。`t_s` 沿用原图的 `tick × 0.002` 秒，比第六章以首拍为零的时间多 2 ms。

| 片段 | 绘图范围 | 列的意义 |
| --- | --- | --- |
| [J2](timeseries/J2.csv.gz) | 20 至 45 s，含两端，11,933 行 | `module_delta_deg`、`estimate_delta_deg` 为模块角、主控估计角各自减去窗口首个模块角。`warning` 是观测器警告位，首次可见于 34.864 s |
| [J1](timeseries/J1.csv.gz) | 75 至 165 s，900 行，含左右各一个相邻点 74.902、165.002 s 供裁切散点 | 主记录、平衡点、快补偿三路按同一控制拍取交集，限接管样本。`n_rpm` 为轮速，`theta_deg` 为估计角，`ref_deg` 为已用参考，`fast_nm` 为快补偿目标 |

第三章图 3-1 右半幅来自模型。两幅实测图不能据以重算全程观测器标志计数、三路交集筛选或全部相邻拍的记忆误差。

<a id="push"></a>

## 短推

[Dynamic](timeseries/Dynamic.csv.gz) 的六次短推来自[桥接试验](../../studies/04_lqr_and_equilibrium/2026-11-27_lqr_bridge/analysis/REPORT.md)，[172](timeseries/172.csv.gz) 的八次来自[增量反馈试验](../../studies/04_lqr_and_equilibrium/2026-11-27_lqr_trial/analysis/REPORT_P22.md)。每条记录的 `event` 从 1 开始。`anchor_k` 是作者用整份记录检测到的峰值拍，`offset_ticks` 是相对它的有符号拍数。两者相加为 $k=\mathrm{tick}-1$，时间为 $k/500$ 秒。

- 峰前 [−3, −1) s 用滤后速率 `qf_deg_s` 和轮速 `n_rpm` 取中位基线。峰后 [0, 3) s 保留速率，可确认全部 14 次的首次 2 s 驻留。超过 34 ms 的间隔打断驻留。
- [−0.5, 8) s 保留轮速、命令 `u_nm` 和削顶位 `clip`。所选行均处于平衡模式。窗口足以复算这些已选事件的指标和配对，无法重新检索整场漏选的峰。

| 结果 | 字段 |
| --- | --- |
| [14 次短推](ch06_push.csv) | `anchor`、`rec` 为锚点时刻与恢复用时（s），`sign` 为峰时滤后速率的符号，取符号前不扣基线，`amp` 为扣除基线后的速率幅值。`cmd` 为命令绝对峰值，`cost` 为该峰值除以幅值，`clip_ms` 是观测到的削顶毫秒数。`pre` 是轮速基线，`travel` 为轮速最大偏离除以速率幅值 |
| [2 组最优配对](ch06_matches.csv) | 在 576 个同向不重复配对中最小化 `cost_log`，即幅值比对数的绝对值之和。`Dynamic_i_to_172` 给出对应的 172 事件号，`figure=1` 标出图 6-2 所用解。`*_min_pct`、`*_median_pct`、`*_max_pct` 按每对相对变化百分比统计 |

<a id="load"></a>

## 挂载与撤载

[RF2](timeseries/RF2.csv.gz)、[D50a](timeseries/D50a.csv.gz) 来自[首轮](../../studies/05_joint_redesign/2026-12-02_feedback_pair/analysis/REPORT.md)，[D50b](timeseries/D50b.csv.gz) 来自[重复试验](../../studies/05_joint_redesign/2026-12-02_feedback_pair/analysis/repeat/REPORT.md)。每条记录依次含一载、一撤、二载、二撤。原始控制计数 $K=\mathrm{tick}$ 从 1 开始，公开列 `k` 已换成 $k=K-1$。各记录单独计时，记录时间为 $k/500$ 秒，事件相对时间为 $(k-k_0)/500$ 秒，$`k_0`$ 是响应起点拍。导出前核对了有效接管、无重新初始化和命令限幅关系，未附原始配置头和整场状态。

| 信号 | 取样范围和含义 |
| --- | --- |
| `u_nm` | 以记录开头计，RF2 和 D50a 的四个搜索窗从 80、138、198、258 s 起，D50b 从 64、122、182、244 s 起。各保留到首次直接观测到最终命令幅值超过 0.16 N·m，足以重找 0.08、0.12、0.16 三档起点。以下相对时间默认以首次直接观测到幅值超过 0.12 N·m 的控制拍为零 |
| `n_rpm` | [−12, 45) s，覆盖峰窗、撤载衰减及换基线检查 |
| `theta_deg`、`ref_deg` | [15, 25) s 保留观测角和已用参考，另在 [−12, −2)、[35, 45) s 保留参考 |
| `q_deg_s`、`qf_deg_s`、`err_deg` | 原始速率、滤后速率、估计角减当拍参考。覆盖 [−2, 8) s 及三个起点各自向后 30 s 的联合恢复搜索 |
| `raw_nm`、`u_nm`、`iq_a`、`clip` | [−2, 8) s 的未限幅请求、限幅后命令、反馈电流及削顶位。为图 6-1，RF2 首次加载另保留 [−9, 78) s 的轮速、观测角、参考、命令和电流 |
| `prev_nm` | 仅在峰窗缺口的紧邻后继行保留上一拍基础命令，连续缺拍只能读回最后一拍。若接管连续、记忆未重置、无辨识注入且最终限幅未再改变命令，可据此检查更早的越限。搜索窗其余部分没有完整的命令记忆。按单精度比较 1.6 N·m 边界，满幅不等于一定削顶 |
| `prev_rpm10` | 撤载后 25 s 内缺口的后继行，含 25 s 端点。导出时用绝对轮速减原始角速度，乘 $300/\pi$ 后取最近整数。除以 10 得上一拍发布轮速，限用于敏感性检查 |

平衡点辅助片段 [RF2](timeseries/RF2_eq.csv.gz)、[D50a](timeseries/D50a_eq.csv.gz)、[D50b](timeseries/D50b_eq.csv.gz) 各含两次撤载后的 [0, 25) s。保留独立控制拍 `k`、有效且接管 `valid`、残差暂停 `held`、准许更新 `updating`、力矩保护 `guard` 和残差 `residual_rad`。布尔列 1 表示成立。按各自时间轴统计，不能把稀疏辅助帧当作每拍状态。

**读回的条件。** 历史配置、发布顺序与接管递推须保持连续。连续缺多拍时，后继行只能约束紧邻它的一拍。脚本不会补造姿态、控制标志或实测电流。原始事件统计与读回敏感性结果分列保留。

## 第六章结果表

| 表格 | 字段分组 |
| --- | --- |
| [12 个事件](ch06_events.csv) | `record`、`event` 标识记录与事件，`origin_s` 是记录内首次直接观测到越限的起点。`peak_t_s`、`t80_s`、`t20_s` 均相对该起点。图 6-5 的横轴再减 `peak_t_s`。详见下表 |
| [108 行撤载对照](ch06_joint_grid.csv) | `onset_nm`、`wheel_rpm`、`angle_deg`、`rate_filtered_deg_s`、`dwell_s` 为共同门槛与驻留时长。`rf2_*`、`d50_*` 各列起点和联合恢复时间，`advance_s` 为前者用时减后者用时。27 组条件复用同一对事件 |
| [6 次撤载核验](ch06_release_checks.csv) | `witness_s` 为 80% 过线前最后可见的静稳计时重置证据，`confirmed_s` 为 20% 驻留确认，`quiet_upper_ms` 是两者间隔。`last_held_seen_s` 和 `first_unheld_seen_s` 给出观测边界。轮速补读前后分别看 `missing/remaining`、`base_rpm/checked_base_rpm`、`original_s/checked_s` 和两组过线时刻 |

事件表中 `_s`、`_ms` 分别为秒和毫秒，`_mdeg` 表示千分之一度。核验表的 `mid_*`、`stay_*`、`tail_*` 对应中段、确认驻留、尾窗，后缀 `valid/held/shared/max_gap_ms` 依次为有效帧数、暂停帧数、与主记录同拍数及最大相邻间隔。

过线与联合达标都记合格段的起点。轮速中段从偏差峰搜索到响应后 15 s 以前，要求跨满 0.2 s。联合恢复在 [0, 30) s 内搜索，默认跨满 5 s。相邻可见样本相隔超过 50 ms 即中断。脚本另查起点读回、轮速读回与中段削顶界，起点读回和削顶界的结果只输出到终端。

| 事件表指标 | 含义 |
| --- | --- |
| `peak_rpm`、`reserve_rpm` | 峰窗内绝对值最大的有符号轮速，以及 3000 rpm 减去其幅值 |
| `n_pre`、`tail_rpm`、`late_rpm`、`drift_rpm`、`tail_p95` | 前窗、尾窗、晚窗轮速均值，晚窗减尾窗，以及尾窗轮速绝对值的 95 分位，均为 rpm。`ref_*_deg`、`theta_tail_deg` 为相应角度均值 |
| `peak_t_s`、`t80_s`、`t20_s`、`decay_s` | 相对尾窗基线的偏差峰时刻、两次通过并满足驻留的起始时刻及两者之差。`peak_t_s` 未必是 `peak_rpm` 出现的时刻。`baseline_min_s/max_s` 给出换用四个基线窗的范围 |
| `rec_s`、`rpm_only_s`、`rec_raw_s`、`rec_10s`、`no_gap_s` | 联合恢复、仅轮速、原始速率替代、驻留改为 10 s、禁止缺拍。`last_bad` 是首次通过前一条记录未满足的条件。`hold_rows/hold_missing` 给出确认段可见行数和缺拍数 |
| `joint_*rpm_*mdeg`、`onset_min_s/max_s` | 九组轮速和角度门槛下的联合恢复用时，以及改换起点阈值时默认联合恢复用时的范围 |
| `missing`、`gap_ms`、`clip_ms`、`clip_seen_ticks` | 峰窗缺拍数、最大相邻间隔、可见削顶时长与拍数。`raw_nm/cmd_nm/iq_a/ref_err_deg/qf_deg_s/q_deg_s` 取峰窗内相应量的绝对峰值 |
| `missing_interior/at_limit/unknown`、`clip_lower_ms/flag_upper_ms/memory_upper_ms` | 缺拍按读回分为限幅内、满幅和未知。削顶下界仅计可见标志，宽上界计入全部缺拍，条件上界排除读回限幅内的拍 |

[回到复算示例](../full/B_计算与实验复现索引.md#b4)　·　[返回目录](../full/README.md)
