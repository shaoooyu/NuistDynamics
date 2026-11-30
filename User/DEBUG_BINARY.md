> 2026-11-05 配置 v5 重构已实施。当前操作、存档、schema 5 和测试入口见 [重构操作说明](../docs/CONTROL_REFACTOR_OPERATIONS_20261105.md)。下文保留历史接口/实验说明，与新版冲突时以上述说明为准。

> 2026-11-06：发送端已改为双槽DMA流水发送，500Hz/schema5保持不变。故障定位及上板操作见[采集丢样修复](../docs/CAPTURE_TRANSPORT_FIX_20261106.md)。下文单发送缓冲说明为历史实现。

# 连续采集二进制协议 NDB1 / version 1

2026-11-06：新增 [profile22](PROFILE22_IDENTIFICATION.md)，0.70 Hz、18 mN·m、AB、184 秒。沿用现行 schema5 / identify version6，wave version4 的 `tone_peak_nm=0.018`；解码器的 profile 上限同步扩为 22，17～21 的波形定义不变。

仅适用于正常应用的连续采集。有限采集仍为 CSV；普通控制台仍为文本。

## 命令和输出切换

```text
capture stream 100 [csv|bin]
capture stream 250 [csv|bin]
capture stream 500 [csv|bin]
```

方括号表示可选参数，不输入方括号。省略格式默认 `csv`。命令大小写敏感，不支持 `binary` 等别名。编号语法沿用 `@9001 capture stream 500 bin`。`info` 的 capabilities 回复公布格式及帧版本。

bin 启动返回文本 `# R id=9001 result=ok format=bin binary_protocol=1 frame_bytes=100`。此前排队的文本回复全部完成 DMA 后，开始输出 BEGIN 帧。BEGIN 至 END 之间的所有板端输出均为二进制帧；电脑发给板子的命令始终是现有文本、以换行结束。

BEGIN 后发送四行元数据：现有 stream_v1 头、motor_config、tuning、25 列列名；随后发送样本。元数据和命令回复以文本作为帧内载荷，长行分片。日志订阅和其他批量输出仍受原来的输出互斥约束；控制请求、capture status 等回复使用 REPLY 帧。持续命令输入仍可能挤占采样发送带宽。

`capture stop` 停止取样，排空已接受的样本和待发回复，然后发送正常 END。END 的 DMA 完成后恢复文本控制台、释放输出槽位，采集进入 done。bin 的 END 本身就是原始启动请求的完成通知，不再另发文本 `result=end`。

`output cancel` 停止取样并丢弃待发样本，完成当前已经开始分片的消息，发送封装的取消/命令回复，然后发送取消 END。END 已提交 DMA 时无法追溯改写，取消确认可能在正常 END 之后以文本返回。若在 BEGIN 前取消，只返回文本取消回复，不生成二进制帧。取消后不能 fetch 重导。停止采集和取消输出均不停止电机。

## NDB2 / schema 4：动态反馈扩展

2026-11-04 起，动态 `shadow/on` 的 `ident record` 使用 NDB2；动态 off 仍为 NDB1/schema 3，普通调试采集仍为 NDB1/schema 1。现有 schema 2 文件继续可解码。操作见 [动态反馈](DYNAMIC_FEEDBACK.md)。不要用旧版解码器接收 NDB2。

NDB2 每帧固定 **128 字节**：魔数 `NDB2`，偏移 4 的版本为 2，偏移 12 的数据区长 112 字节，偏移 124 的 CRC32 覆盖前 124 字节。类型、序号、FIRST/LAST、补零、BEGIN 的 24 字节和 END 的 48 字节含义沿用 NDB1。BEGIN 的 sample_schema=4；SAMPLE 有效长度=112。当前固件的文本仍按每片最多 84 字节发送，其余数据区补零。

schema 4 SAMPLE 前 84 字节 **完整沿用 schema 3**，追加以下小端字段：

| 数据区偏移 | 类型 | 字段 |
| --- | --- | --- |
| 84 | float32 | rate_slow_rad_s |
| 88 | float32 | nominal_raw_nm |
| 92 | float32 | dynamic_added_nm |
| 96 | float32 | dynamic_shadow_nm |
| 100 | float32 | dynamic_roll_ref_rad |
| 104 | float32 | dynamic_rate_ref_rad_s |
| 108 | uint32 | dynamic_flags |

追加的字段定义、限幅语义和 flags 位见动态反馈指南。schema 4 必须有 `# dynamic version=1 ...` 和 `# rate_filter ... mode=2 ...`，列名必须与版本一致。新的 off/schema 3 记录也包含 mode=0 动态元数据；旧 schema 3 缺少这一行仍兼容。所有模式/调参元数据来自采集开始时的快照，辨识开始会再次检查一致性。

## NDB1：每帧固定 100 字节

所有整数小端，浮点 IEEE 754 binary32。禁止依赖 C 结构体填充和内存布局。

| 帧内偏移 | 大小 | 内容 |
| --- | --- | --- |
| 0 | 4 | ASCII `NDB1`，十六进制 `4E 44 42 31` |
| 4 | 1 | 版本，当前 1 |
| 5 | 1 | 低 6 位为类型；bit7 FIRST，bit6 LAST |
| 6 | 2 | 数据区有效长度，0～84；不改变帧总长度 |
| 8 | 4 | 传输序号，从 BEGIN 的 0 开始，每成功提交一帧递增，uint32 回绕 |
| 12 | 84 | 数据区；未使用字节必须为 0 |
| 96 | 4 | CRC32，小端，覆盖前 96 字节，包括补零 |

CRC 为 CRC-32/ISO-HDLC：反射多项式 `0xEDB88320`，初值与最终异或均为 `0xFFFFFFFF`，与 Python `zlib.crc32` 一致；`123456789` 的校验值为 `0xCBF43926`。接收端通过魔数、版本、类型、长度、补零和 CRC 共同判帧，不能按换行或仅按魔数切分。

| 类型 | 值 | 有效载荷 |
| --- | --- | --- |
| BEGIN | 1 | 24 字节，下面定义的 6 个 uint32 |
| SAMPLE | 2 | 84 字节采样快照 |
| META | 3 | 一行配置/列名文本的分片，1～84 字节 |
| REPLY | 4 | 一行命令回复文本的分片，1～84 字节 |
| END | 5 | 48 字节，下面定义的 12 个 uint32 |

只有 META/REPLY 使用 FIRST/LAST。单帧消息同时置两位，长消息首帧置 FIRST、末帧置 LAST，中间帧均不置。完整消息含 CRLF，不含 NUL，最长 511 字节。固件完成一整条消息的分片后才发送其他消息；接收端遇到序号缺口必须丢弃未完成消息，不能把不同消息的片段拼接。

BEGIN 字段顺序：`request_id, clock_hz, divider, control_period_ms, can_protocol, sample_schema`，均为 uint32。当前后三者为 `2, 4, 1`；divider 为 5/2/1，对应 100/250/500 Hz。

## 当前辨识采集 schema=3

动态 off 时 `ident record` 返回 `sample_schema=3`，只支持 500 Hz。`ident configure 1..21`，STOP 配置、人工启动、心跳和中止流程与下述历史 schema 2 相同。schema 3 保留 84 字节载荷 / 100 字节帧长；动态 shadow/on 使用上述 schema 4，普通 `capture stream` 的 schema 1 不变。新版主机工具兼容 schema 1/2/3/4，旧工具需升级。

| 数据区偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0 | uint32 × 3 | tick, ms, imu_seq |
| 12 | float32 | rate_filtered_rad_s，替代 schema 2 的 imu_age_cycles |
| 16 | uint32 × 4 | motor_age_ms, run_id, ident_tick, packed_status |
| 32 | float32 × 9 | roll_rad, rate_rad_s, wheel_rpm, base_nm, requested_nm, applied_nm, torque_cmd_nm, roll_ref_rad, rate_ref_rad_s |
| 68 | int16 × 2 | iq_cmd_2ma, iq_2ma |
| 72 | uint16 × 4 | foc_status, ilimit_ma, tx_seq, ack_seq |
| 80 | int16 | vq_mv |
| 82 | uint16 | vbus_mv |

Python 格式 `<3If4I9fhhHHHHhH`。status：bits 0–2 mode、3–5 phase、6–10 reason、11–15 profile、16–23 flags、24–30 faults、31 filter_valid。所有当前故障位均在七位范围内。解码后展开 `mode,ident_phase,ident_reason,ident_profile,flags,faults,filter_valid`；电流仍乘 2 转成 mA。`rate_rad_s` 始终为原始角速度。

BEGIN 后共七行元数据：stream 头、motor_config、tuning、identify、identify_wave、rate_filter、列名。必需的滤波元数据为：

```text
# rate_filter version=1 mode=0 cutoff_hz=8 sample_ms=2 method=bilinear b=0.04789820313 a=0.90420359374 protection=raw
```

mode 0/1/2 为 off/shadow/on，模式在采集开始冻结。off 或控制器未运行时，滤波列等于原始值、filter_valid=0；shadow/on 正常计算后 filter_valid=1。schema 3 不再传输逐样本 IMU 年龄，不能从替代列推断年龄；imu_seq 和 flags 仍用于新鲜度判断。

当前 identify 版本为 6。profile 13/14 为 0.55+1.6/2.2 Hz、6+6 mN·m；15/16 为相同频率、6+9 mN·m。它们使用 `identify_wave version=3`，`bins=11,32` 或 `11,44`、`phase_rad=0,0`、`scale=weighted`、`tone_peaks_nm=0.006,0.006` 或 `0.006,0.009`、6 周期。1–12 档仍沿用各自波形版本与波形。具体操作见 [滤波/双频指南](RATE_FILTER.md)。

17–20 使用 `identify_wave version=4 kind=phase_blocks`；以 `ident_tick` 及文件头的段起点、长度恢复块名，未改 payload。17/18 为 0.55/0.7 Hz 的 AB，19/20 为 BA，峰值 6 mN·m、总长 92000 ticks。完整时序、状态含义及元数据校验见 [分段辨识指南](PHASE_BLOCK_IDENTIFICATION.md)。

21 使用 `identify_wave version=5 kind=amplitude_blocks`，`bins=11 order=AABB tone_peaks_nm=0.006,0.018,0.018,0.006 starts_ticks=10000,51000,92000,133000 total_ticks=174000`；每段 31000 ticks、段间背景 10000 ticks，波形和载荷定义见 [幅值对照指南](AMPLITUDE_BLOCK_IDENTIFICATION.md)。采集器在允许 Enter 开始前校验完整时序，旧 version 5 的 17–20 记录仍受支持。

## 历史辨识采集 schema=2

以下保留旧数据的字节定义及旧固件行为；当前固件辨识档位输出上述 schema 3 或 4。

辨识模式使用独立命令，不与普通连续采集共用采样率参数：

```text
ident configure 1..12  # 必须在 STOP 下执行
ident record           # 启动 schema=2 二进制连续采集
ident start            # 车辆已经进入 BALANCE 且元数据发送完成后执行
ident heartbeat        # 主机每 300 ms 发送一次
ident abort            # 只取消激励，保持平衡
capture stop           # 停止采集并排空二进制输出
```

`ident record` 返回 `sample_schema=2` 后，主机必须等待 BEGIN、全部元数据和列名，再发送 `ident start`。schema=2 固定 divider=1，即 500 Hz。

主机的 `Recording ready` 只表示采集链路就绪。辨识启动还要求车辆已进入 BALANCE、反馈新鲜、使用纯 P 参数且 `abs(wheel_rpm) < 500`。运行中的轮速退出阈值为 800 rpm，两者用途不同。`ident start` 拒绝时回复 `code=IDENT_NOT_READY reason=... wheel_rpm=... start_limit_rpm=500`；`WHEEL_SPEED` 表示转速过高，`NOT_BALANCING` 表示未进入自主平衡，`TUNING_CHANGED` 表示采集后参数发生变化，`CAPTURE_DROPPED/CONTROL_OVERRUN/CAPTURE_BACKLOG` 表示板端采集或时序条件未通过。回复报告首个未通过的条件。修改参数或板端采集已经丢样/超时后，应停止采集并用新文件名重新配置；不得通过放宽阈值掩盖原因。

```text
uint32 × 8: tick, ms, imu_seq, imu_age_cycles, motor_age_ms, run_id, ident_tick, packed_status
float32 × 9: roll_rad, rate_rad_s, wheel_rpm, base_nm, requested_nm, applied_nm, torque_cmd_nm, roll_ref_rad, rate_ref_rad_s
int16 × 2: iq_cmd_2ma, iq_2ma
uint16 × 4: foc_status, ilimit_ma, tx_seq, ack_seq
int16: vq_mv
uint16: vbus_mv
```

`packed_status` 位域为：bits 0--2 mode，3--5 ident_phase，6--10 ident_reason，11--14 profile，15--22 flags，23--30 faults，bit 31 保留且必须为零。主机解码器会展开为 CSV 中的 `mode,ident_phase,ident_reason,ident_profile,flags,faults` 六列，并把电流单位从 2 mA 恢复为 mA。

profile 1/2 是正负 5 mN·m 单脉冲，3/4 是正负 10 mN·m 单脉冲；5/6、7/8、9/10 是相位 A/B 的 4 周期多正弦，总峰值上界分别为 5、10、30 mN·m。上界不等于实际峰值，也不是每个频点的幅值。9/10 是 7/8 整体的 3 倍，预计实际峰值约 17.79/19.06 mN·m、稳定 RMS 约 6.70 mN·m。多正弦自启动起约 112 s 完成，含 10 s 基线、82 s 激励及 20 s 恢复。角度、角速度、轮速、基线力矩、反馈新鲜度及主机心跳均有保护阈值。`ident abort` 或异常会记录终止阶段与原因，之后仍需 `capture stop` 完成二进制 END。

profile 11/12 为三频相位 A/B：0.55、0.7、3 Hz，每个分量峰值 0.006 Nm，总峰值上界 0.018 Nm；主机执行实际 C 波形测得指令峰值约 0.01786/0.01775 Nm，稳定 RMS 约 0.00735 Nm。这些是指令值，不是实测轴端力矩。每周期 20 s，共 6 周期；自启动起 152 s 完成，含 10 s 基线、122 s 激励及 20 s 恢复。首周期包含渐入，不用于稳态估计；使用 30–130 s 的 5 个完整周期。原 1–10 档波形不变。

当前 `identify` 元数据版本为 3；11/12 的 `identify_wave version=2` 记录 `bins=11,14,60`、相位、`scale=1/3`、`tone_peak_nm=0.006` 和 `cycles=6`，原档位仍输出波形版本 1。NDB1 帧版本、schema=2 字节布局及 100 字节帧长不变。使用新档位必须同步更新 `record_identification.py` 与 `debug_binary.py`，旧解码器可能拒绝新 profile。新增档位不会自动运行或改变平衡增益；仍须 STOP 配置、采集就绪、稳定 BALANCE 后人工 Enter 启动。操作与分析入口见 [三频辨识操作说明](../docs/research/three_tone_identification.md)。

## SAMPLE 数据区布局

以下偏移相对于数据区起点，即帧偏移 12。

| 偏移 | 类型/数量 | 顺序与含义 |
| --- | --- | --- |
| 0 | uint32 × 11 | tick, ms, cycles, period_cycles, work_cycles, imu_seq, imu_age_cycles, motor_age_ms, mode, faults, flags |
| 44 | float32 × 6 | roll_rad, rate_rad_s, wheel_rpm, torque_cmd_nm, roll_ref_rad, rate_ref_rad_s |
| 68 | int16 × 2 | iq_cmd_2ma, iq_2ma，**每单位 2 mA** |
| 72 | uint16 × 4 | foc_status, ilimit_ma, tx_seq, ack_seq |
| 80 | int16 | vq_mv |
| 82 | uint16 | vbus_mv |

Python 解包格式为 `<11I6fhhHHHHhH`，大小 84。电脑转 CSV 时，两个电流字段乘 2，列名恢复为 iq_cmd_ma/iq_ma；其他字段保持现有 CSV v3/stream_v1 的单位和含义。无效值、flags、DWT 回绕及不同传感器之间的时间延迟与 [DEBUG.md](DEBUG.md) 一致。500 Hz 是控制快照频率，不保证每行都是新的 IMU/FOC 测量。

## END 数据区布局

12 个 uint32，依次为：

```text
request_id, reason, samples, dropped, ticks,
period_min_cycles, period_max_cycles, work_max_cycles, overruns,
uart_errors, tx_aborts, discarded_queued
```

reason=0 为正常停止，1 为取消。samples 为已移出采集队列、提交到 UART DMA 的样本数；不是电脑确认收到的数量。dropped 为板端满缓冲丢弃的新样本；discarded_queued 为取消时主动丢弃的待发样本，正常停止为 0。其余统计与 CSV 相同。取消计数在清队列前冻结；正常结束的计数在排空后冻结。

样本序号 tick 与传输帧序号不同：tick 每个控制周期递增（250 Hz 样本相邻差 2）；传输序号包含配置/回复等所有帧。CRC 错误、缺帧、缺样、MCU dropped 分别报告，不能直接相加。不自动重传；成功提交后发生的 DMA 中止或无线丢失仍可能造成数据缺失。结束帧损坏、取消或重启均不算正常完整结束。单次采集不支持跨完整控制 tick 回绕（约 99 天）。

## 电脑文件与验证

2026-11-21：`ident record moving` 的 NDX1 辅助链新增 type=12 飞轮余量帧（10 Hz，
44 字节 `<II8fI>`），元数据声明 `momentum=reserve_reference_v1 momentum_hz=10`。
主样本 schema 不变，配置升级 v10。字段与有效性见 [MOMENTUM_REFERENCE.md](MOMENTUM_REFERENCE.md)。
新版工具将其保存为 `.momentum.csv`，仍支持旧配置与旧辅助帧。

```powershell
python tools/record_debug.py COM5 experiments/2026-10-31_balance/raw/run_bin_001.csv --rate 500 --format bin --seconds 60
```

生成同名 `.csv`、`.bin`、`.quality.json`，拒绝覆盖任何已有文件。bin 保存此次接收的所有原始字节，包含开始的文本确认以及 END 后同一接收块中的文本；不是只有帧的裸数组。CSV 由校验有效的数据生成，保留参数快照与回复。正常 END 转换成兼容的 `# stream_end`、`# end` 和 `result=end`；取消不生成正常结束标记。不插值、不修补损坏样本。

`quality.json` 保存帧数、CRC/结构错误、跳过字节、序号缺口、不完整消息、样本数、板端丢样、取消丢弃数和完整性。`unavailable_transmitted` 以有效 END 的 samples 减去解码样本数，缺少 END 或计数矛盾时为 null。`complete_without_loss` 还要求 BEGIN、全部元数据、正常 END、无缺帧/丢样/损坏/未完成片段。它不能替代数据物理有效性与控制时序检查。

`record_debug.py` 的 bin 模式在停止后最多等待 30 秒；未收到停止确认时每秒重发一次 `capture stop`，重发前附加换行以恢复被截断的命令。收到停止确认即停止重试，但仍必须收到有效 END 才结束。不会用停止确认替代 END，也不会补造缺失数据。

在线采集生成的质量 JSON 另外包含 `host`：退出原因及异常、接收字节数、运行/最后接收时间、停止请求时间、发送次数、是否收到停止确认，以及观察到的最大串口接收队列字节数。离线重解码无法恢复这些主机事件。队列峰值只是观测值，不能单独证明接收端未溢出。

离线重新解码到**新文件名**：

```powershell
python tools/debug_binary.py experiments/2026-10-31_balance/raw/run_bin_001.bin --output build/redecoded_001.csv
python tools/analyze_debug.py build/redecoded_001.csv --strict
```

100 字节 × 500 Hz = 50000 B/s，8N1 线上为 500000 bit/s，约占 921600 的 54.3%，另有头/回复开销。固件仍使用单 DMA 发送缓冲、512 条采样环形缓冲，不阻塞控制来等待发送。本实现不修改无线模块 RTS；实际吞吐、无线完整性及实时控制影响需上板长时间测试。
# 2026-11-27：LQR schema 8

LQR shadow/on 使用 NDB3（164 字节）、schema 8；OFF 仍使用旧 schema。
字节 0～83 保留 schema 7 的公共字段；84～107 为 6 个 float：
`lqr_previous_nm, lqr_raw_nm, lqr_limited_nm, lqr_reference_rad, lqr_wheel_rad_s, lqr_legacy_nm`；
108 为 uint32 `lqr_flags`；112/116 为 float `slow_applied_rad, slow_next_rad`；120 为 uint32 `slow_flags`；
124～140 为原五个 observer float；144 为 uint32 `observer_flags`。
配置 v11 新增 `lqr.mode`；`# lqr` 记录候选版本与精确浮点系数。
旧解码器不得按 schema 7 解读这些诊断槽。更新后的 `tools/debug_binary.py` / `bike.py` 已支持。
操作和记忆/注入规则见 [LQR.md](LQR.md)。


## 平衡位置参考扩展（2026-11-29，v2）

配置v12在v11的54字段后追加6个 `equilibrium.*` 字段；配置v13再追加 `lqr.wheel_scale`，共61字段；Flash布局版本14。
旧Flash v13读取时仅重置equilibrium为新版默认OFF，新增倍率为1，其余字段保留；迁移不自动写Flash。
历史配置摘要和schema8主样本保持兼容，主帧仍为164字节、500Hz。

联合采集新增NDX1 type13，payload为 `<II8fI`，44字节，10Hz：
`tick,ms,beta_rad,body_term_rad,wheel_term_rad,residual_rad,target_rad,candidate_rad,applied_rad,wheel_lp_rad_s,flags`。
对应导出 `.equilibrium.csv`。beta为绝对测量角；target/candidate/applied为相对manual trim的偏移。
应用值属于当前tick，候选属于本tick更新后状态。非平衡阶段为全零无效记录。

`# moving_v1`声明 `equilibrium=momentum_equilibrium_v2 equilibrium_hz=10 eq_jg=0.052483054085 eq_jwg=0.000143251770164`。工具继续兼容历史v1。
仅功能编译启用时声明，仅运行模式非零时发送type13。旧文件没有该声明时不会要求type13。
位值1/2/4为VALID/SHADOW/ON，8/16为READY/UPDATING，32/64/128/256为IDENT/MOTION/SATURATION/SETTLING，
512/1024/2048/4096/8192为RANGE/SLEW/SOURCE/SEEDED/RESIDUAL_LIMIT。READY不是估计置信概率。
v2新增16384/32768/65536为RESIDUAL_HELD/TORQUE_GUARD/RESERVE。MOTION和SATURATION在v2不再必然阻止参考跟踪，允许与UPDATING同时出现；IDENT/SETTLING/SOURCE仍禁止UPDATING。
`# lqr wheel=`为乘 `lqr.wheel_scale` 后的实际系数，工具与完整配置交叉核验。
完整算法、门控和采集命令见 `User/EQUILIBRIUM_REFERENCE.md`。

## LQR响应倍率（2026-11-29）

配置v14在v13的61字段后追加`lqr.response_scale`，共62字段；Flash v15。
v14 Flash完整保留旧设置，新增响应倍率默认为1。schema8、type13及其采样率不变。
`# lqr`中的memory/angle/rate/wheel均为实际响应倍率后的系数；wheel同时包含轮速反馈倍率。
公式仍为incremental_172_v1，解码/审计必须结合配置中的response倍率，不再假设固定memory。
工具兼容无此字段的旧文件，按response=1核验。详见`User/LQR_RESPONSE.md`。


## 2026-11-30: fast compensation and moving handover

Configuration v15 appends `fast.mode` and `equilibrium.moving_mode` (64 fields); Flash v16.
Schema8 main records are unchanged. NDX1 type14 uses `<II8fI>` at10Hz:
`tick,ms,beta_rad,uncompensated_nm,candidate_nm,applied_nm,shadow_total_nm,moving_candidate_rad,moving_rate_rad_s,blend,flags`.
Declared as `fast=momentum_fast_v1 fast_hz=10 fast_fc=1.6 fast_gain=0.65 fast_limit_nm=0.6`.
Flags: VALID1, SHADOW2, ON4, HELD8, LIMIT16, SEEDED32, MOVING64, IDENT128,
MOVE_READY256, MOVE_SHADOW512, MOVE_ON1024, MOVE_FALLBACK2048, MOVE_HELD4096.
`candidate_nm/applied_nm` are bounded feedforward targets before multiplication by `(1-a)`, not additive changes to total limited output.
`shadow_total_nm` has independent saturated recursion history along measured inputs/reference.
`momentum_equilibrium_v3` retains type13 payload and adds MOVING_UPDATE131072; SOURCE2048 may coexist with UPDATING16 only when MOVING_UPDATE is set.
Use `.fast.csv` to distinguish fallback moving integration from the original two-turn `.bias.csv` estimator.
Current tools retain v1/v2 reference telemetry and configuration v5-v14 compatibility.
