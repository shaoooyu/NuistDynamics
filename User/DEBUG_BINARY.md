# 连续采集二进制协议 NDB1 / version 1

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

## 每帧固定 100 字节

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

```powershell
python tools/record_debug.py COM5 experiments/2026-10-31_balance/raw/run_bin_001.csv --rate 500 --format bin --seconds 60
```

生成同名 `.csv`、`.bin`、`.quality.json`，拒绝覆盖任何已有文件。bin 保存此次接收的所有原始字节，包含开始的文本确认以及 END 后同一接收块中的文本；不是只有帧的裸数组。CSV 由校验有效的数据生成，保留参数快照与回复。正常 END 转换成兼容的 `# stream_end`、`# end` 和 `result=end`；取消不生成正常结束标记。不插值、不修补损坏样本。

`quality.json` 保存帧数、CRC/结构错误、跳过字节、序号缺口、不完整消息、样本数、板端丢样、取消丢弃数和完整性。`unavailable_transmitted` 以有效 END 的 samples 减去解码样本数，缺少 END 或计数矛盾时为 null。`complete_without_loss` 还要求 BEGIN、全部元数据、正常 END、无缺帧/丢样/损坏/未完成片段。它不能替代数据物理有效性与控制时序检查。

离线重新解码到**新文件名**：

```powershell
python tools/debug_binary.py experiments/2026-10-31_balance/raw/run_bin_001.bin --output build/redecoded_001.csv
python tools/analyze_debug.py build/redecoded_001.csv --strict
```

100 字节 × 500 Hz = 50000 B/s，8N1 线上为 500000 bit/s，约占 921600 的 54.3%，另有头/回复开销。固件仍使用单 DMA 发送缓冲、512 条采样环形缓冲，不阻塞控制来等待发送。本实现不修改无线模块 RTS；实际吞吐、无线完整性及实时控制影响需上板长时间测试。
