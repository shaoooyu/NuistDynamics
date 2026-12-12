# 串口控制台、故障记录与采集协议

适用于正常应用 `APP_FOC_CURRENT_TEST=0`。默认 `APP_DEBUG_UART=1` 使用 USART1（921600、8N1）；设为 `3` 并重新构建可使用 USART3（921600、8N1），以 CubeMX 配置为准。独立标定使用另一套 [单字节命令](FOC_CALIBRATION.md)。上位机工具的安装和绘图说明位于本地 `tools/README.md`。

## 快速操作

串口助手用文本模式，每条命令附加 CR、LF 或 CRLF，关闭自动重复。逐条等待回复：

```text
info
status
check
log follow on
motor init
```

确认初始化完成回 STOP，prepared=1、stopped=1、faults=0，再检查姿态等入场条件，满足后请求 `balance start`。停止使用 `balance stop`。异常后保存 `fault show`、`log show`，处理原因并撤销启动请求，再 `fault clear`。完整上板顺序见 [FOC 接入与联调](FOC_INTEGRATION.md)。

## 命令表

| 命令 | 含义 |
| --- | --- |
| `help` / `info` | 实际命令列表 / 控制台与 CAN 版本、构建时间、限流限速等配置 |
| `status` | 两行日常状态：模式、故障、输出与数据年龄、姿态误差、轮速和 Iq |
| `status detail` | 原始姿态、FOC 电气反馈、CAN、首次停机、UART/日志和性能统计 |
| `perf` / `perf reset` | 读取 / 重置持续计时窗口；reset 不清 UART、日志、故障或采集 |
| `check` | 受理/就绪结论及失败项，角度/速度失败时列实际值和门限 |
| `motor init` | 显式初始化，完成停在 STOP |
| `rear status` / `rear diag` | 查看后轮状态和节点通信诊断 |
| `rear init` / `rear arm` | 后轮单独校准 / 完成 ARM 并输出零电流 |
| `rear torque <Nm> [ms]` | 后轮短时力矩脉冲；默认 1000 ms，最多 600000 ms，幅值限于 1.6 N·m（50 A，与飞轮相同） |
| `rear speed <rpm> [ms]` | FOC 本地速度环，主控 50 Hz 刷新目标；绝对值小于 2000 电机轴 rpm；省略时长持续运行，显式时长 1..600000 ms；自动 ARM_SPEED，可独立运行或在平衡时运行 |
| `rear speed` | 读取 controller=FOC、目标 rpm、ready、continuous、set_rpm、发送周期和 tuning=foc_default |
| `rear ground <rpm> <ms> [turns]` | 后轮落地起停。到达行驶时限或预计能在目标轴转数处停稳时，将目标速度切到零。 |
| `rear stop` / `rear clear` | 仅停止后轮 / 清除后轮故障 |
| `balance start` / `balance stop` | 请求启动 / 撤销启动、取消初始化或停止平衡 |
| `fault show` | 首次故障现场及当时参数 |
| `fault clear` | 清运行故障；先撤销启动请求，不自动重启 |
| `fault forget` | 删除首次故障；要求 STOP、无启动请求、运行故障已清且输出关闭 |
| `log show` / `log clear` | 按等级导出已有事件 / 清事件和覆盖计数，保留首次故障 |
| `log follow on/off` | 从当前时刻订阅 / 关闭订阅，默认关闭 |
| `log level info/warn/error` | 过滤输出等级；不影响记录与锁存，默认 info |
| `capture control` | 512 个控制周期，500 Hz，约 1.024 s |
| `capture imu` | 512 个首次观察到的新 IMU 帧，无新帧不会自动填满 |
| `capture long` | 每 10 周期取一个瞬时点，50 Hz，约 10.24 s |
| `capture stream 100/250/500 [csv/bin]` | 指定频率连续采集，省略格式默认 CSV；bin 为定长二进制，直到显式停止 |
| `capture status` | 状态、样本数、容量、queued 积压和 dropped 丢样 |
| `capture stop` | 有限采集冻结；连续采集停止取样并排空；不停止电机 |
| `capture fetch` | 重复导出冻结的有限采集，RAM 数据保留 |
| `capture clear` | 清除/取消采集；不停止电机，导出中需先取消输出 |
| `output cancel` | 取消输出；保留有限采集和首次故障，连续流则丢弃待发样本、无正常结束标记 |

后轮先架空，`rear init` 后等待 `rear status` 确认 prepared=1、stopped=1、fault=0。直接 `rear speed 20`，无需 `rear arm`，自动 ARM_SPEED 并持续运行，直到 `rear stop`、屏幕主页下键或其他既有停机条件。主控持续刷新后轮 CAN 目标，无需反复发送串口命令（**注意**：上位机串口断开或停止采集**不会**撤销已启动的持续速度模式，且目标低于 30 rpm 时 FOC 端堵转守护处于盲区，联调低速持续运行需人工监护）。`rear speed 20 10000` 则运行 10 秒，到期关闭输出；重复命令更新目标，显式时长重新计时，省略时长切换为持续模式，保留后轮速度环积分。`rear speed 0` 主动控制零速，不等于停止输出。显式时长 0 被拒绝。速度环参数由后轮固件决定，当前配套 load23；以其 `SPEEDCFG` 为准。电流和速度模式之间先 STOP 再启动，不能在 `rear arm`/`rear torque` 运行中直接切为速度模式。

力矩调试仍使用 `rear arm`，确认 enabled=1 后在当前配置的 600 秒 ARM 窗口内发送 `rear torque 0.02 500`。INIT 会转动校准；运行限流 50 A 不代表 INIT 校准电流。力矩脉冲仅在独立测试模式受理，速度命令可在 BALANCE 下受理；`rear stop` 保留飞轮平衡，`balance stop` 停止两路。参数、指令优先级和通信超时见 [FOC 接入说明](FOC_INTEGRATION.md)。

`rear init` 的 accepted=1 仅表示主控受理。`rear status` 的 result_code=4 表示旧 FOC 拒绝请求；新固件增加 cause：ENCODER_READ / SPEED_INVALID / NOT_STATIONARY / ADC_ZERO / ADC_READ / VBUS_RANGE / ZERO_RESIDUAL / CHECK_START 等。`rear diag` 第二行区分当前 FOC 故障与首次停止现场，避免把拒绝后主控发送的急停误认为最初原因。出现故障后先记录两条查询，再 `rear clear`，等待 stopped=1、fault=0 后重新 INIT。限流仍为 500 mA 表示尚未应用成功后的运行配置，不能据此认定初始化拒绝是运行限流太小。

### 后轮落地起停

`rear ground <rpm> <ms>` 在行驶时限到达后切零。可选的 `turns` 是沿指令方向的正电机轴转数，反向行驶由负 `rpm` 指定。主控对收到的轮速积分，并按 PI4 落地数据估计切零后的剩余转数。估计达到目标或行驶时限到达时，主控将目标速度切到零。转数来自轮速反馈和制动估算，实际停点随负载和地面变化。

切零后，连续新鲜反馈在 ±2 rpm 内保持 200 ms 后停止后轮输出，制动窗口最长 5 s（总时限受 `min(drive_ms + 5000, 600000)` ms 约束，临近 600 s 总上限时制动窗口会缩短）。`rear stop` 可随时结束试验。上位机 `tools/bike.py record --ground-stop RPM DRIVE_MS --stop-at-turns TURNS` 可记录此次试验。省略 `--stop-at-turns` 时按时限切零。

联合采集的事件编号为 `60001` 开始、`60002` 到达行驶时限、`60003` 停稳、`60004` 制动超时、`60005` 按目标转数提前切零、`60006` 在新鲜反馈恢复但跨帧间隔异常时提前切零（若反馈持续超龄失效则直接走原后轮停机流程，未必产生 `60006`）。

## 参数事务

使用 `param show` 查看实际配置，`param fields` 查看字段。串口修改顺序为 `param begin`、`param set <字段> <值>`、`param validate`、`param apply`。`param diff` 查看差异，`param cancel` 放弃草稿。应用会写入槽 0，要求 STOP、输出已确认关闭且采集已结束并排空。`profile slots` 列出槽位，`profile save <1..5>` 将当前参数复制到备用槽，`profile load <1..5>` 读取备用槽并应用到槽 0。

## 回复、受理与输入恢复

可选编号 `@42 balance start`，回复如 `# R id=42 result=accepted operation=balance.start`。编号为 uint32，省略为 0，只关联回复，不保证重放去重或恰好执行一次。不要因回复超时自动重发电机操作。

| 前缀 | 内容 |
| --- | --- |
| `# R` | 命令回复；多行输出先 ok、最后 result=end |
| `# E` | 事件 |
| `# S` | 状态 |
| `# F` | 冻结故障 |
| `# H` | 帮助 |

`info` 报告控制台协议 **3**、CAN **v5** 和配置 **v17（66 个字段）**。有限 CSV 使用 `debug_v3`。普通二进制连续采集使用 NDB1，完整控制采集使用 NDB3，并可带 NDX1 辅助帧。格式与上位机兼容性见 [二进制协议](DEBUG_BINARY.md)。启停、初始化和清故障返回受理或拒绝，完成情况看实际状态和事件。

`check` 的 request=OK 表示可受理，ready=1 表示当前也满足入场条件，两者可以不同。ARMING 会再次检查。应用 STOP 不等于已取得输出关闭确认；还需 stopped=1。清故障后确认 faults=0、motor_fault=0、stopped=1，再决定是否 INIT/启动。

`ack_age_ms` 只由有效递增回执刷新，重复旧回执不刷新；短状态中不可用为 NA，完整字段为 UINT32_MAX。电机/IMU 年龄同样需检查有效性；最后提交的 Iq 可能在 STOP 后仍保留，不能单独判断输出。

命令最长 127 字节，支持空格/Tab，不支持缩写、分号多命令。非法控制字符、超长行、2 s 无新字符的未完成行会丢弃到下一换行。RX 错误/溢出会清空待处理字节并返回 RX_LOSS；先补一个换行恢复边界，再发完整命令。

同一时刻只有一个批量输出，冲突返回 OUTPUT_BUSY。主循环每次最多处理 64 个接收字节、提交一行或一帧，回复队列 8 槽；满时普通命令不执行并累计 TX_BACKLOG，`balance stop` 仍处理但回复可能丢失。串口断开不会自动停止本地平衡，输入已经丢失时也不能保证停止命令被收到。

## 事件与首次故障

64 条 RAM 环形事件记录时间、序号、等级、类型和数值；新记录覆盖最旧项，落后订阅输出 `gap=N`。等级只过滤输出。模式变化在实际发生时记录，受理请求记录 source=ui/console 和编号，两者不等价，日志时间也不是发送时间。

紧凑事件 a/b：boot 为串口号/控制周期，uart 为错误/丢字节累计值，tx_abort 的 a 为中止数，capture_ready 的 a 为样本数，input_rejected 的 a 为回复积压造成的未执行命令数（限频汇总）。

控制首次故障在清零力矩、重置 PID 之前捕获；驱动首次停机在状态修改前捕获。独立故障记录先到者保留，包含姿态、电流、回执、CAN 和实际参数。它是单个现场，不是自动触发的故障前后波形。

`fault show` 的 cause 是新原因，内部 mode/faults 可仍是触发前状态；驱动 motor_stop 记录可比应用 MOTOR_ERROR 更早。`status detail` 中驱动首次停机会随运行故障清除而复位，独立 `fault show` 只被 `fault forget` 或重启清除。日志、采集和故障均在 RAM，掉电不保留。

## 有限采集

依次发送 `capture control`，等待 `capture status` 为 ready，再 `capture fetch`。采满不自动导出，新采集覆盖旧冻结数据；采集/导出中不能重新开始。取消有限导出后可重导，重导要另存文件，不把残缺块和完整块拼接。

当前有限采集使用共享采样缓冲（512 条），CSV 头包括模式、控制周期/分频、时钟、参数、换算系数、配置限流和计时统计。格式为 `debug_v3`、`can_protocol=5`、25 列：

| 字段组 | 含义 |
| --- | --- |
| tick、ms、cycles、period_cycles、work_cycles | 序号、时间、DWT 周期和控制执行耗时 |
| imu_seq、imu_age_cycles、motor_age_ms、mode、faults、flags | 完整帧序号、新鲜度、状态与有效位 |
| roll_rad、rate_rad_s、wheel_rpm、torque_cmd_nm、roll_ref_rad、rate_ref_rad_s | rad、rad/s、rpm、N·m 及控制参考 |
| iq_cmd_ma、iq_ma、foc_status、ilimit_ma、tx_seq、ack_seq | 最近提交/反馈电流、状态、实际限流和回执 |
| vq_mv、vbus_mv | 限幅后的 q 轴电压指令、ADC 母线电压，mV |

flags 的 bit0～7 分别为 IMU 有效、电机有效、IMU 新鲜、电机新鲜、电机使能、电机故障、新 IMU 样本、本周期执行平衡。FOC status.bit6 为速度有效，bit7 为带电；状态字与采样 flags 不要混用。无效速度可为 NaN，无效年龄为 UINT32_MAX。v4 不再上报 Id。

姿态使用 rad/rad/s，短状态转换为 deg；同一行目标和反馈存在延迟，不能视为同步电流误差。long 模式没有抗混叠滤波。`work_cycles` 覆盖控制和电机调用，不含外围采样钩子；period、overrun 统计涵盖采集期间全部控制周期。DWT 在 170 MHz 约 25.3 s 回绕，差值按无符号计算。

## 连续采集

支持 `capture stream 100/250/500 csv/bin`，例如 `capture stream 500 bin`；不加格式等同 `csv`。只有连续采集新增二进制模式，有限采集仍为 CSV。bin 每帧 100 字节，包含 CRC32、传输序号和完整采样信息；二进制流期间命令回复也封装在帧中，输入命令仍为文本。协议、开始/结束边界、取消语义及电脑保存方式见 [二进制采集协议](DEBUG_BINARY.md)。下述文本结束标记适用于 CSV；bin 由 END 帧表示完成，电脑解码后产生兼容的 CSV 标记。

推荐通过 [电脑采集工具](../../tools/README.md) 保存至实验批次 raw/。100/250/500 Hz 分别每 5/2/1 个控制周期取样，控制仍为 500 Hz；共用 512 条缓冲，对应约 5.12/2.048/1.024 s 积压容量，不能与有限采集同时运行。

缓冲满时丢新样本并计 dropped，不覆盖待发数据、不等待串口。发走的样本在板上不再保留。MCU 串口 921600 不证明无线有效吞吐相同，先做短记录核对缺失；USART1 当前同为 921600；如自行降为 115200，则不适合完整数据的持续 500 Hz 输出，即使使用 bin。

`capture stop` 后 streaming → draining → done，继续保存直到 `# stream_end ...`、`# end` 和启动请求对应的 result=end。排空期间不能重启采集，结束后也不能 fetch 重导。`output cancel` 会丢弃未发样本，文件没有正常结束标记。电脑工具的 Ctrl+C/到时只停止采集，不停止自行车。

两种格式的流都占用批量输出槽位，status/perf/fault show/log show 会返回 OUTPUT_BUSY；capture status、perf reset 和控制请求仍可处理。日志/首次故障继续记录，订阅暂停。运行故障不会自动停止流，可保留停机后现场。

尾部 samples 为已接纳并提交发送的样本数，dropped 为 MCU 满缓冲丢样，ticks 为覆盖的控制周期数；DMA 提交不保证电脑收到。计数为 uint32，不用于跨越完整控制 tick 回绕的单次记录（当前约 99 天）。采集期间不要改参数。

## 离线数据质量

`analyze_debug.py` 对连续文件逐行统计，默认保留有效样本、跳过损坏行；有限 CSV v1/v2/v3 仍执行严格完整性检查。配置头/列头不可辨认仍报错。`--strict` 要求连续记录完整无损，旧 `--recover`/`--allow-partial` 保留兼容。

- usable：有效样本数；rejected_rows：跳过的损坏行数。
- unavailable_transmitted：板端已提交而文件中缺失或不可用的样本数；loss_percent 以板端提交数为分母。它与 rejected_rows 不能相加。
- 结束统计缺失、损坏或矛盾时，总缺失量为 unknown，但仍报告观察到的序号缺口；MCU dropped 单独统计。

原始文件不改动、不插值。CSV 无逐行 CRC，格式/时序检查不能发现所有看似合理的数字损坏，dropped=0 或 UART 无错误也不证明无线传输无损。电压统计只使用新鲜且带电的反馈。

## 性能统计与实现边界

`perf` 提供 UART/日志行和计时行；从初始化或最近 `perf reset` 累计。available 表示 DWT 可用，ticks 为已完成周期，period_min/max 为相邻 begin 间隔，span_max 为 begin 到 end 内完成采样的最长耗时，overruns 为 span 达到周期预算的次数。

`微秒 = cycles × 1000000 / clock_hz`。当前预算 340000 cycles。span 包含控制、电机、采样及这条路径的事件记录，不含 IRQ 入口、HAL 分发、尾部统计与中断退出，**不是整个 CPU 占用率**；overruns=0 不单独证明没有漏周期。故障快照只包含此前已完成周期的统计。

用相同固件分别测 STOP、稳定平衡、平衡+采集、串口负载；每组先 reset，结束后 perf，结合 UART/CAN 增量错误、数据年龄、故障和实际状态判断。连续流期间先 reset，正常收尾后再查询。不要用重复电机操作制造串口负载，也不要混入断点、单步或 Flash 擦写来评价正常时序。

`app_debug` 统一解析/输出，`app_capture` 管理采样缓冲、CSV/二进制编码、CRC 和计时，`driver_uart` 负责 DMA。文本格式化、二进制编码和 CRC 都在主循环；发送接受后才前进，失败重试同一行/帧。回复优先，持续输入可能延迟批量报告和日志。正常运行禁止用断点暂停控制器。


## 后轮完整诊断（2026-11-12）

新增 `rear trace start`、`rear trace status`、`rear trace fetch`。通过主控 CAN 操作后轮 4 ms / 512 点本地记录器，停车后主控串口导出。两端均需对应固件；具体步骤、字段、错误及校验见 [后轮 CAN 采集说明](../archive/engineering_notes/REAR_CAN_TRACE_20261112.md)。旧 `capture rear` 保持为 CAN 缓存的简略记录。


后轮后期卡顿改用 `rear trace roll`：持续保留最后512点，STOP/故障后冻结。见 [load18与滚动采集](../archive/engineering_notes/REAR_LOAD18_ROLL_20261112.md)。

## 后轮连续 CSV（2026-11-13）

主控新增 `capture rear stream`（默认 100 Hz）、`capture rear stream 100 [csv]`、
`capture rear stream 50 [csv]`。只需更新主控，读取现有 CAN 缓存，不增加 CAN 请求、
不启动电机、不修改速度目标或续期运行命令。`info` 中 `rear_stream=1` 表示支持。

主控串口保持 921600 8N1，打开终端的原始文本保存后发送：

```text
capture rear stream
```

随后使用原来的电机控制方式运行；采集可以在运行前或运行中开始。
`capture status` 查询 streaming、samples、queued、dropped。
需要停止电机时用原来的停机操作或 `rear stop`；需要结束记录时发送 `capture stop`，
继续保存直到 `# stream_end ...`、`# end`、启动请求对应的 `result=end`。
`capture stop` 只结束采集，不停止电机；电机停机/故障后仍继续记录，便于保留现场。
`output cancel` 立即取消输出并丢弃积压数据，没有正常结束标记。

头标识为 `# rear_stream_v1`，数据列为：

```text
tick,ms,target_rpm,rpm,iq_ma,vq_mv,vbus_mv,limit_ma,feedback_age_ms,flags,foc_status,tx_seq,ack_seq
```

- tick 是主控控制周期序号，ms 是主控时间；100 Hz 相邻 tick 差 5，50 Hz 差 10。
- target_rpm 是最后下发速度，rpm 是反馈速度，均使用原始 FOC 轴方向。
- iq_ma 是反馈 Iq；vq_mv 是限幅后 q 轴电压指令；vbus_mv 是母线电压。
- limit_ma 是配置电流上限，不是限流触发标记。
- feedback_age_ms 是 CAN 缓存年龄，无效为 UINT32_MAX；flags 的电机位为
  bit1 有效、bit3 新鲜、bit4 使能、bit5 故障，其余位沿用平衡采样定义。
- foc_status 是原始 FOC 状态字；tx_seq/ack_seq 是下发/应用的控制指令序号，
  不是 CAN 反馈帧序号。速度有效查看 foc_status.bit6。

CAN 正常反馈约 50 Hz，100 Hz 记录可能重复同一反馈；各 CAN 反馈报文也不保证同时更新。
本格式没有后轮内部 PI 积分项、Iq 指令/参考值、Id 或原始编码器角度。
复用 512 条环形缓冲和 UART DMA，缓冲满丢新样本并累计 dropped，不阻塞控制；
stream_end 的 samples 表示提交发送数，不保证电脑无丢失。CSV 无逐行 CRC。
同一时间只能运行一种 capture，不能同时独立记录动量轮流。

原 `capture rear` 有限采集保持可用。后轮连续输出本次只支持 CSV；
现有 `record_debug.py` 和平衡数据分析器不识别后轮格式，使用串口终端保存原始文本。


## Rear load22 trace extension (2026-11-13)

`rear trace fetch` detects the optional rear diagnostics. Schema 2 appends
`filtered_rpm_x10,p_ma` to the original 11 columns: filtered speed in 0.1 rpm,
and the proportional term before current/slew limiting in mA. Schema 1 keeps
the legacy fields. `capture rear stream` is unchanged. Main `info` reports
`rear_trace_fields=2`. See [load22 notes](../archive/engineering_notes/REAR_LOAD22_20261113.md).

## 后轮主页启停与转速设置（2026-11-13）

- 主页面上键：按保存的目标转速启动后轮，持续运行；已运行时应用该目标并切为持续模式。
- 主页面下键：停止后轮；独立运行回到 STOP，平衡运行时保留飞轮平衡。
- 中键的原有平衡启停逻辑保留。上/下键会取消尚未执行的中键长按启动候选。
- 设置路径：主页左键 → EXPERIMENT → REAR MOTOR → RPM。
- RPM 选中后按中键进入编辑，上/下调整，左/右切换 0.1 / 1 / 10 rpm 步长，中键确认生效，再左键返回。
- 默认目标 20 rpm，允许负转速；与串口成功受理的速度目标共享。停止后保留，重启恢复默认，不写 Flash。
- 运行中确认转速立即更新本地速度目标；若当前是定时运行，编辑不续期。仅编辑未确认不影响电机。
- 主页 SET RPM 显示运行目标，停止时显示保存目标；REAR 状态显示 READY / START / RUN / STOP / FAULT / NO LINK 等。
- 未校准时上键显示 RUN REAR INIT，不会自动执行校准。
- 主控 info 增加 rear_continuous=1 rear_ui=1；rear speed 查询 continuous=1 表示本地持续运行，set_rpm 是保存目标。

仅更新主控，后轮继续使用 load23。构建文件：build/rear_ui_continuous_20261113/NuistDynamics.hex。
