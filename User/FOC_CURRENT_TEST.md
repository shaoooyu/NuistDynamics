# MCU → FOC 经典 CAN 测试（motion-v22d）

依据 2026-10-25 的 `MAIN_CONTROLLER_CAN_INTERFACE.md` 和 `motion-v22d-settle-init` 源码。主控与 FOC 全部通过 **经典 CAN、1 Mbps、29 位扩展数据帧**通信，FD/BRS 关闭。独立测试不依赖 IMU、平衡控制或 FOC 串口。

当前主控已扩展为分段力矩标定采集，档位、CSV 和分析步骤见 [FOC_TORQUE_CALIBRATION.md](FOC_TORQUE_CALIBRATION.md)。以下保留 CAN 握手、初始化和故障诊断说明。

## 固件与编译

```powershell
cmake --preset FocCanV2
cmake --build --preset FocCanV2
```

预设名沿用 FocCanV2，V2 指应用协议版本；当前输出为经典 CAN 测试固件。使用 ARM GCC 和 MinGW Make，自动生成 `build/FocCanV2/NuistDynamics.elf` 和 `.hex`。烧录到**主控板**；FOC 板应烧录同学提供的 `motion-v22d-settle-init`。

预设会定义 `APP_FOC_CURRENT_TEST=1`。目前 `User/config.h` 也已手动设为 1，所以普通 Debug 构建同样进入测试模式；恢复正常应用时需将该宏设回 0 并关闭 CMake 测试选项。

当前 `MOTOR_RUN_ILIMIT_MA=4000`，默认档位 1：**0 A/300 ms → +3 A/500 ms → 0 A/2000 ms → STOP → CSV**。`1..6` 只选择档位，另发 `g` 才运行；实际参数见 `FOC profile=...`。原 +2 A/3 秒单脉冲是历史测试版本。

CAN 外设初始化直接使用 CubeMX 生成的 `MX_FDCAN1_Init()`：PCLK1 170 MHz、ClockDivider /2、经典 CAN、NominalPrescaler=5、TimeSeg1=13、TimeSeg2=3、SJW=3、关闭自动重发、标准过滤器 0 个、扩展过滤器 1 个。测试代码不再修改 `hfdcan1.Init` 或重复调用 `HAL_FDCAN_Init()`，只配置 `0x281..0x283` 的实际过滤规则、接收/错误通知并启动 CAN。以后修改外设参数请在 CubeMX 中操作后重新生成。

## 接线与操作

1. 断电连接 CANH→CANH、CANL→CANL、参考地，总线两端各一个 120 Ω 终端。使用板上 CAN 收发器接口，不把 MCU 的 PA11/PA12 直接当 CANH/CANL。先只连接一块 FOC，当前协议没有节点寻址。
2. 打开主控 USART3 调试串口，115200、8N1，文本发送，关闭自动重复。当前 `APP_DEBUG_UART=3`，不是 USART1 的 DAPLink 通道。串口只触发和显示结果，发往 FOC 的报文全部走 CAN。
3. 上电或复位主控前，先固定电机机壳/支架并给转轴留出校准运动空间；无需串口触发就会自动校准，可能使用 8 A。FOC 准备好后复位主控，启动提示包含 `FOC calibration CAN 1M EXT v2: boot=auto-init`。主控自动执行 QUERY → INIT，校准通常约 15 秒；成功显示 `state=idle reason=init_ok sent=0`、`phase=0`、`limit=4000`、`fault=0`，输出已关闭。空闲反馈约 20 ms 一组，`age` 不必始终为 1~2。
4. 等待 `init_ok`、机械接近静止后发送小写 `g`。主控 QUERY 确认对齐仍有效且输出已停止后直接 ARM；新 ARM 确认必须带有效转速且绝对值不超过 5 rpm，才开始每 2 ms 发送分段电流目标，到期 STOP。若 FOC 重启或 CLEAR 导致对齐失效，`g` 仍保留 INIT → ARM 的恢复流程，因此此时会再次校准。
5. 观察 `reason=running`、`seq` 推进和 `iq`。正常结束应为 `state=done reason=completed stop_tx=1 stop_ok=1`。`stop_tx` 是总线 ACK，`stop_ok` 是收到新完整反馈确认 armed/RUN/功率输出关闭、初始化阶段为 0；两者都不代表飞轮机械上立即静止。
6. 正常 STOP 后等待 CSV 的 `# foc_cal_end`，保存数据，并等飞轮接近静止，再重新发送 `g`。若对齐仍有效则只 ARM，不重复 INIT。不要每次 STOP 后发送 CLEAR，它会使对齐失效。

测试模式不启动屏幕和 IMU。切勿在同一总线上用另一个控制器或 USB-CAN 工具同时发运行指令。

## 初始化和之前的故障 10

故障 10 已在源码确认是 `FOC_FAULT_ALIGNMENT`，即电角度/相序校准失败。新版在初始保持及每一步最多增加四个 200 ms 稳定观察窗口，保留原稳定性门限；随板记录中的完整 INIT 约 14.5~14.9 秒。主控等待上限仍为 32 秒，不会自动重试失败的 INIT。

**INIT 可能使用 8 A 校准电流和 15 A 采样保护。4 A 运行限流不会限制校准电流。** 固定机壳/支架，但不能锁死需要运动的转轴。初始化期间即使 armed=0、RUN=0，也可能仍有校准功率输出。

初始化时约 20 ms 有一组心跳；超过 100 ms 没有新的完整反馈，主控请求急停。运行时要求 50 ms 内控制接受序号持续推进。只有完成三帧校验的快照才刷新反馈时间。

## 输入命令

| 输入 | 动作 |
|---|---|
| `i` | 手动重新准备：QUERY → INIT → 保持 idle；不 ARM、不发送运行电流目标 |
| `1..6` | 选择电流/时长/方向，不启动；与 `g` 分开发送 |
| `g` | QUERY → 必要时 INIT → ARM → 零电流/激励/零电流 → STOP → CSV |
| `d` | 空闲时重新导出上一轮 CSV，不启动电机 |
| `s` | 普通 STOP，取消初始化或运行；等待输出关闭反馈 |
| `!` | 锁存急停 ESTOP，保留已有更早故障 |
| `c` | QUERY 新序号后显式 CLEAR；成功后保持 idle，不自动启动 |
| `?` | 输出当前状态 |

每次主控启动自动准备一次，无需发送 `i`。启动流程和手动 `i` 都执行 QUERY → INIT，确认校准完成、输出关闭且运行限流已应用后显示 `state=idle reason=init_ok sent=0`；已校准的 FOC 可复用有效校准，仍通过 INIT 应用本次运行限流。这两个流程都不会 ARM 或开始标定试验，需完成后另发 `g` 才运行。初始化失败不会自动重试。INIT 校准本身仍可能输出 8 A，并非无功率操作。

初始化在 TIM7 状态机中异步推进，`app_foc_test_init()` 返回 true 只表示 CAN 启动成功，不表示校准已完成；以 `init_ok` 为完成标志。本次仅接入独立测试模式，正常主程序的外设初始化和 control 流程后续再接入。

忙碌及 CSV 导出期间的配置、选档、启动命令不排队，不会把单独初始化升级为电流测试。同一接收批次内 STOP/ESTOP 优先，其次 `c`、`i`、选档，最后 `g`。选档与 `g` 同批到达时仅选档；测试中重复 `g` 不延长时间。故障恢复前保存日志、处理原因，再 `c`；确认 `clear_ok` 后重新 `i` 或 `g`。CAN 或主控串口错误在主控锁存后，需要排查并复位主控；终态仍可通过 `d` 重导已冻结数据。

## 报文和诊断

- 发送：`0x202` 配置 8 字节，`0x201` 电流 8 字节，`0x081/0x080` 停止/急停 DLC=0，全部经典扩展数据帧。
- 接收：`0x281/0x282/0x283`，各 8 字节。每帧首字节为标签，后 7/7/6 字节拼成 20 字节反馈；第三帧末字节必须为 0，完整 byte17 必须为 2。
- 允许分片乱序和相同内容重复；不同标签不混拼，冲突/超时组丢弃，10 ms 内必须收齐。缓存有界并按标签前进淘汰旧组，避免标签回绕时混入旧数据。
- `rx` 是**完整快照数**；`age` 是最后完整快照的年龄，单位 ms。
- `setup=操作码/结果/序号`。INIT=1、ARM=2、CLEAR=3；结果 1/2 为等待/忙，3 成功，4/5/6 为拒绝/失败/取消。
- `phase`：0 空闲、1 ADC/自检、2 相序/电角校准、3 输出关闭后的收尾。
- `iq/id` 单位 mA；`rpm_x10` 是带符号机械转速乘 10。flags.bit6=0 时转速无效；bit7=0 时电流可能为最后带电帧缓存。
- `fault` 已直接输出十进制故障码：10 校准，11 时序，13 目标超时，14 急停，15 CAN。故障 10 的细分原因仍需从 FOC 的只读 `PHASECAL / FOC / TRIP` 诊断读取，CAN 不包含这些字段。CLEAR 会清除 TRIP，先记录后清除。
- `query_timeout`：没有合法完整反馈，检查固件、接线和帧格式。
- `setup_feedback_timeout`：配置阶段完整心跳丢失；`setup_timeout`：配置操作未在截止时间内完成。
- `stop_feedback_timeout`：STOP/ESTOP 已获总线 ACK，但未收到输出关闭确认，不能当作测试成功。
- CAN 错误额外输出 `FOC can_first ... action=wait_arm/estop`。`estop` 冻结首次致停错误的状态和寄存器，后续急停或重复中断不会覆盖它；串口忙时延后重试输出。
- `can_first` 的 `state`：0 idle、1 active、2 stopping、3 done、4 failed、5 query、6 init、7 arm、8 clear。`irq/hal` 分别是 HAL 中断标志和错误码；`psr/ecr` 是原始寄存器。`lec/dlec` 是协议错误类型（3=ACK、1=填充、2=格式、4/5=位错误、6=CRC、7=无新变化），`tec/rec` 是发送/接收错误计数，`ep/bo` 是错误被动/总线关闭状态。诊断应保留这一行及其前后的普通状态行，不能只凭最终 `fault=14` 判断原始原因。

新版 FOC 还保留旧的标准 ID CAN FD 接口；本独立测试采用其已做实板验证的经典扩展接口，不要把 FD 帧混入有经典 CAN 设备的总线。

## ARM 阶段的 CAN 重置兼容

G431 v22d 在 ARM 内停止、复位并重新初始化 CAN 外设。2026-10-26 主控日志记录到 ARM 阶段的单次接收填充错误：`hal=0x00200000 lec=1 tec=0 rec=1 ep=0 bo=0`，随后 FOC 返回 ARM 成功。这个时序与外设重置相关，但尚未用总线波形排除线路干扰。

主控仅在 ARM 已发出后的 20 ms 内，为每次 ARM 保留一次兼容处理：错误必须仅为仲裁阶段协议错误，LEC=填充错误，TEC=0、REC≤1，且没有其他中断错误标志、错误被动或 bus-off。此时打印 `action=wait_arm`，清除已处理的 HAL 协议错误位、丢弃未完成的反馈分片，并等待错误之后的新完整反馈确认同一序号 ARM 成功。此前已收到的 ARM 结果不能用来启动电流。

这不会重发 ARM、延长初始化/心跳期限或直接启动输出。再次发生错误、超出窗口、没有新 ARM 确认、FIFO 丢帧、其他错误以及电流运行阶段的 CAN 错误仍走停止/急停。兼容处理之后出现致停错误时，会另行保存并输出 `action=estop` 的诊断。

实测记录：2026-10-26 用户已确认 +2 A、3 秒测试及上电自动初始化通过，随后完成 3～4 A 六档分段标定，并将正负 4 A/1 秒各重复至三次。完整采集与停止确认通过，初始 Kt≈0.032 N·m/A；方法、惯量边界及参数应用见 [力矩标定说明](FOC_TORQUE_CALIBRATION.md)。这些结果不代表正常整车平衡流程已经验收。


## 代码维护

`app_foc_test.c` 保留为独立测试模块，职责如下：

| 入口或内部函数 | 职责 |
|---|---|
| `app_foc_test_init()` | 启动 CAN，安排一次上电初始化 |
| `app_foc_test_tick()` | TIM7 调度：消费请求、检查发送结果、推进配置/电流/停止 |
| `service_setup()` | 配置超时和发送；QUERY 与配置结果分别交给两个反馈处理函数 |
| `service_pulse()` | 分段电流目标、接受序号进度和运行超时 |
| `capture_feedback()` | 每组完整反馈采集、按接受序号标记阶段、锁存转速异常 |
| `export_capture()` | 停止流程结束后导出不可变 CSV，UART 忙则重试当前行 |
| `service_stop()` | 取消未发完的报文、STOP/ESTOP 发送与反馈确认 |
| `app_foc_test_rx()` / `app_foc_test_error()` | 完整反馈发布、错误记录及 ARM 重置兼容 |
| `app_foc_test_process()` | 主循环接收命令，按启动提示、CAN 诊断、普通状态的顺序输出 |

操作意图 `OP_INIT_ONLY / OP_PULSE / OP_CLEAR` 与当前握手状态分开，只有一个待处理请求。主循环不直接发送 CAN；反馈和请求通过短临界区交给 TIM7。超时、重试和打印周期集中定义在文件顶部。状态编号、串口命令、日志字段和电流参数保持原有约定。

本地主机回归 `tests/test_app_foc_test.c` 按上电准备、电流及传输、配置及停止反馈、CAN 错误恢复、手动初始化五组组织；`tests/test_foc_can_feedback.c` 单独验证三帧反馈组包。测试目录沿用仓库现有的忽略规则。
