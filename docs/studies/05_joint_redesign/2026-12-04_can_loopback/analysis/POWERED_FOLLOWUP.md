# 接通电机电源后的 CAN 复查

2026-12-04。用户确认两块驱动板均接入 CAN。本轮只通过 COM11 查询 status detail、fault show、rear status、rear diag；未清故障、未启动电机、未烧录或更改参数。

## 已确认的结果

1. 上一次主板内部回环 256/256 通过。此前未接电机供电时的无 ACK，不能直接作为接电后的故障原因。
2. 接电后曾收到有效飞轮反馈：主控时间 902 ms 已收到首帧有效反馈，电压 25139 mV，当时 ECR=0、PSR=0x708。驱动板已报告 fault_code=14。当前 FOC 源码定义 14 为 ESTOP，15 才是 CAN 故障；14 的触发来源尚未确定。
3. 随后通信再次中断：主控时间 162856 ms 时，rx_valid=7766，反馈年龄 6443 ms，PSR=0x7E7、ECR=0xF8，Bus-Off，TEC=248、REC=0。168876 ms 时接收计数不变，反馈年龄 12463 ms，tx_fail 从 346 增至 671，即 6.020 秒增加 325 次发送失败。
4. 最新复查主控时间 410213 ms：rx_valid 仍为 7766，反馈年龄 253800 ms，tx_fail=13685，仍 Bus-Off。由时间减反馈年龄推得最后有效反馈约在主控运行 156.413 秒。此后的电压 25154 mV、故障码 14 是缓存值，不能用于证明此刻驱动板仍在供电或实时报告同一故障。
5. 后轮始终 link=UNSEEN、有效反馈计数 0。这表示主控没有识别到有效后轮反馈，不能直接等同于总线上没有任何后轮报文。
6. 主控 requested=0、torque_nm=0，飞轮控制报文发送计数 tx_control=0。累计发送失败主要发生在停止处理期间；Bus-Off 后重试失败本身不能证明物理错误持续产生。需要恢复总线后才能观察新错误。

## 本地代码核对

- 主控和当前 FOC 源码均按 170 MHz PCLK1 / 2 / 5 / (1+13+3) 配置，即 1 Mbit/s。
- FOC 本地 flywheel 构建选择 MOTOR_REAR=0，rear 构建选择 MOTOR_PROFILE=rear；CMake 为后者设置 MOTOR_REAR=1。
- 预期反馈 ID：飞轮 0x281/0x282/0x283，后轮 0x291/0x292/0x293；协议版本 5。
- 本地构建配置不等于实际板上固件身份。两个板误烧同一节点固件、接线/终端/供电问题、速率或实际固件不一致仍需区分，现有证据不能给出可信的原因概率。

## 下一步：单节点隔离

先断电，只保留主板与飞轮驱动板的 CAN 连接，保留公共地及正确的两端终端电阻；再给主板与飞轮驱动板重新上电，保持停止，不执行 INIT/ARM。复查接收计数、TEC/REC、Bus-Off 和故障快照。此操作用于区分飞轮单节点链路是否正常，不是认定后轮板损坏。

若单飞轮正常，再单后轮；若两者单独正常、合接失败，重点核对实际节点身份、终端数量与支线。若单飞轮仍异常，优先检查该链路收发器、供电、CANH/L、公共地与实际固件速率。单节点测试时终端电阻随接线改变，需确保总线两端仍各 120 Ω；整条断电总线测得通常约 60 Ω。

证据：status.log（已被接电后的第一次查询覆盖）、powered_followup.log、powered_recheck.log。原未接电查询结果见 REPORT.md；本报告补充并更新其外部总线结论。

## 后续：用户完成单飞轮隔离测试

用户报告断开后轮 CAN 后单飞轮正常，接回后轮仍无法连接后轮。

- rear_reconnected_224654.log：主控运行 82539 ms，STOP、faults=0；飞轮反馈年龄 16 ms、rx_valid=4098、fault_code=0、vbus=25037 mV、tx_fail=0、ECR=0、PSR=0x708。累计 errors=10，不能据当前 ECR=0 声称此前从无错误。后轮仍 UNSEEN、rx=0。
- rear_reconnected_followup.log：运行时间反而为 56273 ms，表明两次读取间发生重启，不能作同一轮计数差分。飞轮反馈年龄仍 16 ms，但已 fault_code=14，ECR=0x4C（TEC=76，REC=0），PSR=0x708（非 Bus-Off）；首次停止记录为 17351 ms 的 CAN_ERROR，且出现 INIT 请求记录、50000 mA 配置。诊断脚本未发送任何初始化、清故障或配置命令；重启与操作来源待用户确认。
- 当前反馈解码器要求先收到协议版本 5 的 operation 帧，且 fast 帧到达时该 operation 帧年龄小于 100 ms。因此 UNSEEN/rx=0 不能排除版本不匹配或只有部分帧抵达。
- 飞轮在线时可以为后轮目标 ID 报文提供物理 ACK，主控 tx_fail=0 不能证明后轮在线。

下一步改为只接主板＋后轮（断电接线，正确终端和公共地，重新上电后保持停止），读取主控状态；优先使用刚才已验证能连接飞轮的 CAN 支路接后轮。若后轮仍无反馈，可连接后轮调试串口，仅查询 STATUS 核实实际 rear/flywheel 身份、母线电压与运行状态。电脑当前只枚举到主板物理串口 COM11，无法直接读取后轮本地状态。

用户随后确认期间确实重启过，目前两板同时接入且飞轮也报错。结合单飞轮正常，可把重点收敛到后轮接入后引入的链路、终端、节点身份或通信行为问题；尚不足以认定后轮硬件损坏。两节点使用公共 CAN 外设，主控 CAN 错误处理可同时标记两节点，故飞轮报错不代表飞轮本身损坏。

## 双下载器检查

识别到主板 A9078F062FE8 / COM11、新增后轮下载器 BF448F064476 / COM16。所有 OpenOCD 命令显式指定 adapter serial，未混用下载器。

- 主板 SWD 正常：DPIDR=0x2ba01477，DBGMCU_ID=0x20036469，读取时目标未暂停、未复位。
- 后轮下载器 USB 正常，但 SWD 在 1000 kHz、100 kHz 均报 `Error connecting DP: cannot read IDR`，未进入寄存器读取及 Flash 导出步骤。不能据此判断后轮固件身份或 CAN 寄存器。
- 后轮探针日志初始 nRESET=0，主板为 1。该值来自探针引脚状态，并非万用表测得后轮 MCU NRST 电压，需确认实际接线后解释。
- COM16 921600 baud 发出只读 STATUS、TRIP（逐字节间隔 3 ms），均无回复。若下载器 UART 引脚未接，COM16 无回复属预期，不能单独证明 MCU 没运行。
- 同时主板 559650 ms 时飞轮 rx_valid=29957、反馈年龄 19 ms，ECR=0；累计错误 62，后轮 rx=0。故此时通信并未整体 Bus-Off，但运行以来发生过多次错误。

本轮未烧录、未清故障、未复位/暂停任何 MCU，未发送运动或初始化命令。需要先确认后轮 SWDIO/SWCLK/GND、逻辑电源、NRST 电平和下载器实际接线。证据：rear_inspect.log、rear_inspect_100khz.log、rear_uart_status.log、host_probe_identity.log、dual_probe_host.log。

### 仅连接后轮下载器后复查

USB 枚举确认仅剩 BF448F064476 / COM16。1000 kHz 与 100 kHz 再次均在读取 SWD DPIDR 时失败，`cannot read IDR`，探针仍报告 nRESET=0。排除了本次选错主板下载器或两个下载器同时连接导致选择混淆；不能排除下载器/线材、后轮板供电/复位或 SWD 接口问题。没有读到 MCU、没有进入 Flash 导出，也未烧录或复位。证据：rear_only_inspect.log、rear_only_100khz.log。

### 同一下载器改接飞轮后

用户报告单独连接飞轮。USB 仍仅枚举 BF448F064476 / COM16；1000 kHz、100 kHz 均同样 `cannot read IDR`，探针 nRESET=0。COM16 只读 STATUS 查询 3 秒收到 0 字节（UART 接线未核实）。证据：flywheel_probe_identity.log、flywheel_probe_100khz.log、flywheel_uart_status.log。

此对照说明 SWD 连接失败并非只在后轮出现，不能用此前后轮 SWD 失败认定后轮 MCU 损坏。优先交叉验证该下载器、线缆、引脚和目标板供电条件。此前 A9078F062FE8 可读取主板，BF448F064476 尚未成功读到任一目标。本轮没有主板 COM11，未取得新的主板 CAN 状态，也没有读到飞轮 CAN 寄存器。未复位、烧录或启动电机。
