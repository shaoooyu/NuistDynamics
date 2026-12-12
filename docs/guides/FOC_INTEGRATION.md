主控和配套飞轮、后轮 FOC 使用 **1 Mbit/s 经典 CAN 标准帧（协议 v5，开启自动重发）**。先同时核对主控和两个轮端的协议版本及编译 preset（后轮须使用 CAN 协议构建，不可与 `REAR_UART` 预设混配），再联调。帧 ID、控制帧会话号与反馈字段见 [主控协议定义](../../User/wheel_can.h) 和 [反馈解析](../../User/foc_can_feedback.h)。下文标为 v4 的内容仅作历史固件对照。

# 正常应用的 FOC 接入与联调

## 现行 CAN v5 标准帧速查

飞轮（node 0）帧 ID 如下；后轮（node 1）在对应 ID 上加 `0x10`（全局广播急停 `0x080` 不偏移）。除 STOP 家族为 0 字节外均为 8 字节小端数据帧：

| 飞轮 ID（后轮 +0x10） | 方向 | 用途与关键字段 |
| --- | --- | --- |
| `0x080` / `0x081` / `0x082` | G474 → G431 | 广播急停 / 节点普通 `STOP`（保留校准）/ 节点 `ESTOP`（锁存 fault 14） |
| `0x202` | G474 → G431 | `SETUP`：op（`0` QUERY / `1` INIT / `2` ARM / `3` CLEAR / `4` ARM_SPEED）、版本 5、setup 序号、限流 mA |
| `0x203` | G474 → G431 | 电流命令：`Iq`（`i16 × 2 mA`，±50 A）、斜率（`u16 × 10 mA/s`）、会话号、控制序号 |
| `0x204` | G474 → G431 | 速度命令（后轮 `0x214`）：转速（`i16 × 0.1 rpm`）、斜率须为 0、会话号、控制序号 |
| `0x281` | G431 → G474 | `FAST` 反馈：`Iq`、`rpm×10`（含低 16 位与高 3 位符号扩展）、已应用控制序号、13 位状态/故障码 |
| `0x282` / `0x283` | G431 → G474 | `OPERATION`（协议版本/op/结果/阶段/setup 序号/限流）与 `ELECTRICAL`（`Vq mV`/`Vbus mV`/`uptime`） |

> **ACK 语义差异**：电流模式 ACK 对应已通电路径成功提交 CCR（仍早于 PWM 底点生效）；速度模式 ACK 对应驱动端速度环产出目标电流，主控另行核验 `POWERED` 状态。

## 已知安全与硬件验收边界（跨板审查要点）

1. **电流与热能力未实机认证**：主控运行限流 50 A（名义 1.6 N·m）是源码上限，不等价于整机/驱动连续热额定值。
2. **后轮低速堵转保护盲区**：配套 FOC 速度守护（`speed_guard.c`）在目标与斜坡参考较小值低于 30 rpm 时会清空堵转计时；若串口开启持续低速（如 `rear speed 20`）且后轮被机械卡滞，需操作员人工监护或主动停机，避免持续大电流发热。
3. **飞轮主动制动回馈能量**：3000 rpm 裸轮储能约 412 J，主控制动未按母线电压调度，而 FOC RUN 预设在母线超过 28 V 时直接关断功率桥；满电/BMS 拒收工况下需先验证吸能路径。
4. **双端软件保护与硬件断路**：主控 4000 rpm 截止与 FOC 本地 4000 rpm 关断均为软件判据且共用编码器，且驱动端 TIM1 硬件 Break 默认禁用（依赖软件关 MOE/PB6），带能试验须配置独立物理断电与机械防护。

## 单电机飞轮速度台架测试（历史记录，2026-11-12）

机械上装飞轮、逻辑上使用后轮接口：只连接一块 CAN 地址 1、母线分压 21:1 的 FOC，主控使用 REAR INIT / `rear init` 和 `rear speed`，不启动平衡。本次主控允许地址 0 从未在线的单节点测试：STOP 状态不再将未发现飞轮节点的查询超时升级为整机故障。驱动仍保留该节点的超时诊断；一旦收到过飞轮反馈，其故障仍按原逻辑处理。飞轮 INIT、平衡启动仍要求飞轮有新鲜的停止反馈，未放宽。

烧录对应节点 1 的 FOC 固件与主控 `build/Debug/NuistDynamics.hex` 后两板重新上电，以清除上次地址 0 会话及故障状态。屏幕 `MENU → EXPERIMENT → REAR MOTOR → INIT`；也可发送 `rear init`。等 `rear status` 显示 `prepared=1 stopped=1 fault=0`，再发送 `rear speed 30 3000`，结束后自动停止；手动停止使用 `rear stop`。用 `rear status`、`rear speed`、`rear diag` 看实际转速、目标及诊断。此时 `motor init` / FOC INIT 对应未连接的地址 0，不用于这次测试。

主控集成回归覆盖地址 0 超时后保持 STOP、无 IMU 的后轮 INIT/速度运行、手动停止与再次启动、后轮掉线停止、禁止缺席飞轮进入平衡，以及已观察到的飞轮故障仍阻止后轮启动。未进行实机验证。

适用于 `APP_FOC_CURRENT_TEST=0`。本页统一维护当前配置、协议和上板流程。独立台架模式见 [FOC 测试与标定](FOC_CALIBRATION.md)，串口命令见 [调试协议](DEBUG_PROTOCOL.md)。

## 当前源码配置

以下按当前的 [config.h](../../User/config.h)、[driver_motor.c](../../User/driver_motor.c)、[foc_can_feedback.h](../../User/foc_can_feedback.h) 核对。编译覆盖和 Flash 参数可能改变实际运行设置，连接后用 `info`、`status detail`、菜单及 CSV 参数头确认。

| 项目 | 源码值 | 含义 |
| --- | --- | --- |
| 应用模式 | `APP_FOC_CURRENT_TEST=0` | 带菜单的正常应用 |
| 控制周期 | 2 ms / 500 Hz | TIM7 调度 |
| 正常运行限流 | `MOTOR_RUN_ILIMIT_MA=50000` | 50 A 目标限流配置，不是实测额定能力 |
| 电流换算 | 31250 mA/N·m | 初始 Kt≈0.032 N·m/A，来自旧飞轮低速标定 |
| 软件力矩上限 | 1.6 N·m | 限流除以换算系数；用户限幅可更低 |
| 电流斜坡 | 0 | 直接更新参考，仍受 FOC 电流环及物理约束 |
| 入场倾角 / 轮速 | 绝对偏差 <5° / 绝对轮速 <100 rpm | 相对标定直立点检查倾角 |
| 运行倾倒 / 超速停机 | 15° / 当前默认 3000 rpm | 飞轮硬上限见 `WHEEL_TRIP_SPEED_RPM`，不是机械额定值 |
| IMU / 电机反馈 / ACK 超时 | 20 / 50 / 20 ms | ACK 必须有效且持续推进 |
| ARMING / 首目标通电 / 停止确认 | 2 s / 50 ms / 200 ms | 初始零电流等待与输出关闭确认 |
| 独立标定限流 / 转速 | 4 A / 300 rpm | 与正常应用分开 |

主控请求 50 A 不证明对端接受 50 A，也不证明其采样跳闸、热能力和电源匹配。对端限流校验、实际反馈和保护配置需一起核对；INIT 校准电流由 FOC 管理，不能用运行限流推断。历史配套版本曾使用 8 A 校准，该数值不替代当前 FOC 固件核验。

## 历史 CAN v4 双节点接入（2026-11-10）

**历史节点固件说明（2026-11-10）**：当时后轮 FOC 固件（`codex_foc_speed_31x_node1`）增加了本地速度闭环的 CAN 入口，并保留节点 1 实装分压 31:1（飞轮节点 0 为 21:1）。ADC 脚 0.74 V 对应约 22.94 V，换回原设计分压电阻时须同步恢复软件分压比例。

经典 CAN、1 Mbps、29 位扩展数据帧，FD/BRS 关闭，多字节字段小端。节点 0 控制飞轮，节点 1 控制后轮；后轮运行限流跟随飞轮，默认 50 A、力矩 ±1.6 N·m、速度保护 2000 rpm。两块 FOC 必须分别烧录 node 0 和 node 1 构建。断电连接 CANH/CANL、参考地和总线两端终端电阻，使用收发器接口，不将 MCU 引脚直接当 CANH/CANL。

| 用途 | 飞轮 node 0 | 后轮 node 1 |
|---|---:|---:|
| 力矩/Iq 命令 | `0x203` | `0x213` |
| QUERY / INIT / ARM / CLEAR | `0x202` | `0x212` |
| 反馈分片 | `0x281..0x283` | `0x291..0x293` |
| 普通 STOP | `0x081` | `0x091` |
| 节点急停 | `0x082` | `0x092` |
| 广播急停 | `0x080` | `0x080` |

两块 FOC 保留协议 v4 原有负载格式，通过 CAN ID 区分节点；本次增加 ARM_SPEED 和 `0x214` 速度帧。后轮速度 PI 在 FOC 内部 2 kHz 执行，主控只发目标 rpm；飞轮继续使用电流帧。飞轮目标周期 2 ms（500 Hz），后轮目标周期 20 ms（50 Hz）；每节点最多一个待确认 TX 请求，独立跟踪硬件槽位，提交新帧前回收已完成请求。普通仲裁争用不当作发送故障，停止和配置请求不受后轮目标周期限制。

FOC 的经典 CAN 反馈跟随命令返回，并有 20 ms 心跳，因此降低后轮命令频率也会降低正常后轮反馈频率。FOC 的 100 ms 命令看门狗保持有效。后轮主控 ACK 超时 60 ms、完整反馈有效期 80 ms、首次运行确认超时 100 ms；飞轮原有超时保持不变。

FOC 正常 ARM 和 ARM_SPEED 都只清理旧接收命令、建立新会话并保留 CAN 在线，避免另一节点运行时受到重置扰动；故障后的外设恢复仍保留。该段记录的烧录产物为上方 v4 后轮构建。FOC Cortex-M4 模拟回归覆盖正常 ARM 不停止/重建 CAN、旧目标丢弃及排队急停优先。

## 历史 v4 后轮速度闭环（2026-11-10）

支持只连接飞轮 FOC：本次主控上电后从未收到后轮完整反馈、也未请求后轮操作时，后轮缺席不阻止飞轮 INIT 或平衡启动。一旦观察到后轮反馈，或请求过后轮操作，启动前仍要求其停止确认，断线不能作为输出已关闭的证明。修正前的双节点主控可能在仅接飞轮时显示 MOTOR BUSY，此问题只需更新主控固件。

`rear speed` 通过 `driver_motor_set_speed()` 请求 ARM_SPEED 并发送转速目标；FOC 调用现有 `FOC_MotionStep()`。按用户要求完全使用 `foc_control.h` 的默认参数，无主控增益/斜坡覆盖。主控速度 PI 模块、参数及其历史离线回归已删除；主控仅管理速度会话、转速目标和启停保护，状态接口不再提供未上报的内部斜坡转速或计算力矩占位字段。目标与反馈均为电机轴 rpm，尚未换算轮胎线速度或减速比。`MOTOR_REAR_SIGN` 同时映射命令和反馈方向。

| 参数 | 当前默认值 |
|---|---:|
| 速度环 / 电流环 | FOC 本地 2 kHz / 20 kHz |
| Kp | 0.30 A/rpm（FOC 默认） |
| Ki | 0.40 A/(rpm·s)（FOC 默认） |
| 目标转速范围 | 绝对值小于 2000 rpm（不接受保护触发点） |
| 目标加减速斜坡 | 10 rpm/s（FOC 默认） |
| 速度 PI 输出 Iq 斜坡 | 增幅 5 A/s、回落 30 A/s；换向先回零（FOC 默认） |
| 运行限流 / 力矩 | 50 A / ±1.6 N·m，与飞轮配置联动 |
| 超速保护 | 后轮 2000 rpm；飞轮见 `WHEEL_TRIP_SPEED_RPM` |
| 串口单次运行时间 | 默认 1000 ms，最多 5000 ms |

这些是用户指定的 FOC 默认参数，尚未按后轮实际负载验证；本次不加入 Flash 参数或调参菜单。INIT 电流仍由 FOC 校准流程单独管理。以默认 10 rpm/s，从静止到参考 30 rpm 约需 3 秒，实际转速还受负载影响。

原有最大电流、力矩、目标转速限幅及飞轮平衡参数保持不变。STOP、到期和故障直接关闭输出，不等待速度斜坡。CAN 速度模式使用独立 100 ms 看门狗，只有合法且序号推进的速度帧才能续期；查询、PING、重复帧和电流帧不能续期。超时锁存 fault=13，不能通过恢复发包自动重启。

INIT 拒绝原因通过 v4 setup_result 扩展值返回，帧格式不变，旧主控仍会按 >=4 拒绝处理。16–29 依次为 INIT_BUSY、INIT_CANCELLED、CONTROL_UNHEALTHY、POWER_LOCK、NOT_STOPPED、FOC_FAULT、ENCODER_READ、SPEED_INVALID、NOT_STATIONARY、ADC_ZERO、ADC_READ、VBUS_RANGE、ZERO_RESIDUAL、CHECK_START。新主控 `rear status` / `rear diag` 解码 cause；首次停止原因在后续 ESTOP 中保留。FOC 当前电压反馈可能是缓存，确诊电源仍以拒绝原因及实测供电为准。新产物位于 `output/codex_limits_node0` / `output/codex_limits_node1`，主控为 `build/Debug/NuistDynamics.hex`。

架空后轮，先 `rear init`，等待 `rear status` 显示 prepared=1、stopped=1、fault=0，再执行 `rear speed 30 5000`。主控自动 ARM_SPEED；FOC 收到首个有效速度目标才启动，并从实测转速初始化参考。`rear speed` 返回 `controller=FOC tuning=foc_default`、目标和 ready；不再显示主控 PI 参数或虚构的本地参考。`rear status` 查看实际 rpm/Iq，`rear diag` 第三行显示模式和已发送转速（raw FOC 轴、0.1 rpm 单位）。FOC 串口 `MOTION` 可读取真实参考、Iq 输出和 `mode=CAN_SPEED target_unit=rpm_x10`。accepted 仅代表请求受理，ready 还需匹配的模式回复及实际运行反馈。

速度命令支持在 STOP 下独立调试，也支持在 BALANCE 下运行后轮。BALANCE 下须已单独完成后轮 INIT；`rear stop` 只停止后轮并将转向回中，`balance stop`、倾倒或整机故障停止两路。单独后轮失联/故障停止后轮，飞轮继续保持平衡；共享 CAN 总线故障仍可能停止两路。

运行中再次 `rear speed <rpm> [ms]` 更新目标并续期，不重置 FOC 积分和斜坡。运行时长从命令受理起算（包含 ARM 等待），到期关闭输出；`rear speed 0 1000` 是主动调节到零速，`rear stop` 是关闭输出，不能保证立即机械停转。保留 `rear torque` 独立力矩调试；电流与速度模式双向切换均须先 `rear stop`，确认输出关闭并满足重新启动的轮速条件。`rear arm` 属于电流模式，启动速度模式无需先发它。

原有 `driver_comm_command` 的 run/目标 rpm/时间戳入口已接到速度环，仅在 BALANCE 下生效，过期 200 ms 或 run=false 停止后轮。串口速度命令优先；手动停止/异常/串口到期后，不恢复仍在持续的旧 run=true 命令，需要先观察到 run=false 或指令过期再接收新 run。RK3588 的 SPI 收发仍是占位，当前实际联调使用串口。辨识运行与后轮速度驱动互斥，避免混入推进扰动。

主机回归覆盖 ARM_SPEED、正反方向、零速、非法输入、旧 FOC 无回复不启动、双路 500/50 Hz 并发、后轮超时/停止和主控串口到 CAN 链路；FOC 回归覆盖本地默认斜坡、保留积分、100 ms 超时、序号回绕、停止竞态及旧电流协议。仍需实板验证方向、电流、负载速度跟随、双电机 CAN 错误计数及掉线保护。

速度通信为 v4 的兼容扩展：后轮 `0x212` 新增 op=4 ARM_SPEED，参数仍为运行限流 mA。主控等待对应操作、序号和 OK，再使用 `0x214`：字节 0–3 为 int32 rpm_x10，4–5 保留且必须为 0（使用 FOC 默认），6–7 为 uint16 序号。速度与电流会话各自拒绝另一种指令，不混用。`0x291..293` 的 21 字节反馈布局不变，模式确认依赖 ARM_SPEED 回复和实际应用的指令 ACK；状态高字节仍是故障码。旧后轮固件不确认 ARM_SPEED，主控会超时停止，不回退为电流控制。飞轮继续原 v4 电流协议，无须本次更新。

## 历史 v4 协议构建与反馈

在 FOC 工程目录用其 Arm GNU 工具链分别构建不同固件：

```powershell
python tools/build_gcc.py --node 0 --output output/node0
python tools/build_gcc.py --node 1 --output output/node1
```

必须把 node 0 固件烧到飞轮 FOC、node 1 固件烧到后轮 FOC。节点号在固件编译期固定；两板仍需独立初始化。

| ID | 内容 |
| --- | --- |
| `0x203` | 8 字节目标：int16 Iq（2 mA/LSB）+ uint32 slew（mA/s）+ uint16 序号 |
| `0x202` | 8 字节设置：操作 + 版本 4 + uint16 序号 + uint32 参数；INIT/ARM 参数为 mA |
| `0x081` / `0x080` | STOP / ESTOP，DLC=0 |
| `0x281`～`0x283` | 各 8 字节：标签 + 7 字节，合并为 21 字节反馈 |

| 合并反馈字节 | 字段 |
| --- | --- |
| 0～1 / 2～3 | int16 Iq（2 mA/LSB）/ int16 Vq（mV） |
| 4～5 / 6～7 | 已接受目标序号 / 状态字 |
| 8～11 | int32 机械转速 ×10 |
| 12 / 13 / 14～15 / 16 | 设置操作、结果、序号、INIT 阶段 |
| 17～18 / 19～20 | uint16 限流（mA）/ uint16 Vbus（mV） |

反馈没有版本字节或填充，第三帧最后一字节必须保留；不能靠反馈自动识别旧固件。两端需配套 v4。组帧允许乱序及相同重复，冲突、缺片和 10 ms 超时组丢弃，不混合标签。

状态低位依次为 SESSION、RUN、ALIGNED、FAULT、REJECTED、SEQUENCE、SPEED_VALID、POWERED，高字节为 FOC 故障码。无有效速度时应用轮速为 NaN、屏幕显示 `--`。Vq 是限幅后的电压指令，Vbus 来自 ADC；POWERED=0 或反馈过期时不能当作当前有效带电测量。

## 正常启停

1. 设置正常模式，在工程根目录执行 `cmake --preset Debug`、`cmake --build --preset Debug` 并烧录。先给 FOC 上电，再启动主控。主控只 QUERY，发现输出未关闭时先 STOP，不自动 INIT 或启动平衡。
2. 菜单选择 **FOC INIT**，或发送 `motor init`。固定车架、给转轴留出校准运动空间。PREPARING 执行 QUERY → INIT，最长等待 40 s，配置阶段完整反馈超过 100 ms 未更新即停止。成功回 STOP；短按首页中键可取消。
3. 等机械接近静止，检查实际 PID、直立偏置、IMU/电机方向。增益源码默认全零；有效版本 4 存档可能覆盖。`check` 检查入场条件，`status` 中 prepared、stopped 和故障状态用于确认。
4. 首页长按中键约 1 s，或发 `balance start`。进入 ARMING 后 QUERY → ARM → 零 Iq，等待本次零指令回执、有效速度及 RUN/POWERED，才进入 BALANCE。启动平衡不会隐式 INIT。
5. 首页短按中键或 `balance stop` 撤销请求并停止。驱动取消待发送旧目标，发送 STOP，等待新完整反馈确认 SESSION/RUN/POWERED 关闭、INIT 结束。`stopped=1` 表示输出关闭，飞轮仍可能惯性转动；确认前拒绝重启和参数写入。
6. 异常先保存 `fault show`、`log show`、`status detail`。撤销启动请求，再显式清故障。主控单纯超速用普通 STOP 保留对齐；确认输出关闭、轮速低于 100 rpm、FOC 无故障且仍已对齐时，只清主控故障，无需 INIT。FOC 自身故障等情况仍执行 STOP → QUERY → CLEAR；对齐失效时重新 INIT。成功留在 STOP，不会自动恢复平衡。

主控达到配置的超速门限（默认 3000 rpm）时，可沿用健康的 FOC 电流会话制动，上限 25 A，300 rpm 以下渐减。电流仍在驱动飞轮时以 250 A/s 撤掉驱动电流，随后以 50 A/s 建立反向制动力。主控撤销平衡请求并锁存故障，制动结束后保持 FAULT。新鲜轮速连续 100 ms 在 ±5 rpm 内后发送普通 STOP。默认超速门限为 3000 rpm，主控制动截止值为 4000 rpm；在二者之间保持制动，达到 4000 rpm 时请求停桥，制动超时 8 秒或反馈异常也会停机。飞轮 G431 在 4000 rpm 独立锁存故障并关闭输出，经 CAN v5 上报。主控停稳后短按中键清故障、松开再长按启动。FOC 锁存超速或过流后需 CLEAR 并重新 INIT。

`accepted` 只是请求受理。参数操作、启动条件、串口诊断和采集结束的完整语义见对应文档；`capture stop` 只停止采集。

## 首次启停与方向检查

以下是扶持/支架下的功能检查，不是脱手平衡增益。更换安装或执行器后可以重新做；历史已完成的测试不代表新配置自动通过。

在 STOP、确认输出关闭后进入 CONTROL → Three-loop PID。首次纯 P 方向检查使用 SI 增益并将 Ki/Kd 设为零。退出 CONTROL 根页后，`CONTROL SAVED` 表示参数已应用并保存。先核对当前限幅和直立偏置。

| 阶段 | Wheel speed Kp | Roll angle Kp | Roll rate Kp | 检查 |
| --- | ---: | ---: | ---: | --- |
| A：零输出启停 | 0 | 0 | 0 | 可进入 BALANCE、命令为零；重复启停无需重新 INIT |
| B：角速度方向 | 0 | 0 | 0.5 | 正角速度应产生正轮力矩，车身反作用抵抗摆动；静止倾斜不应期望自行扶正 |
| C：恢复方向 | 0 | 2 | 1 | 直立点附近、角速度近零时，正倾角偏差产生正轮力矩；回正时阻尼可使电流反号 |

B 中 +0.1 rad/s 对应约 +0.05 N·m、+1562 mA；C 中 +0.5° 偏差对应约 +0.01745 N·m、+545 mA（均忽略限幅及传输量化）。观察实际映射，不仅按“左/右”文字判断。若出现助推或明显振荡，停止并保留记录，检查符号、延迟和电流跟随。

Upright trim 填机械直立时的 IMU 倾角。总倾角参考默认相对 IMU 零点限制为 ±3°；若零偏超出范围，先处理安装/参考限制。上述 C 仅用于方向检查，不能从中推导稳定性或可恢复角度；最新理论和工况边界见 [研究报告](../studies/01_calibration_and_id/balance_theory_20261031/report.md)。

## 运行诊断与兼容处理

- 飞轮目标每 2 ms、后轮目标每 20 ms 更新序号，即使电流为零；每节点至多一个硬件 TX 请求在途，超过 4 ms 未完成故障。驱动仍每 2 ms 检查保护，调度间隔超过 10 ms 也停止。
- 有效 ACK 必须属于已提交范围并推进；重复心跳不替代回执。检查实际反馈限流是否与本次配置一致。
- 结合 `iq_cmd_ma`、`iq_ma`、Vq/Vbus、`tx_seq/ack_seq` 和数据年龄判断，逐行电流不严格同步，命令力矩不是测量值。
- HAL 错误、FIFO 丢失、bus-off 等按驱动保护处理。显式恢复不在关中断区等待 SysTick，仍需 STOP/QUERY/CLEAR 与新鲜反馈确认。

当前代码保留针对旧 FOC ARM 重置 CAN 的窄兼容窗口：发出 ARM 后 20 ms 内，只允许一次特定接收填充错误，要求 TEC=0、REC≤1、无其他严重错误；丢弃不完整分片并等待错误后的新 ARM 确认。不会重发 ARM、延长期限或直接允许电流。再次出错、超出窗口和运行阶段错误仍停止。

驱动状态编号为 QUERY=0、IDLE=1、SEND=2、WAIT=3、STREAM=4、STOPPING=5、FAULT=6；应用状态见 [固件开发说明](../architecture.md)。不要混用两套编号。

当前源码配置见 [固件开发说明](../architecture.md)。


## Rear motor screen (2026-11-10)

Home LEFT -> MENU -> EXPERIMENT -> REAR MOTOR. UP/DOWN selects REAR INIT, REAR STOP or REAR CLEAR; CENTER executes. INIT uses the same admission and asynchronous calibration as `rear init`, then leaves output disabled. On acceptance the selection moves to REAR STOP for cancellation. The page shows link, stop acknowledgement, operation/phase and results including VBUS RANGE. READY means calibration is complete with fresh stopped feedback. LEFT returns to EXPERIMENT without cancelling calibration. Stop balance before starting rear initialization.
