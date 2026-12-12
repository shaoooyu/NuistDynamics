# 固件架构与开发说明

本文说明 STM32G474 主控源码的模块职责、调度链路、状态机、控制接口、参数存储与外设维护边界。

- 项目总入口与构建说明：[根 README](../README.md)
- 物理模型与控制原理导读：[系统物理原理与代码导读](principles.md)
- 上板联调与 FOC 参数总表：[FOC 接入与联调](guides/FOC_INTEGRATION.md)
- 串口命令与采集格式：[调试协议](guides/DEBUG_PROTOCOL.md) · [二进制采集协议](guides/DEBUG_BINARY.md)
- 现行核心控制说明：[增量 LQR](control/LQR.md) · [姿态观测器](control/OBSERVER.md) · [平衡位置参考](control/EQUILIBRIUM_REFERENCE.md) · [快扰动补偿与行进交接](control/FAST_BALANCE.md) · [飞轮余量监测](control/MOMENTUM_REFERENCE.md)

数值配置以 [`User/config.h`](../User/config.h) 和实际加载参数为准。

---

## 模块职责

所有用户源码集中在 [`User/`](../User/)：

| 模块 | 职责 |
| --- | --- |
| `app_control` | 本地初始化/启停请求、主状态机、飞轮与后轮执行器提交、参数更新互锁 |
| `app_fault` | IMU / 动量轮有效性检查、非有限力矩检查、故障位锁存 |
| `app_balance`、`pid` | 三环 PID、旧动态反馈、增量 LQR、平衡位置参考、快扰动补偿与限幅抗饱和 |
| `app_observer` | 姿态预测-校正观测器（`gyro_hold_v4`） |
| `app_moving_bias` | 行进轮速两圈均值偏置估计 |
| `app_identify` | 小激励系统辨识波形发生器（`APP_IDENTIFICATION_ENABLE` 控制） |
| `app_config`、`app_storage`、`driver_flash` | 参数快照（配置 v17 / 66 字段）、校验、整组应用、六档存储（Flash v18）及底层 Flash 擦写 |
| `app_debug` | 串口文本命令解析、事件历史、首次故障快照、后台输出调度 |
| `app_capture` | 有限/连续采集共用缓冲、CSV / NDB 二进制格式化、持续性能统计 |
| `app_ui`、`driver_key`、`driver_tft` | 本地菜单、启停交互、按键消抖和异步屏幕绘制 |
| `driver_imu` | CH040 UART DMA 接收、0x91 组帧与 CRC 校验、姿态发布 |
| `driver_motor`、`foc_can_feedback` | 飞轮与后轮的经典 CAN v5 握手、反馈拼帧、力矩/速度输出、主动制动与停止确认 |
| `app_foc_test` | 与正常应用互斥的独立 FOC 台架标定模式（`APP_FOC_CURRENT_TEST=1`） |
| `driver_uart` | 调试串口 DMA 字节收发，不解释命令内容 |
| `driver_servo` | TIM2_CH1 前叉舵机 PWM 输出 |
| `driver_comm` | RK3588 上位机通信接口占位（`develop` 主线不含 SPI 传输实现） |
| `hal_callbacks` | 唯一一组 HAL 全局回调，按外设统一分发 |
| `app_task`、`driver_beep` | 策略任务与蜂鸣器预留接口，当前为空/占位实现 |

---

## 初始化与实时调度

正常应用在 CubeMX 初始化完成后，依次初始化 UART、调试、采集、IMU、电机、舵机、通信和 UI，再初始化控制与参数存档，最后启动 TIM7。驱动初始化失败进入 `Error_Handler()`。`driver_imu_configure_once()` 不在正常启动链路中。

| 执行路径 | 主要工作 |
| --- | --- |
| 主循环 | `driver_comm_process` → `app_ui_process` → `app_control_publish_status` → `app_debug_process` |
| TIM7（每 2 ms，500 Hz） | 调试/采集 begin → `app_control_tick` → `driver_motor_tick` → 调试/采集 end |
| IMU / CAN 接收中断 | 解析完整帧，在短临界区发布快照；控制层读取最近一次完整数据 |

中断优先级分配：TIM7 为 1，FDCAN1 为 2，IMU UART/DMA 为 3，调试 UART/DMA 为 6，ST7789 屏幕（SPI3 / DMA）为 12，SysTick 为 15。控制中断不刷屏、不格式化 CSV、不等待串口。IMU 与控制均以 500 Hz 为目标但不同步，同一帧被连续读取属于正常现象。修改 TIM7 周期时必须同步修改 `CONTROL_PERIOD_MS`。

### 应用状态机

| 状态 / 数值 | 行为与退出条件 |
| --- | --- |
| `STOP` / 0 | 操作员停止时先主动制动飞轮（期间 FOC 仍可存在制动电流），再关闭输出并确认；显式 INIT 或启动请求推进下一步 |
| `ARMING` / 1 | 检查姿态与反馈，ARM 后等待零电流回执和通电确认；就绪后进入 `BALANCE` |
| `BALANCE` / 2 | 保护检查、平衡计算、动量轮输出；取消请求回 `STOP`，异常进入 `FAULT` |
| `FAULT` / 3 | 单纯超速自动主动制动（此时逻辑上已处于 `FAULT`、`enabled=false` 但物理上仍可带电制动），停稳后关闭输出；其他故障直接停机，显式清故障后才可再启动 |
| `PREPARING` / 4 | 显式 FOC INIT；成功回 `STOP`，不自动进入平衡 |
| `REAR_TEST` / 5 | 独立后轮台架操作模式（`app_control.h`）；飞轮保持失能 |

> **关键不变量**：
> - `app_control_balance_requested()` 仅代表请求意图，不等于实际处于 `BALANCE`。
> - 控制请求返回枚举，须以 `== APP_REQUEST_OK` 判断受理。
> - 驱动返回“提交成功”不等于物理动作完成；`STOP` 必须结合新鲜的输出关闭反馈判断。
> - 上位机 `run` 只负责后轮支路，不负责本地平衡启停；通信超时使后轮/舵机归零，不退出本地平衡，后轮关闭失败也不阻塞动量轮停机。

---

## 坐标、单位与控制链

| 数据 | 内部单位与来源 |
| --- | --- |
| 横滚角、角速度 | `rad`、`rad/s`；由 CH040 的 `eul[1]` 与 `-gyr[0]` 从度制转换 |
| 动量轮反馈 | 电机轴 `rpm`；控制入口转换为相对角速度 `rad/s` |
| 算法输出 | 飞轮力矩命令 `N·m`（名义命令，非实测轴力矩） |
| CAN 电流、电压 | 线上 Iq 为 `2 mA/LSB`；应用/CSV 为 `mA`，Vq / Vbus 为 `mV` |
| 舵机、后轮目标 | `rad`、轴 `rpm` |

### 方向约定

不要仅凭“左/右倾”文字推导符号：应确保倾角增加时映射角速度为正，正轮力矩使飞轮沿正向加速、车身受到相反反作用力矩。`MOTOR_REACTION_SIGN` 同时映射目标 Iq 与轮速，原始协议反馈保留 FOC 轴符号。直驱假设下，控制器用“相对轮速 + 车身角速度”近似飞轮绝对角速度。

### 控制器演进与运行模式

固件支持从基础三环 PID 到增量 LQR 的多级控制能力（出厂默认全部高级模式关闭，实际启用项由 Flash 存档决定）：

1. **基础三环 PID（`lqr=off, mode=off`）**：未限幅且各环仅用 P 时为：
   ```text
   wheel_speed = relative_wheel_speed + roll_rate
   roll_ref    = upright_rad - speed_kp * wheel_speed
   rate_ref    = roll_kp * (roll_ref - roll)
   torque      = rate_kp * (roll_rate - rate_ref)
   ```
   无有效 Flash 存档时，[`User/app_balance.c`](../User/app_balance.c) 出厂默认启用纯三环 P 增益（`speed_kp = 0.000035`、`roll_kp = 11.765`、`rate_kp = 8.5`，三环 I/D 均为 `0`），各环输出限幅依次为 3°、0.5 rad/s 和 `MOTOR_TORQUE_LIMIT_NM`；总倾角参考独立限制在 IMU 零点 ±3°；`momentum` 默认 `shadow`，其余高级模块默认关闭。
2. **增量 LQR 主反馈（`lqr=on`）**：以离线筛选的离散增量状态反馈接管主平衡输出，配合姿态观测器（`observer=on`）与 8 Hz 角速度滤波（`lp=8`），支持 `feedback_profile` 0/1/2/3、轮速倍率与响应倍率。详见 [增量 LQR 说明](control/LQR.md)。
3. **参考管理与快扰动补偿**：实际平衡参考可由平衡位置观测器（`equilibrium=on`）或旧慢积分（`slow=on`）提供，支持行进参考交接与有界快扰动补偿（`fast=on`）。详见 [平衡位置参考](control/EQUILIBRIUM_REFERENCE.md) 和 [快扰动补偿与行进交接](control/FAST_BALANCE.md)。

参数统一通过 `app_storage_get_tuning()` 读取、`app_storage_apply_tuning()` 整组应用、`app_storage_save()` 持久化；`app_balance_configure()` 保存内部副本，`app_balance_reset()` 只清运行历史。不要绕过接口直接修改全局 PID 结构。非有限输入或零周期返回 `NaN`，控制层据此进入 `CONTROL` 故障。

现有理论分析边界见 [2026-10-31 控制理论与辨识报告](studies/01_calibration_and_id/balance_theory_20261031/report.md)（研究参数不直接替代源码默认值）。

---

## 飞轮主动制动与超速保护

- **按键操作**：首页左键进菜单、右键进诊断；长按中键 1 s 请求启动，短按请求飞轮快速制动并停止平衡。制动期间按住中键不会在结束后自动启动；上电已按住或从菜单返回首页继续按住也不会触发启动。
- **超速门限与双端软件保护**：主控默认软件超速门限 `WHEEL_TRIP_SPEED_RPM = 3000 rpm`，主动制动截止值 `MOTOR_BRAKE_TRIP_RPM = 4000 rpm`（编译期强制高于触发值）。达到 3000 rpm 且当前电流会话与反馈正常、转速绝对值低于 4000 rpm 时，主控撤销平衡请求、锁存故障并沿用现有电流会话主动制动；达到 4000 rpm 时主控请求停桥，飞轮 G431 端另用本地编码器在 4000 rpm 独立关断。注意主控与驱动端 4000 rpm 均为软件判据且共用编码器，且制动未按母线电压调度（满电回馈能量与过压保护边界见 [FOC 接入与联调](guides/FOC_INTEGRATION.md)）。
- **两段斜率制动**：制动电流沿当前转速反方向输出，上限 25 A（运行限流的一半），低于 300 rpm 线性减小；新鲜反馈连续 100 ms 保持在 ±5 rpm 内后关闭输出。每次根据最近反馈电流 `iq` 与转速是否同号决定斜率：同号时发 `250 A/s`（`MOTOR_BRAKE_RELEASE_MA_S`）快速撤掉驱动电流，异号或零电流时发 `50 A/s`（`MOTOR_BRAKE_IQ_SLEW_MA_S`）建立制动力（状态机依据最新采样符号切换，并非检测精确过零瞬间）。制动最长 8 s，CAN / 反馈 / ACK 或电机故障直接停机；禁止为制动重新 ARM 高速滑行的飞轮。
- **停机后 `REJECTED` 处理**：STOP 后旧力矩帧被 FOC 拒绝可能留下 `REJECTED` 标志；已确认输出关闭时该标志不代表校准失效，不因此发送远端 CLEAR，运行中的拒绝指令仍触发保护。

---

## 参数界面与 Flash 存储

- **本地菜单**：从 `MENU → CONTROL` 可编辑 `Dynamic`、`Three-loop PID`、`Reference`、`Limits`、`Draft` 和 `Restore default`。中键确认编辑到草稿，从 `CONTROL` 根页按左键整组应用并保存到槽 0（成功显示 `CONTROL SAVED`）。
- **六档存储**：槽 0 为开机恢复档，`PROFILE` 的 Save/Load 操作备用槽 1～5。参数应用与存取要求 `STOP`、无启动请求、确认输出关闭，且活动采集已结束排空。
- **协议与迁移**：当前配置协议为 **v17（66 个字段）**，Flash 布局为 **v18**，带 CRC32 与完成标记，交替写入片内末尾两个 4 KiB 区域（`0x0807E000`～`0x0807FFFF`）。启动选择最新有效区域，两区均无效则回退源码默认值。固件支持从 Flash v5～v17 只读迁移至 RAM 副本（显式保存时写新版）：
  - v5～v8 的旧默认 2000 rpm 超速门限迁移至 `WHEEL_TRIP_SPEED_RPM`；
  - v13 的旧平衡参考字段恢复为默认 OFF；
  - v16 补入 `fast.profile=0`；v17 补入 `lqr.feedback_profile=0`。
- `driver_flash` 处理 DBANK 页差异，拒绝非 512 KiB 芯片和 Bank 重映射；Flash 擦写只在停车时执行，全片擦除会清空存档。

---

## 外设维护边界

### CH040 姿态模块
- `USART2` 运行在 921600、8N1，HI91 目标输出 500 Hz。0x91 帧校验 CRC 和数值有效后发布，角速度直接取陀螺仪（映射 Pitch `eul[1]`、`-gyr[0]`）。
- `driver_imu_configure_once()` 是一次性阻塞配置接口（设置 `LOG HI91 ONTIME 0.002`、`SERIALCONFIG 921600`、保存、PA1 拉低 150 ms 复位并验证 475～525 Hz），正常固件不调用。本板已于 2026-10-20 完成配置（实测约 499.9 Hz）。

### 调试 UART
- 默认 `APP_DEBUG_UART=1` 选择 `USART1`（921600、8N1），设为 `3` 选择 `USART3`（921600、8N1），仅启动所选通道。TX 为 Normal DMA，RX 为 Circular DMA（256 B DMA + 512 B 软件环缓，满时丢新字节）。
- [`driver_uart.c`](../User/driver_uart.c) 采用**双槽 DMA 发送缓冲**（一槽在传、一槽预备），单次 `driver_uart_write` 上限为 `DRIVER_UART_TX_CAPACITY = 1024` 字节，`printf` 格式化上限 255 字节；两槽均满时返回 `false`，仅允许主循环调用（与应用层 512 条采样环缓、8 槽命令回复队列相互独立）。921600 满速下 512 B 接收缓冲约 5.56 ms 填满，须结合主循环延迟评估接收余量。

### 按键与 ST7789 屏幕
- 五向按键低有效、内部上拉：上 `PD8`、左 `PB14`、右 `PB13`、中 `PB15`、下 `PB12`。UI 主循环扫描，消抖 20 ms，中键长按 1000 ms，只保留单条待消费事件。
- ST7789 使用 `SPI3` TX DMA（240×320、RGB565、分频 4 标称 42.5 MHz）。UI 每 50 ms 比对快照并异步重绘变化区域，采用扫描线缓冲，无全屏帧缓冲，控制中断不调用任何绘图接口。字库与栅格位于 [`User/tft_graphics.h`](../User/tft_graphics.h)（生成器见 [`tools/generate_ui_font.py`](../tools/generate_ui_font.py)）。

### 全局维护红线
- HAL 同名全局回调只在 [`User/hal_callbacks.c`](../User/hal_callbacks.c) 定义并分发。
- 临界区内只做最小快照复制，禁止关中断格式化、等待串口发送或轮询 SysTick。
- 主机回归测试见 [`tests/README.md`](../tests/README.md)；主机测试不能替代传感器、CAN、Flash 与屏幕实机验证。
