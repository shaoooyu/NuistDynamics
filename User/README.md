Debug acquisition: see [DEBUG.md](DEBUG.md). `app_debug` now owns capture/timing/CSV; `driver_uart` owns DMA byte transport.

# STM32G474 下位机控制框架

本工程是平衡自行车下位机的初版代码框架，目标平台为 STM32G474。RK3588 上位机负责视觉识别并通过通信下发运行命令、后轮电机速度和转向角；两个 FOC 驱动器负责动量轮和后轮电机的底层执行。本工程只负责下位机的外设驱动、整车控制流程和保护逻辑。

当前版本用于确定模块边界和调度流程。平衡控制已实现基础串级控制，尚未进行实车调参；屏幕已实现运行首页、多级参数菜单和诊断页。通信协议、FDCAN 电机协议、舵机机械端点标定仍待完善，不能作为已完成的整车控制程序使用。

## 模块职责

| 模块 | 职责 |
| --- | --- |
| `app_control` | 本地平衡状态机、动量轮控制、后轮 best-effort 协调、算法调用及参数更新互锁 |
| `app_fault` | IMU/动量轮保护检查、力矩有限值检查、故障位锁存 |
| `app_storage` | 参数快照、校验、应用、存档和 Flash 保存流程 |
| `app_balance` | 平衡算法；输入姿态和动量轮速度，输出动量轮力矩 |
| `pid` | 基础 PID 计算、积分抗饱和和状态复位 |
| `app_ui` | 按键、屏幕和蜂鸣器的应用层处理；不直接修改整车状态 |
| `driver_uart` | 可选 USART3 无线或 USART1 DAPLink 的 DMA 原始字节收发 |
| `driver_comm` | SPI1 从机与 RK3588 的通信接口；当前为空实现 |
| `driver_motor` | FDCAN1 上两个 FOC 的电机接口和反馈数据 |
| `driver_imu` | CH040 的 USART2 接口和复位控制 |
| `driver_servo` | TIM2_CH1 舵机 PWM 接口 |
| `driver_tft` | ST7789 屏幕驱动 |
| `driver_key` | 五向按键采样和消抖 |
| `driver_beep` | 蜂鸣器控制 |
| `app_task` | 预留的本地下位机策略模块，当前不参与控制流程 |
| `tft_graphics.h` | TFT 内部字库与像素绘制；与主机预览共用 |
| `config.h` | 周期、超时、单位换算等配置 |

所有应用和驱动模块位于 `User/`，CubeMX 生成代码位于 `Core/`。驱动头文件不暴露 HAL 类型，具体外设句柄由对应 `.c` 文件持有。

## 当前主流程

`APP_CONTROL_ENABLE` 默认为 `1`。初始化顺序如下：

1. `HAL_Init()`、系统时钟和 CubeMX 外设初始化。
2. 初始化 IMU、电机、舵机、通信、UI、调试模块。
3. 初始化 `app_control` 和 `app_balance`。
4. 启动 TIM7 更新中断。

主循环按以下顺序运行：

1. `driver_comm_process()`：处理上位机通信，当前为空实现。
2. `app_ui_process()`：采样并消费五向按键事件，处理菜单，刷新状态并推进屏幕 DMA 绘图任务；蜂鸣器业务待实现。
3. `app_control_publish_status()`：整理状态并写入 `driver_comm_status`。
4. `app_debug_process()`：接收调试命令并在采集完成后导出 CSV。

TIM7 当前配置为 2 ms（500 Hz）周期，在中断回调中调用 `app_control_tick()`。控制中断负责状态转换、调用 `app_fault` 检查保护条件、平衡算法调用和执行器指令提交；不在其中解析通信、不刷屏、不进行阻塞式调试输出。

## 控制状态机

状态流转为：

```text
STOP → ARMING → BALANCE
  ↑       ↓         ↓
  └───────┴──── FAULT
```

- `STOP`：所有输出归零，并确保已提交动量轮失能；后轮失能按 best-effort 重试。
- `ARMING`：等待本地平衡请求，检查 IMU 数据，只提交动量轮使能指令，并等待动量轮 FOC 返回有效且已使能的反馈。上位机和后轮不参与平衡启动条件。
- `BALANCE`：只检查本地平衡请求、IMU 和动量轮反馈，调用 `app_balance_update()`，向动量轮下发力矩。后轮速度和舵机角度由独立的 best-effort 支路处理；上位机超时、后轮未连接或后轮故障只会停止后轮输出，不会退出平衡。
- `FAULT`：保持输出关闭，并在后续控制周期继续重试未成功提交的失能指令。

平衡请求由 `app_control_request_balance(true/false)` 提供，默认上电为 false，不保存到 Flash。首页中键切换请求；`app_control_balance_requested()` 可读取请求状态，它不等于已经进入 BALANCE。FAULT 时首页中键只撤销请求并调用 `app_control_clear_fault()` 回到 STOP，再按一次才请求启动；清除故障标志不代表故障原因已经解除，启动后仍会检查 IMU 和动量轮。初始化完成前、参数存储期间和 FAULT 中不接受开启请求。通信为空实现不影响本地请求，但真正进入平衡仍需要有效的 IMU 和动量轮反馈。

两路电机在 `app_control` 中分别处理：动量轮属于平衡闭环，必须满足使能确认、反馈新鲜度和故障检查；后轮属于可选行驶支路，只做 best-effort 使能、速度和舵机输出。两者不会通过一个合并状态决定平衡是否运行。`driver_motor` 的接口仍使用电机 ID 参数，以便复用底层 CAN 发送和反馈解析代码。

## 数据和单位

### 上位机命令

`driver_comm_command_t` 保存最近一次有效的 RK3588 命令：

- `run`：后轮行驶请求；不控制本地平衡启停。
- `rear_motor_speed_rpm`：后轮电机轴目标速度，单位 rpm。
- `steering_rad`：舵机目标角，单位 rad。
- `timestamp_ms`：下位机接收时间，由下位机维护。
- `valid`：命令是否有效，由下位机维护。

后轮速度已经是电机轴 rpm，下位机不再进行车速到电机速度的换算。轮径和减速比尚未进入当前接口。

### 电机数据

`driver_motor_feedback_t` 的 `speed_rpm`、速度命令和通信状态中的两路电机速度全部使用电机轴 rpm。两路电机的控制模式不同：动量轮使用力矩命令，后轮使用速度命令。

`driver_comm_status_t` 当前包含运行状态、姿态角、两路电机 rpm、动量轮力矩、故障标志和控制状态。它是本地状态模型，不是已经确定的 SPI 线缆数据帧；实际协议、校验和字节序待通信实现时确定。

### 平衡算法

姿态角使用 rad，姿态角速度使用 rad/s，力矩使用 N·m。驱动反馈使用 rpm，但 `app_balance` 内部保留动量轮角速度为 rad/s，因为 PID、LQR 和动力学公式使用 SI 单位更直接。`app_control` 在调用平衡算法前完成 rpm 到 rad/s 的转换。

`app_balance_update()` 的周期参数 `dt_ms` 使用毫秒，在算法内部转换成秒。当前由 TIM7 每 2 ms 调用一次，各环同频计算，通过增益使转速恢复慢于姿态恢复。

#### 基础串级控制

`app_balance.c` 实现动量轮转速 P → 车身倾角 P → 车身横滚角速度 PI，输出 N·m 力矩；电流环由外部 FOC 承担。三个全局变量 `app_balance_speed_pid`、`app_balance_roll_pid`、`app_balance_rate_pid` 保存参数与状态，在 `app_balance.h` 中声明。参数副本由 `app_balance_configure()` 写入，控制状态切换只调用 `app_balance_reset()` 清除运行历史。

`pid.c/.h` 提供 `pid_init()`、`pid_reset()`、`pid_update()`。使用 `app_storage_get_tuning()` 获取参数快照，在停止状态通过 `app_storage_apply_tuning()` 整组应用到 RAM，通过 `app_storage_save()` 持久化。算法持有已应用参数副本，不再反向读取控制层；`app_balance_configure()` 配置 PID，`app_balance_reset()` 只清历史。`app_control_init()` 初始化算法默认值，随后存档初始化可覆盖默认值。三个 PID 全局变量用于观察运行状态，不应绕过参数接口直接修改。更新时传入误差与秒制周期，内部完成积分、误差微分和对称输出限幅，首次调用及复位后的首次调用不计算微分。

约定正横滚为右倾，动量轮正转方向与横滚正方向一致；正力矩使动量轮正向加速、车身向负方向加速。驱动层必须完成 IMU、编码器与力矩命令的方向映射。输入转速是相对车身的转速，算法加上横滚角速度得到绝对转速；当前假定动量轮直接安装在电机轴上，有减速机构时需先换算转速和力矩。

转速环和倾角环采用 P、角速度环采用 PI 时，忽略限幅的控制关系为：

```text
wheel_speed = relative_wheel_speed + roll_rate
roll_ref = upright_rad - app_balance_speed_pid.kp * wheel_speed
rate_ref = app_balance_roll_pid.kp * (roll_ref - roll)
rate_error = roll_rate - rate_ref
torque = app_balance_rate_pid.kp * rate_error + integral(app_balance_rate_pid.ki * rate_error)
```

`upright_rad` 是参数中的直立标定值，默认零，可通过 `app_storage` 存档修改。转速目标固定为零；转速环输出的倾角修正限幅后与直立标定值相加，再限制总倾角参考。倾角环输出角速度参考，角速度环输出力矩，各自限幅。各环积分限制在本环输出上限内，饱和时阻止继续向饱和方向积分。横滚角速度直接取陀螺仪测量。

所有增益和力矩上限默认是零，正常输入时输出零力矩；参考限幅只是初始软件值，不是已验证的实车恢复边界。三个环的 `.output_limit` 单位依次是 rad、rad/s、N·m；总倾角参考使用独立的 `roll_reference_limit_rad` 限幅（默认 3°），相对于 IMU 零点对称限制。先确认力矩方向和 FOC 实际能力，配置力矩上限，在保护架下保持 `app_balance_speed_pid.kp=0`、`app_balance_rate_pid.ki=0`，各环 Kd 和外环 Ki 也保持零，调好倾角与角速度 P 环，再逐渐加入较弱的转速反馈，最后按需加入角速度积分。该实现仅做固定力矩限幅，尚未实现飞轮超速保护、倾倒边界、随转速/母线电压变化的可用力矩约束及下游 FOC 饱和反馈。

STOP、重新进入 BALANCE 和进入 FAULT 时清除积分。空输入、非有限输入或零周期会复位并返回 NaN，`app_control` 检查后进入 CONTROL 故障。

驱动已解析 CH040 的 0x91 数据帧并进行 CRC 校验。连接的模块通过 `LOG VERSION` 确认为 CH040、固件 1.6.7；配置并复位验证后使用 USART2、921600、8N1，HI91 输出周期为 2 ms（500 Hz），配置已同步到 `.ioc`。

## CH040 一次性配置

`driver_imu_configure_once()` 将 CH040 配置为 **921600 baud、HI91 输出 500 Hz**。在 `driver_imu_init()` 后、启动 TIM7 控制定时器之前手动调用，保持中断开启；USART2 必须使用传感器当前波特率。本板已经配置成功，正常固件默认使用 921600，无需再次调用。

```c
/* MX_USART2_UART_Init() has already selected the sensor's current baud. */
if (!driver_imu_init() || !driver_imu_configure_once()) {
    Error_Handler();
}
```

此片段用于替换配置固件中原有的 IMU 初始化调用，避免重复初始化；正常主流程没有自动调用该配置函数。函数按 CH040 固件 1.6.7 对应的《指令与编程手册》执行：暂停输出（`LOG DISABLE`）、设置 HI91 周期（`LOG HI91 ONTIME 0.002`）、设置波特率（`SERIALCONFIG 921600`）。波特率立即生效，因此切换 MCU USART2 后再查询通信、恢复输出并用 `SAVECONFIG` 保存。配置阶段暂停 DMA，使用轮询接收检查 `OK`/`ERR` 应答；完成后通过 PA1 保持 150 ms 低电平复位，恢复 DMA 并检查一秒内 CRC 有效帧率为 475～525 Hz，才返回 true。函数有阻塞等待，不应在控制运行期间或中断内调用。

**成功后删除临时配置调用，并将 `Core/Src/usart.c` 与 `NuistDynamics.ioc` 中 USART2 的启动波特率改为 921600，再编译正常固件。** 传感器配置掉电保存，后续无需再次发送。返回 false 时可能已有部分配置生效或保存，并不代表回滚；应检查实际波特率再重试。该接口不使用旧 CH100 的 `AT+ODR` / `AT+BAUD` 指令，也不修改安装方向、校准或融合模式。

2026-10-20 上板检查：模块原配置查询结果为 460800、`HI91 ONTIME=2`（2 ms，即 500 Hz）；新版函数已返回 true，参数保存并复位后有效数据流仍正常。正常固件已移除一次性调用，避免每次开机重复写 Flash。最终运行期间 5009 ms 收到 2504 个 CRC 有效帧，约 499.9 Hz，屏幕 DMA 无错误。USART2 与 DMA1 Channel1 的抢占优先级统一为 3（已同步 `.ioc`），避免两个接收回调相互抢占、重入同一解析器而重复计帧。

## 故障和输出提交

控制层将故障分为 IMU 超时、动量轮反馈超时、电机明确故障和本地控制输出提交失败。上位机命令超时不再触发平衡故障；它只会让后轮支路撤销后轮速度和舵机输出。`driver_motor_*()`、`driver_servo_set_angle()` 返回 true 只表示本地指令已提交，不表示 FOC 或舵机已经完成动作，实际执行结果由反馈确认。

关闭输出时，先提交已请求电机的失能，再提交动量轮零力矩；后轮零速度和舵机中位为 best-effort。动量轮和后轮分别保存“使能命令已提交”的状态；某一路失能提交成功后不再重复发送，失败的一路由后续周期重试。后轮失能失败不会阻止平衡状态机停止或重新启动。

接收中断将来发布 IMU 或电机反馈时，应先在中断外解析出完整的局部数据，再在很短的临界区内一次性复制到对应全局结构体。这样控制中断不会读到同一组数据的一半新、一半旧；解析和耗时操作不能放进临界区。

## 调试串口

`config.h` 中的 `APP_DEBUG_UART` 选择调试串口：默认 `3U` 使用无线 USART3，改为 `1U` 并重新编译即可使用 DAPLink 有线 USART1。每次只使用一路、一套收发缓冲；无需修改业务调用，也不依赖另一路串口初始化成功。所有收发实现都在 `driver_uart.c` 中，不封装波形、调参或命令协议。

CubeMX 目前仍保留两路外设配置，均为 115200、8N1。USART1 TX/RX 使用 DMA2 Channel3/4，USART3 TX/RX 使用 DMA2 Channel1/2。TX 为 Normal，RX 为 Circular；两路 UART 和四路 DMA 的 NVIC 抢占优先级统一为 6，低于 TIM7。`driver_uart_init()` 仅启动所选串口的 DMA 接收，不会启动另一串口的调试收发。USART3 RTS 配置为上拉输入，低电平表示允许发送；当前 driver_uart 尚未在发送前检查 RTS。UART3_CMD 已删除。

应用侧约定：完成 CubeMX UART/DMA 初始化后调用 `driver_uart_init()`，成功后再收发；所有接口由主循环调用，保持中断开启，并传入有效指针。接口不重复检查这些前提。已有 `main.c` 负责初始化，之后按需调用发送或读取接口即可，无需额外的周期处理函数。接收在后台持续运行，`read()` 只是取走已收到的数据，不会等待新数据。

- `driver_uart_write()` / `puts()` / `printf()`：单缓冲 DMA 发送。最多一次发送 512 字节，`printf` 最多输出 255 字节。发送前会复制数据，调用后可以立即复用原缓冲区。返回 true 表示 DMA 已启动，不代表对端收到；忙时返回 false，由调用方在后续主循环重试或丢弃本次输出，不要忙等。没有发送队列。
- `driver_uart_read()`：从 512 字节环形缓冲中读取原始字节，返回实际长度，不追加字符串结束符。接收使用 256 字节循环 DMA，保留半满/满和 IDLE 通知，支持连续流和短数据；不解析命令。
- `driver_uart_get_stats(&stats)`：填入接收丢字节数、UART 错误数、发送中止次数，以及当前可读字节数和收发状态，无返回值。统计逐项读取，不关中断，不保证全部字段属于同一时刻。

收发接口不再带端口参数，用法如下（分别在业务需要时调用，发送返回值由调用方处理）：

```c
bool sent = driver_uart_write(data, size);
uint16_t received = driver_uart_read(buffer, sizeof(buffer));
bool text_sent = driver_uart_printf("count=%lu\r\n", (unsigned long)count);
```

接收缓冲满时保留旧数据、丢弃新数据并计数。UART 接收错误后，在接收中止完成回调中尝试一次非阻塞重启。若启动失败，统计中的 `rx_running` 为 false，可再次调用 `driver_uart_init()` 重试；读写接口不附带重启操作。等待重启期间无法接收新数据；出错前已搬入环形缓冲的数据保留，尚未搬出的 DMA 数据可能丢失。DMA 错误会中止当前发送，可能已经发出部分字节，不自动重发。所选串口的 HAL 收发和中止调用统一由 `driver_uart` 管理。

连续满速接收时，应在约 44 ms 内读取环形缓冲，并保证 RX 中断服务延迟小于约 11 ms，避免 DMA 覆盖尚未搬走的数据。软件丢字节计数只覆盖环形缓冲溢出，无法统计中断长期被屏蔽导致的 DMA 覆盖。

HAL 的全局回调集中在 `hal_callbacks.c`，按外设句柄或引脚分发到 IMU、调试串口和控制定时器处理函数。HAL 同名回调只能在工程中定义一次，新增外设驱动时应在该文件中增加分发，不能再次定义同名 HAL 回调。

持续大流量、无线透明传输和实际中断延迟仍需上板验证。

## 五向按键

五个常开触点的公共端接 GND，按下为低电平，松开为高电平。`MX_GPIO_Init()` 和 `.ioc` 已将五路输入设为 `GPIO_PULLUP`，使用 MCU 内部上拉。

已确认的方向和引脚对应关系如下；映射位于 `driver_key.c` 的 `read_key()`。

| 方向 | 引脚 |
| --- | --- |
| 上 | PD8 |
| 左 | PB14 |
| 右 | PB13 |
| 中（确认） | PB15 |
| 下 | PB12 |

`app_ui_init()` 已调用 `driver_key_init()`，主循环通过 `app_ui_process(HAL_GetTick())` 持续扫描。扫描不阻塞，不使用 EXTI 或延时；应保持主循环约 1 ms 执行一次扫描，后续刷屏不能长时间阻塞扫描。

使用一套按键状态进行 20 ms 消抖（`DRIVER_KEY_DEBOUNCE_MS`），每次按下触发一次，长按不连发，全部松开并消抖后才接受下一次按下。上电时已按住的按键也会在消抖后触发。同时按多个方向时，按上、左、右、中、下的优先级只识别一个。

仅保留一个待处理事件，读取后清空；未读取时的新事件丢弃，因此业务应及时读取。

在主循环或后续 UI 业务中读取事件，接口不要从中断调用：

```c
driver_key_t key = driver_key_get_event();
if (key != DRIVER_KEY_NONE) {
    /* 根据 key 处理菜单等业务。 */
}
```

## 屏幕基础接口

CubeMX 生成的 `MX_GPIO_Init()`、`MX_DMA_Init()`、`MX_SPI3_Init()` 先完成外设初始化，之后 `app_ui_init()` 在控制定时器启动前初始化 ST7789 并等待 DMA 清黑屏；主循环首次调用 `app_ui_process()` 后异步绘制首页。屏幕驱动正常启动时不再反初始化 SPI，也不覆盖分频、通信方向或 NSS 配置。当前 `.ioc` 与 `Core/Src/spi.c` 使用 SPI3 4 分频（170 MHz / 4 = 42.5 MHz）、软件 NSS、禁用 NSS 脉冲，以及 PC10/PC12 的 Very High 输出速度；后续外设参数统一在 CubeMX 修改和生成。初始化失败返回 false，由现有主流程进入 `Error_Handler()`。运行时按键事件由 UI 消费，其他业务不应再次读取同一事件。

### UI 页面与操作

UI 按 240×320 竖屏重新布局：顶部使用 20×32 大标题，DIAGNOSTICS 完整显示；正文使用 12×16 抗锯齿 ASCII 字体。首页 STATUS 上半部为 ROLL、GYRO 两条大数值仪表，下半部为两组双列读数：MOTORS 中的 M1 FLY / M2 REAR 是两个电机的实际转速，HOST 中的 SERVO / REAR 是上位机舵机角度和后轮转速指令。首页六个读数均不显示单位；底部单独显示平衡请求及实际状态。ROLL 与 SERVO 从弧度换算为角度；GYRO 沿用现有驱动的角速度数据（换算为度每秒），不是新增积分角度。长数值自动使用较小字号，保留完整符号和数字；超出容量显示 OVR，无效或过期显示 --。菜单使用左侧选择标记和双行选中背景，名称、说明及右侧箭头独立排版。

视觉样式统一使用加粗标题与读数、10×16 辅助文字、暗色圆角分组和蓝色选中标记。双列数值之间保留独立间隙，诊断页的通信、控制、故障分别成组；底部操作提示左右对齐。圆角、字重和小字均由实际固件栅格器绘制，随 UI 带一起刷新，不需要全屏缓冲。

首页中键开启或关闭平衡请求，左键进入主菜单，右键进入诊断。右上角圆角状态块显示当前状态：绿色 `BALANCE` 表示正在平衡，灰色 `OFF` 表示当前未进入平衡（包括 STOP、ARMING 和 FAULT）。底部的 `BAL OFF/BAL ON` 与 `STOP/ARMING/BALANCE/FAULT` 使用和 ROLL、GYRO 相同的圆角双栏面板；面板底色分别为关闭灰色、等待黄色、运行绿色和故障红色，统一白字。HOST 区上移一行，与底部状态块之间保留 16 像素空隙。左下角不显示切换提示，右下角 `L:M R:D` 表示左键菜单、右键诊断。默认上电关闭；上电时按住中键不会触发启动，必须松开后重新按下。故障时中键仅复位，不会同时启动。诊断页左键或中键进入菜单，右键回首页。菜单结构如下：

```text
MENU
  Status
  Params
    Balance control
      Wheel speed -> Kp / Ki / Kd / Limit -> Edit
      Roll angle  -> Kp / Ki / Kd / Limit -> Edit
      Roll rate   -> Kp / Ki / Kd / Limit -> Edit
    Calibration
      Upright trim -> Edit
  Diagnostics
  Profiles
    Save to slot   -> Default / Slot 2 / ... / Slot 6
    Load from slot -> Default / Slot 2 / ... / Slot 6
```

浏览时上/下选择，中键或右键进入，左键返回。单项编辑时上/下增减，左/右切换步长（0.0001、0.001、0.01、0.1、1、10），中键将数值保留在草稿并返回。控制环和单项编辑页的 LIVE 区保留横滚角、动量轮转速反馈；编辑值右对齐高亮，下方显示单位、步长和修改前的值（Prev）。增益保持 SI 定义；转速环限幅显示 deg，倾角环限幅显示 deg/s，角速度环限幅显示 Nm。总倾角参考由独立的 `roll_reference_limit_rad` 限制。UI 增益/限幅输入范围为 0～999 显示单位，直立偏置为 ±180 deg；这些仅是数值编辑范围，不是经过实车验证的安全边界。

`DRAFT` 表示尚未保存的编辑。参数根页按类别组织，目前只放入已有功能：Balance control（平衡控制）和 Calibration（标定）。分类入口由 `categories` 表管理；未来新增参数的具体分类和内容待讨论后添加。各级返回会回到原父菜单和选中位置，切换类别不会丢失草稿。

共 6 个存档位：第一个 `Default` 为默认档，其余为 `Slot 2`～`Slot 6`。开机读取默认档，进入参数设置直接编辑当前配置。单项编辑、控制环及类别子菜单返回时只保留草稿；从参数根页按左键退出时，全部修改自动保存到默认档并应用，然后直接返回主菜单，不弹出选档或确认。没有编辑时直接返回，不进行写入；保存内容与原记录相同也不重复擦写。

独立的 Profiles（存档管理）入口提供 Save to slot 和 Load from slot。只有主动进入这两个选项才显示六个档位及 EMPTY/SAVED 状态。保存把当前已经生效的完整配置复制到指定档位，同时保持默认档同步，其他备用档不变；读取把所选记录保存为默认档并应用，源备用档及其他备用档不变，重启后继续使用读取的配置。空档读取只提示 EMPTY SLOT，不改变当前参数。档位列表按左键取消返回存档管理，不执行写入。

保存成功后统一应用三环参数及直立偏置并复位 PID 历史。保存及读取应用仅允许在 STOP 且没有新鲜运行请求时进行，并先提交关闭输出；保存期间抑制启动，Flash 操作保持中断开启。自动保存失败停留在参数根页、保留草稿并显示原因，停车或排除写入错误后再次按左键重试；手动存取失败留在档位列表，当前配置不变。未完成退出保存就直接断电，仍恢复上一次已保存值。

参数类型 `app_balance_tuning_t` 定义在 `app_balance.h`；UI 通过 `app_storage` 的快照、校验及整组应用接口访问参数。保存流程属于 `app_storage`，底层 Flash 属于 `driver_flash`，`app_control` 只提供 `app_control_begin_parameter_update()/end_parameter_update()` 启动互锁。正常状态切换统一清除 PID 历史，STOP 不再逐周期重新加载参数。独立的 `roll_reference_limit_rad` 限制总倾角参考，转速环 `output_limit` 仅限制倾角修正量。保护检查与故障位位于 `app_fault`，界面和调试读取 `app_fault_flags`。

### 参数掉电存储

`app_storage` 管理存档、版本及 CRC32，`driver_flash` 管理 Flash。链接脚本将程序区限制为 504 KiB，末尾 `0x0807E000`～`0x0807FFFF` 的 8 KiB 分成两块独立的 4 KiB 区域。每次将 6 档的完整快照写入另一块，回读校验成功后最后写入完成标记，旧块保留；启动选择序号最新且版本、CRC、参数有效的记录。记录损坏时回退到另一份，两份均无效或首次使用时保留代码默认参数。当前存储格式版本为 3，增加独立总倾角参考限幅；不加载旧版本，旧存档需重新配置和保存。

驱动按 DBANK 处理单 Bank 的 4 KiB 页与双 Bank 的 2 KiB 页，拒绝非 512 KiB 芯片和 Bank 重映射。读取中遇到不可纠正 ECC 错误时由受限 NMI 分支标记该记录无效，其余 NMI 仍沿用原处理。实际 Flash 时序、擦写中掉电及 ECC 恢复仍需上板验证；单 Bank 擦写可能暂时阻塞取指，所以仅停车保存。烧录固件时若执行全片擦除，存档也会被清除；保留存档需只擦写程序所在页，不能擦除末尾预留区。

诊断页分 LINKS、CONTROL、FAULTS 三个区：通信名称、年龄与状态各自对齐；控制区显示模式、电机使能/故障和上位机 RUN；故障区可同时容纳全部四种平衡故障，不覆盖底部导航。`--` 表示没有有效数据，`OLD` 表示已超时；失效数值显示 `--`，不会把旧命令继续显示为有效目标。上位机通信当前仍是占位实现，因此未收到数据时首页 HOST 两个字段显示 `--` 是预期行为。本地平衡启停和故障复位由首页中键调用控制 API，诊断页仅显示状态。

状态快照由 `config.h` 中的 `UI_PERIOD_MS` 控制，当前每 50 ms 更新一次（目标 20 Hz），按键操作立即更新目标页面。绘图只提交有变化的整条 240×16 UI 带，因此能擦除旧文字；主循环逐行推进 DMA，不在中断刷屏、不循环等待屏幕空闲。每条带支持三个独立定位/对齐的文字字段、分隔线与选中标记；普通字形为 12×16，标题和数值的 20×32 字形用两个连续 UI 带提交；任何一半失败都会重试。仅在任务完成且无错误后更新已显示缓存，切页期间未完成的旧任务会在之后被新内容覆盖。失败重试使用独立的 100 ms 间隔，不随刷新周期缩短；驱动若要求重新初始化，当前 UI 不自动重启屏幕，仍需重启设备。实际绘制完成速度取决于变化区域、栅格化和 DMA 调度，不等同于固定 20 帧全屏刷新。没有全屏像素缓冲，字体数据从 DejaVu Sans Mono 生成，许可声明保留在 `tft_graphics.h` 注释中。

已通过本地主机回归测试，覆盖命令过期、分类菜单逐层返回、退出自动保存默认档、独立手动存档和读取、空档及读取失败保持原配置、失败保留草稿、提交时状态变化、非法参数、角度转换、DMA 失败后重绘、切页擦除及毫秒计数回绕。模拟 Flash 测试还覆盖 6 档独立保存、默认档启动恢复、不变内容跳过擦写、各双字写入位置逐个中断、CRC/版本损坏回退和保存期间收到运行命令。实际按键手感、屏幕观感和刷新负载仍需上板验证。

所有显示接口位于 `driver_tft.h`，坐标从左上角 `(0, 0)` 开始，范围为 240×320，颜色使用 RGB565。UI 使用 `driver_tft_ui_strip()`，驱动复制完整带描述并验证各字段像素边界，每个字段最多 20 个字符；`part=0/1` 分别绘制大字形上、下半带。`driver_tft_ui_band()` 保留为旧整行接口的兼容包装。内部实现统一在 `tft_graphics.h`：旧 5×7 位图字库、抗锯齿 UI 字库和共享像素绘制函数。该头文件只由 TFT 驱动和主机预览包含，应用层仍只使用 `driver_tft.h`。旧的 `driver_tft_text*()` 保留给其他普通绘图调用。

| 接口 | 功能 |
| --- | --- |
| `driver_tft_clear(color)` | 全屏填色 |
| `driver_tft_fill_rect(x, y, w, h, color)` | 填充矩形，也用于局部擦除 |
| `driver_tft_pixel(x, y, color)` | 绘制一个点 |
| `driver_tft_line(x0, y0, x1, y1, color)` | 绘制直线，包含两端点 |
| `driver_tft_rect(x, y, w, h, color)` | 绘制一像素宽矩形边框 |
| `driver_tft_text(x, y, text, color)` | 黑底文字 |
| `driver_tft_text_bg(x, y, text, fg, bg)` | 指定文字色和背景色 |
| `driver_tft_process()` | 推进异步任务，已由 `app_ui_process()` 调用 |
| `driver_tft_busy()` | 是否还有未完成的绘图任务 |
| `driver_tft_failed()` | 最近一次已接受的任务是否失败 |

字体为固定 12×16 像素，支持空格、大小写英文、数字和可打印 ASCII 符号（32～126）。单行最多 20 个字符，实际容量取决于起始 x 坐标；不自动换行、不处理换行符，其他字节显示为 `?`。字库占用 475 字节 Flash；所有绘图共用一块 480 字节静态 DMA 缓冲，文字提交时复制到内部的 21 字节字符串缓冲，调用返回后可立即复用原字符串。无全屏缓冲、动态分配或第三方 GUI 依赖。

绘图接口返回 true 只表示任务已接受，不表示显示完成。一次只接受一个任务，没有队列；忙时返回 false，调用方应在后续主循环重试，不要循环等待。参数越界、宽高为零、空指针或整行放不下也返回 false。空闲时有效坐标上的空字符串是无操作，返回 true，不清除上次失败标志。文本覆盖整个字符格，但新字符串比旧字符串短时，需补空格或另行擦除剩余区域。

`busy()` 变为 false 后通过 `failed()` 判断结果；失败标志由下一次有效任务或成功进入初始化流程清除。传输失败会终止当前任务并释放片选，不自动重发，此时区域可能只更新了一部分。单个 DMA 块等待超过 100 ms 也会中止。只有 HAL 中止失败时才锁住后续绘图；再次调用屏幕初始化会先通过 HAL 反初始化 SPI，再调用 CubeMX 生成的 `MX_SPI3_Init()` 恢复外设，之后复位屏幕。恢复失败时不复用 DMA 缓冲。普通启动与屏幕重置不会重复配置 SPI3 和 DMA。

数字用 `snprintf` 格式化后显示即可（包含 `<stdio.h>` 和 `driver_tft.h`），例如：

```c
char text[21];
int rpm = 1200;
int length = snprintf(text, sizeof(text), "RPM: %6d", rpm);
if (length >= 0 && (size_t)length < sizeof(text)) {
    bool accepted = driver_tft_text(0U, 32U, text, TFT_GREEN);
    /* 忙时在后续主循环重试；提交后继续运行 app_ui_process()。 */
    (void)accepted;
}
```

当前链接使用 newlib-nano，未启用 `%f` 浮点格式化；显示小数可先换算成整数与小数部分再格式化。现阶段没有额外的数字/格式化封装。

所有像素使用 SPI3 TX DMA（DMA1 Channel4、Normal、字节对齐、低优先级）发送。SPI3 保持双线模式，屏幕只接 SCK/MOSI，不使用接收数据，HAL 负责清除 OVR。DMA 完成和 SPI3 错误中断的抢占优先级均为 12，低于控制定时器。全局回调在 `hal_callbacks.c` 分发，仅标记状态；`driver_tft_process()` 在主循环中准备像素、续传并收尾，每次最多启动一块 DMA。片选保持到当前区域发送完毕。

初始化仍有面板复位延时，并等待启动清屏完成。运行时像素传输不忙等；短命令/窗口设置仍使用 HAL 轮询 SPI（每次调用超时 2 ms），异常中止使用 HAL 的有限等待。主循环应频繁调用 `app_ui_process()`，禁止从控制中断调用绘图接口。42.5 MHz 下 240×320 RGB565 全屏像素的纯传输理论耗时约 28.9 ms，实际还包含窗口命令、栅格化和分块调度；DMA 释放 CPU，不会提高 SPI 线速。本次已通过主机初始化/绘图/恢复测试和固件编译，42.5 MHz 配置及 20 Hz 更新的实屏表现仍需上板验证。

## 已实现和待实现

当前保留的已验证基础是 ST7789 驱动的初始化和基础填充绘图。调试串口已实现 DMA 收发及基本错误恢复；五向按键已接入运行首页、多级参数菜单和诊断页，UI 已通过主机回归和固件编译，仍需上板验证。平衡算法已实现基础串级控制，默认输出零力矩，待机械参数确认后调参；电机和通信接口仍有占位实现。
