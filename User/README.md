# STM32G474 下位机控制框架

本工程是平衡自行车下位机的初版代码框架，目标平台为 STM32G474。RK3588 上位机负责视觉识别并通过通信下发运行命令、后轮电机速度和转向角；两个 FOC 驱动器负责动量轮和后轮电机的底层执行。本工程只负责下位机的外设驱动、整车控制流程和保护逻辑。

当前版本用于确定模块边界和调度流程。平衡控制已实现基础串级控制，尚未进行实车调参；通信协议、FDCAN 电机协议、舵机机械端点标定、按键和屏幕业务仍待完善，不能作为已完成的整车控制程序使用。

## 模块职责

| 模块 | 职责 |
| --- | --- |
| `app_control` | 整车状态机、运行许可、保护、两路电机协调、平衡算法调用、舵机输出 |
| `app_balance` | 平衡算法；输入姿态和动量轮速度，输出动量轮力矩 |
| `pid` | 基础 PID 计算、积分抗饱和和状态复位 |
| `app_ui` | 按键、屏幕和蜂鸣器的应用层处理；不直接修改整车状态 |
| `app_debug` | 可选 USART3 无线或 USART1 DAPLink 的 DMA 原始字节收发 |
| `driver_comm` | SPI1 从机与 RK3588 的通信接口；当前为空实现 |
| `driver_motor` | FDCAN1 上两个 FOC 的电机接口和反馈数据 |
| `driver_imu` | CH040 的 USART2 接口和复位控制 |
| `driver_servo` | TIM2_CH1 舵机 PWM 接口 |
| `driver_tft` | ST7789 屏幕驱动 |
| `driver_key` | 五向按键采样和消抖 |
| `driver_beep` | 蜂鸣器控制 |
| `app_task` | 预留的本地下位机策略模块，当前不参与控制流程 |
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
2. `app_ui_process()`：采样五向按键并消抖，推进屏幕 DMA 绘图任务；默认运行简单显示测试，尚无菜单，蜂鸣器业务待实现。
3. `app_control_publish_status()`：整理状态并写入 `driver_comm_status`。

TIM7 当前配置为 1 ms 周期，在中断回调中调用 `app_control_tick()`。控制中断负责状态转换、超时检查、平衡算法调用和执行器指令提交；不在其中解析通信、不刷屏、不进行阻塞式调试输出。

## 控制状态机

状态流转为：

```text
STOP → ARMING → BALANCE
  ↑       ↓         ↓
  └───────┴──── FAULT
```

- `STOP`：所有输出归零，并确保已经提交两路电机失能指令。
- `ARMING`：检查运行命令和 IMU 数据，分别提交两路电机使能指令，等待两个 FOC 都返回有效且已使能的反馈。
- `BALANCE`：检查命令、IMU 和两路电机反馈，调用 `app_balance_update()`，向动量轮下发力矩，向后轮下发 rpm 速度，向舵机下发转向角。
- `FAULT`：保持输出关闭，并在后续控制周期继续重试未成功提交的失能指令。

当前没有故障清除接口。`driver_comm` 为空实现时，命令 `valid` 保持为 false，系统会停留在 `STOP`。

两路电机在 `app_control` 中分别处理：使能提交、失能重试、反馈新鲜度、故障状态和 FOC 使能确认都不会通过一个合并状态代替。`driver_motor` 的接口仍使用电机 ID 参数，以便复用底层 CAN 发送和反馈解析代码。

## 数据和单位

### 上位机命令

`driver_comm_command_t` 保存最近一次有效的 RK3588 命令：

- `run`：运行请求。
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

`app_balance_update()` 的周期参数 `dt_ms` 使用毫秒，在算法内部转换成秒。当前由 TIM7 每 1 ms 调用一次，各环同频计算，通过增益使转速恢复慢于姿态恢复。

#### 基础串级控制

`app_balance.c` 实现动量轮转速 P → 车身倾角 P → 车身横滚角速度 PI，输出 N·m 力矩；电流环由外部 FOC 承担。三个全局变量 `app_balance_speed_pid`、`app_balance_roll_pid`、`app_balance_rate_pid` 保存参数与状态，在 `app_balance.h` 中声明。

`pid.c/.h` 提供 `pid_init()`、`pid_reset()`、`pid_update()`。`app_balance_init()` 通过三次 `pid_init()` 设置默认参数并清除历史状态。初始化后直接修改各环的 `.kp`、`.ki`、`.kd`、`.output_limit`，下一次计算即使用新值。请在控制停止时修改，避免与定时中断并发写入；`app_balance_reset()` 仅清除历史状态，保留参数，重新调用 `app_balance_init()` 则恢复默认参数。更新时传入误差与秒制周期，内部完成积分、误差微分和对称输出限幅，首次调用及复位后的首次调用不计算微分。

约定正横滚为右倾，动量轮正转方向与横滚正方向一致；正力矩使动量轮正向加速、车身向负方向加速。驱动层必须完成 IMU、编码器与力矩命令的方向映射。输入转速是相对车身的转速，算法加上横滚角速度得到绝对转速；当前假定动量轮直接安装在电机轴上，有减速机构时需先换算转速和力矩。

转速环和倾角环采用 P、角速度环采用 PI 时，忽略限幅的控制关系为：

```text
wheel_speed = relative_wheel_speed + roll_rate
roll_ref = target_roll_rad - app_balance_speed_pid.kp * wheel_speed
rate_ref = app_balance_roll_pid.kp * (roll_ref - roll)
rate_error = roll_rate - rate_ref
torque = app_balance_rate_pid.kp * rate_error + integral(app_balance_rate_pid.ki * rate_error)
```

`target_roll_rad` 是整车控制层持有的直立标定值，当前为零。转速目标固定为零；转速环输出的倾角修正限幅后与标定值相加，再限制总倾角参考。倾角环输出角速度参考，角速度环输出力矩，各自限幅。各环积分限制在本环输出上限内，饱和时阻止继续向饱和方向积分。横滚角速度直接取陀螺仪测量。

所有增益和力矩上限默认是零，正常输入时输出零力矩；参考限幅只是初始软件值，不是已验证的实车恢复边界。三个环的 `.output_limit` 单位依次是 rad、rad/s、N·m；转速环的上限也用于限制总倾角参考。先确认力矩方向和 FOC 实际能力，配置力矩上限，在保护架下保持 `app_balance_speed_pid.kp=0`、`app_balance_rate_pid.ki=0`，各环 Kd 和外环 Ki 也保持零，调好倾角与角速度 P 环，再逐渐加入较弱的转速反馈，最后按需加入角速度积分。该实现仅做固定力矩限幅，尚未实现飞轮超速保护、倾倒边界、随转速/母线电压变化的可用力矩约束及下游 FOC 饱和反馈。

STOP、重新进入 BALANCE 和进入 FAULT 时清除积分。空输入、非有限输入或零周期会复位并返回 NaN，`app_control` 检查后进入 CONTROL 故障。

可在主机运行 `python tests/test_app_balance.py`，需要 PATH 中有 GCC。测试在临时目录编译算法，通过全局变量设置测试参数，检查控制方向、参考限幅、积分抗饱和、复位、异常输入及理想模型下的恢复；不更改固件默认参数，也不代表实车稳定性验证。

IMU 加速度字段使用 m/s²，坐标约定为 X 向前、Y 向左、Z 向上。当前保存的是加速度计比力，未做重力补偿；驱动已解析 CH040 的 0x91 数据帧并进行 CRC 校验，将 RFU 轴转换为上述车体轴，实际安装方向仍需确认。连接的模块通过 `LOG VERSION` 确认为 CH040、固件 1.6.7；配置并复位验证后使用 USART2、921600、8N1，HI91 输出周期为 2 ms（500 Hz），配置已同步到 `.ioc`。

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

2026-10-20 上板检查：模块原配置查询结果为 460800、`HI91 ONTIME=2`（2 ms，即 500 Hz）；新版函数已返回 true，参数保存并复位后有效数据流仍正常。正常固件已移除一次性调用，避免每次开机重复写 Flash。最终运行期间 5009 ms 收到 2504 个 CRC 有效帧，约 499.9 Hz，屏幕 DMA 无错误。USART2 与 DMA1 Channel1 的抢占优先级统一为 3（已同步 `.ioc`），避免两个接收回调相互抢占、重入同一解析器而重复计帧。主机模拟测试可运行 `python tests/test_imu_config.py`，覆盖立即切换波特率、保存/复位、错误应答、设置不生效和接收失败等情况。

## 故障和输出提交

控制层将故障分为 IMU 超时、电机反馈超时、电机明确故障、上位机命令超时和本地控制输出提交失败。`driver_motor_*()`、`driver_servo_set_angle()` 返回 true 只表示本地指令已提交，不表示 FOC 或舵机已经完成动作，实际执行结果由反馈确认。

关闭输出时，先提交两路电机失能，再提交动量轮零力矩、后轮零速度和舵机中位。两路电机分别保存“使能命令已提交”的状态；某一路失能提交成功后不再重复发送，失败的一路由后续 STOP/FAULT 周期重试。

接收中断将来发布 IMU 或电机反馈时，应先在中断外解析出完整的局部数据，再在很短的临界区内一次性复制到对应全局结构体。这样控制中断不会读到同一组数据的一半新、一半旧；解析和耗时操作不能放进临界区。

## 调试串口

`config.h` 中的 `APP_DEBUG_UART` 选择调试串口：默认 `3U` 使用无线 USART3，改为 `1U` 并重新编译即可使用 DAPLink 有线 USART1。每次只使用一路、一套收发缓冲；无需修改业务调用，也不依赖另一路串口初始化成功。所有收发实现都在 `app_debug.c` 中，不封装波形、调参或命令协议。

CubeMX 目前仍保留两路外设配置，均为 115200、8N1。USART1 TX/RX 使用 DMA2 Channel3/4，USART3 TX/RX 使用 DMA2 Channel1/2。TX 为 Normal，RX 为 Circular；两路 UART 和四路 DMA 的 NVIC 抢占优先级统一为 6，低于 TIM7。`app_debug_init()` 仅启动所选串口的 DMA 接收，不会启动另一串口的调试收发。USART3 RTS 配置为上拉输入，低电平表示允许发送；当前 app_debug 尚未在发送前检查 RTS。UART3_CMD 已删除。

应用侧约定：完成 CubeMX UART/DMA 初始化后调用 `app_debug_init()`，成功后再收发；所有接口由主循环调用，保持中断开启，并传入有效指针。接口不重复检查这些前提。已有 `main.c` 负责初始化，之后按需调用发送或读取接口即可，无需额外的周期处理函数。接收在后台持续运行，`read()` 只是取走已收到的数据，不会等待新数据。

- `app_debug_write()` / `puts()` / `printf()`：单缓冲 DMA 发送。最多一次发送 512 字节，`printf` 最多输出 255 字节。发送前会复制数据，调用后可以立即复用原缓冲区。返回 true 表示 DMA 已启动，不代表对端收到；忙时返回 false，由调用方在后续主循环重试或丢弃本次输出，不要忙等。没有发送队列。
- `app_debug_read()`：从 512 字节环形缓冲中读取原始字节，返回实际长度，不追加字符串结束符。接收使用 256 字节循环 DMA，保留半满/满和 IDLE 通知，支持连续流和短数据；不解析命令。
- `app_debug_get_stats(&stats)`：填入接收丢字节数、UART 错误数、发送中止次数，以及当前可读字节数和收发状态，无返回值。统计逐项读取，不关中断，不保证全部字段属于同一时刻。

收发接口不再带端口参数，用法如下（分别在业务需要时调用，发送返回值由调用方处理）：

```c
bool sent = app_debug_write(data, size);
uint16_t received = app_debug_read(buffer, sizeof(buffer));
bool text_sent = app_debug_printf("count=%lu\r\n", (unsigned long)count);
```

接收缓冲满时保留旧数据、丢弃新数据并计数。UART 接收错误后，在接收中止完成回调中尝试一次非阻塞重启。若启动失败，统计中的 `rx_running` 为 false，可再次调用 `app_debug_init()` 重试；读写接口不附带重启操作。等待重启期间无法接收新数据；出错前已搬入环形缓冲的数据保留，尚未搬出的 DMA 数据可能丢失。DMA 错误会中止当前发送，可能已经发出部分字节，不自动重发。所选串口的 HAL 收发和中止调用统一由 `app_debug` 管理。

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

`APP_UI_KEY_TEST` 默认设为 `1U`，优先显示按键测试页：`LAST` 显示最近一次按下的 `UP/LEFT/RIGHT/CENTER/DOWN`，`COUNT` 显示累计按下次数，上电初始为 `NONE` 和 `0`。依次按五个方向确认映射；长按只增加一次，全部松开至少 20 ms 后再按应再增加一次。松开后保留上次方向，重启清零计数。屏幕忙时仍持续扫描和计数。将该宏改为 `0U` 可恢复 IMU 测试页，并保留按键事件供调用方读取。需上板确认五个方向和实际触点消抖效果。

## 屏幕基础接口

以下 IMU 和图形测试说明以 `APP_UI_KEY_TEST=0U` 为前提；关闭全部测试需要将三个测试宏均设为 `0U`。

`APP_UI_IMU_TEST` 默认设为 `1U`，优先显示 CH040 陀螺仪测试页，约每 200 ms 更新一次：`ROLL` 为横滚角（deg），`RATE` 为横滚角速度（deg/s），`AX/AY/AZ` 为车体坐标系加速度计比力（m/s²）；`AGE` 为采样时的数据年龄，`RX` 为最近有效帧的本机接收时间（ms）。`IMU: OK` 表示最近有效帧未超过 `IMU_TIMEOUT_MS`（20 ms），`WAIT DATA` 表示尚无有效帧，`TIMEOUT` 表示数据已过期，此时保留最后一次数值供排查。数值显示一位小数，每轮从同一份数据快照逐行异步绘制。

简单验证：静置时 `RATE` 应接近零，按约定安装且水平时 `AX/AY` 接近零、`AZ` 接近 +9.8；左右倾斜时观察 `ROLL`，转动时观察 `RATE`，`RX` 应持续增加。中断传感器数据后应显示 `TIMEOUT`。该页面仅用于观察接收数据，实际安装方向和传感器精度仍需实测确认。将 `APP_UI_IMU_TEST` 改为 `0U` 可恢复下面的图形测试；两个测试宏均为 `0U` 时仅显示项目名称。

`config.h` 的 `TFT_USE_DMA` 默认为 `1U`，使用 DMA 像素发送，测试标题为 `SPI DMA TEST`。设为 `0U` 可切换为轮询 SPI 对照，标题为 `SPI POLL TEST`。两者均使用双线 SPI 配置、相同的绘图任务和像素内容，只切换像素传输方式；轮询模式下 `driver_tft_process()` 每次最多同步发送 480 字节，绘图提交仍保持单任务接口。下面的 DMA 传输说明适用于 `TFT_USE_DMA=1U`。

`config.h` 中 `APP_UI_DISPLAY_TEST` 默认为 `1U`，上电自动运行 `app_ui.c` 内的简单显示测试：英文、数字、符号、蓝底白字、从左到右红绿蓝色块、白色横线、青色矩形框，以及每 500 ms 更新一次的六位计数。计数应持续变化，文字不应残留或闪烁。各项按 DMA 空闲状态依次提交，不使用延时等待；传输失败后测试停止，便于调试查看 `driver_tft_failed()`。将宏改为 `0U` 并重新编译即可关闭测试，仅保留项目名称。当前主流程需保持 `APP_CONTROL_ENABLE=1U` 才会调用 UI。

`app_ui_init()` 在控制定时器启动前初始化 ST7789，等待 DMA 清黑屏后提交 `NuistDynamics` 文字任务；文字由主循环异步绘制。初始化或提交失败会返回 false，由现有主流程进入 `Error_Handler()`；提交后的传输失败通过 `driver_tft_failed()` 查询，不会进入 `Error_Handler()`。当前不做参数页；关闭按键测试时，按键事件保留给调用方读取。

所有显示接口位于 `driver_tft.h`，坐标从左上角 `(0, 0)` 开始，范围为 240×320，颜色使用 RGB565。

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

`busy()` 变为 false 后通过 `failed()` 判断结果；失败标志由下一次有效任务或初始化清除。传输失败会终止当前任务并释放片选，不自动重发，此时区域可能只更新了一部分。单个 DMA 块等待超过 100 ms 也会中止；HAL 中止失败后拒绝新任务，需要重新初始化屏幕。初始化会重新配置 SPI3 和 DMA 通道。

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

所有像素使用 SPI3 TX DMA（DMA1 Channel4、Normal、字节对齐、低优先级）发送。SPI3 保持原来轮询驱动的双线模式，屏幕只接 SCK/MOSI，不使用接收数据，HAL 负责清除 OVR。DMA 完成和 SPI3 错误中断的抢占优先级均为 12，低于控制定时器。全局回调在 `hal_callbacks.c` 分发，仅标记状态；`driver_tft_process()` 在主循环中准备像素、续传并收尾，每次最多启动一块 DMA。片选保持到当前区域发送完毕。

初始化仍有面板复位延时，并等待启动清屏完成。运行时像素传输不忙等；短命令/窗口设置仍使用轮询 SPI（每次 HAL 调用超时 2 ms），异常中止使用 HAL 的有限等待。主循环应频繁调用 `app_ui_process()`，禁止从控制中断调用绘图接口。全屏纯传输理论耗时约 116 ms，实际还包含分块调度间隙；DMA 释放 CPU，不会提高 SPI 线速。本次上板对照已确认：轮询 SPI 与双线 SPI + DMA 均能正常显示测试画面，计数持续变化；此前切换单线模式的版本出现黑屏，因此保留双线配置。按键响应和长期持续运行仍需另行验证。

## 已实现和待实现

当前保留的已验证基础是 ST7789 驱动的初始化和基础填充绘图。调试串口已实现 DMA 收发及基本错误恢复，五向按键已实现低电平采样、消抖和单次按下事件，仍需上板验证。平衡算法已实现基础串级控制，默认输出零力矩，待机械参数确认后调参；电机和通信接口仍有占位实现。
