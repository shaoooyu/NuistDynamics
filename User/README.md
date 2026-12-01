# 固件开发说明

本文说明当前源码的职责、数据和接口。上板步骤见 [FOC 接入与联调](FOC_INTEGRATION.md)，命令和 CSV 定义见 [调试协议](DEBUG.md)，项目构建入口见 [根 README](../README.md)。数值配置以 [config.h](config.h) 和实际加载参数为准。

2026-11-04 新增 [profile 21 同次幅值对照](AMPLITUDE_BLOCK_IDENTIFICATION.md)：0.55 Hz，6-A → 18-A → 18-B → 6-B mN·m，348 秒；配套分幅值分析与采集校验。保持当前动态参数，使用 `--profile 21 --dynamic on --seconds 600`。

2026-11-04 新增 [固定 K100 动态角速度反馈](DYNAMIC_FEEDBACK.md)：off/shadow/on、默认 off，配套 NDB2/schema 4 采集与控制公式核验。SPI 测试默认关闭，当前工程直接构建正常平衡固件。

2026-11-03 新增 [同次平衡内低频相位分段辨识](PHASE_BLOCK_IDENTIFICATION.md)：profile 17–20，0.55/0.7 Hz、6 mN·m、184 s，含背景和 AB/BA 相位对照；先测 17/18。已通过主机验证及 ARM Debug 构建，未烧录。

2026-11-02 新增 [8 Hz 反馈滤波与双频辨识操作](RATE_FILTER.md)：默认 off，可用 off/shadow/on 切换；schema 3 同时记录原始/滤波角速度，profile 13–16 补充 1.6/2.2 Hz 激励。

## 模块职责

| 模块 | 职责 |
| --- | --- |
| `app_control` | 本地初始化/启停请求、状态机、执行器提交、参数更新互锁 |
| `app_fault` | IMU/动量轮检查、非有限力矩检查、故障位锁存 |
| `app_balance`、`pid` | 三环控制、参数副本、限幅与积分抗饱和 |
| `app_storage`、`driver_flash` | 参数快照、校验、应用、六档存储及底层 Flash |
| `app_debug` | 命令、事件历史、首次故障、串口输出调度 |
| `app_capture` | 有限/连续采集共用缓冲、CSV 格式化、持续性能统计 |
| `app_ui`、`driver_key`、`driver_tft` | 菜单、启停交互、按键和异步屏幕绘制 |
| `driver_imu` | CH040 UART DMA、组帧/CRC、姿态发布 |
| `driver_motor`、`foc_can_feedback` | 飞轮和后轮的 CAN 握手、反馈、控制输出与停止确认 |
| `app_foc_test` | 与正常应用互斥的独立 FOC 台架模式 |
| `driver_uart` | 所选调试串口的 DMA 字节收发，不解释命令 |
| `driver_servo` | TIM2_CH1 舵机输出 |
| `driver_comm` | RK3588 SPI1 传输、命令快照与超时处理 |
| `hal_callbacks` | 唯一一组 HAL 全局回调，按外设分发 |
| `app_task`、`driver_beep` | 策略/蜂鸣器预留，尚未构成完整业务 |

## 初始化与调度

正常应用在 CubeMX 初始化完成后，依次初始化 UART、调试、采集、IMU、电机、舵机、通信和 UI，再初始化控制与参数存档，最后启动 TIM7。驱动初始化短路失败会进入 `Error_Handler()`。`driver_imu_configure_once()` 不在正常启动链路中。

| 路径 | 工作 |
| --- | --- |
| 主循环 | `driver_comm_process` → `app_ui_process` → `app_control_publish_status` → `app_debug_process` |
| TIM7，每 2 ms | 调试/采集 begin → `app_control_tick` → `driver_motor_tick` → 调试/采集 end |
| IMU/CAN 接收中断 | 解析完整记录，在短临界区发布快照；控制读取最近一次完整数据 |

TIM7 优先级 1，IMU UART/DMA 为 3，调试 UART/DMA 为 6，屏幕为 12。控制中断不刷屏、不格式化 CSV、不等待串口。IMU 与控制均以 500 Hz 为目标但不同步，重复读取同一帧是可能的。TIM7 周期与 `CONTROL_PERIOD_MS` 必须一起修改。

### 应用状态

| 状态 / 数值 | 行为与退出 |
| --- | --- |
| STOP / 0 | 操作员停止时先主动制动飞轮，再关闭输出并确认；显式 INIT 或启动请求推进下一步 |
| ARMING / 1 | 检查姿态/反馈，ARM 后等待零电流回执和通电确认；就绪才进入 BALANCE |
| BALANCE / 2 | 保护检查、平衡计算、动量轮输出；取消请求回 STOP，异常进 FAULT |
| FAULT / 3 | 单纯超速自动制动，停稳后关闭输出；其他故障停机，显式清故障后才可再启动 |
| PREPARING / 4 | 显式 FOC INIT；成功回 STOP，不自动进入平衡 |

`app_control_balance_requested()` 只是请求状态，不等于实际 BALANCE。控制请求返回枚举，应以 `== APP_REQUEST_OK` 判断受理，不能当旧式 bool 使用。驱动返回“提交成功”也不等于物理动作完成。STOP 必须结合新鲜的输出关闭反馈判断。

上位机 `run` 只负责后轮支路，不负责本地平衡启停。通信超时让后轮/舵机支路归零，不直接退出本地平衡；后轮关闭失败也不阻塞动量轮的停止流程。

## 数据、方向与控制器

| 数据 | 内部单位/来源 |
| --- | --- |
| 倾角、角速度 | rad、rad/s；CH040 的 `eul[1]` 与 `-gyr[0]` 由度制转换 |
| 动量轮反馈 | 电机轴 rpm；控制入口转换为相对角速度 rad/s |
| 算法输出 | 飞轮力矩命令 N·m；不是实测力矩 |
| CAN 电流、电压 | 线上 Iq 为 2 mA/LSB；应用/CSV 为 mA，Vq/Vbus 为 mV |
| 舵机、后轮目标 | rad、轴 rpm；上位机实际线缆协议尚未定义 |

不要仅用“左/右倾”文字推导符号。应检查倾角增加时映射角速度为正，正轮力矩使轮子沿正向加速、车身受到相反反作用。`MOTOR_REACTION_SIGN` 同时映射目标 Iq 与轮速，原始协议反馈保留 FOC 轴符号。当前直接驱动假设下，算法用相对轮速加车身角速度近似绝对轮速。

三环由通用 PID 实现，未限幅且各环仅用 P 时为：

```text
wheel_speed = relative_wheel_speed + roll_rate
roll_ref = upright_rad - speed_kp * wheel_speed
rate_ref = roll_kp * (roll_ref - roll)
torque = rate_kp * (roll_rate - rate_ref)
```

代码实际对每环和总倾角参考限幅；I/D 非零时还包含对应项。速度环输出为倾角修正，角度环输出为角速度参考，角速度环输出力矩。三个增益组默认均为零，输出限幅依次为 3°、0.5 rad/s 和 `MOTOR_TORQUE_LIMIT_NM`；总倾角参考独立限制在 IMU 零点 ±3°，不是围绕 upright 的额外 ±3°。

参数由 `app_storage_get_tuning()` 取得快照，`app_storage_apply_tuning()` 整组应用，`app_storage_save()` 存档。`app_balance_configure()` 保存自己的参数副本并初始化 PID；`app_balance_reset()` 只清运行历史。不要绕过接口改三个全局 PID 的内部值。空/非有限输入或零周期返回 NaN，控制层据此进入 CONTROL 故障。

目前没有随转速/母线电压更新的可用力矩模型，也没有将下游 FOC 饱和反馈用于抗饱和。现有数据和完整三状态分析见 [2026-10-31 研究报告](../docs/research/balance_theory_20261031/report.md)，其中实验参数不能直接替代源码默认值。

增量 LQR 支持 OFF、SHADOW 和 ON，并提供轮速反馈与响应倍率。实际参考可由旧慢积分或平衡位置观测器提供。快扰动补偿和行进交接各有独立模式。出厂时 LQR、平衡位置参考、快补偿和行进交接均关闭。 [LQR](LQR.md) · [平衡位置参考](EQUILIBRIUM_REFERENCE.md) · [快扰动补偿与行进交接](FAST_BALANCE.md)

## 参数界面与存储

首页左键进入菜单、右键进入诊断；长按中键 1 秒请求启动，短按请求飞轮快速制动并停止平衡。关闭平衡使用同一制动流程；制动期间按住中键不会在制动结束后自动启动。单纯超速时自动制动，中键不会中断或延长制动；停稳关闭输出后短按清故障，必须松开后重新长按才可能启动。上电已按住、从菜单进入首页后继续按住均不会触发启动。

飞轮超速保护取转速绝对值，达到阈值触发；默认及驱动硬上限以 `config.h` 的 `WHEEL_TRIP_SPEED_RPM` 为准，当前为 3000 rpm。主动制动沿当前转速反方向输出电流，上限为运行限流的一半（25 A），低于 300 rpm 线性减小；新鲜反馈连续 100 ms 保持在 ±5 rpm 内后关闭输出。制动使用已有 CAN 电流斜率字段：反馈电流仍与转速同向、还在加速时，以 250 A/s（`MOTOR_BRAKE_RELEASE_MA_S`）快速撤掉驱动电流；反馈电流为零或已与转速反向时，以 50 A/s（`MOTOR_BRAKE_IQ_SLEW_MA_S`）建立制动力，从零达到 25 A 约需 0.5 秒。目标电流始终取转速反方向且不超过 25 A，快速撤力期间也不改变目标限幅。判据使用原始 FOC 电流/转速轴，不受安装方向映射影响；反馈延迟可能使快速斜率短暂越过零电流，随后切回 50 A/s。正常平衡仍使用原来的电流响应。制动最长 8 秒，CAN、反馈、ACK 或电机故障仍直接停机。正常停止和单纯超速均使用现有电流会话，禁止为制动重新 ARM 高速滑行的飞轮。制动未完成时不能启动平衡或写参数。

主控达到配置的超速门限（默认 3000 rpm）时，若当前电流会话及反馈正常且飞轮转速绝对值仍低于 4000 rpm，会撤销平衡请求、锁存故障并沿用该会话主动制动。主控制动截止值 `MOTOR_BRAKE_TRIP_RPM` 为 4000 rpm，必须高于超速触发值 `WHEEL_TRIP_SPEED_RPM`，否则编译报错；达到 4000 rpm 时请求停桥。飞轮 G431 另用本地编码器在 4000 rpm 独立关断。停稳后主控仍停留在 FAULT，短按中键清故障，松开后再长按启动。持续按住或重复按键不会恢复平衡或延长制动时限。若电流会话已断开，中键不会在高速重新使能。FOC 自身故障、对齐丢失或 CAN/反馈/ACK 异常直接停机。FOC 锁存故障后需清故障并重新 INIT。

STOP 后旧力矩帧被 FOC 拒绝可能留下 REJECTED 标志；已确认输出关闭时，该标志不代表校准失效，不因此发送远端 CLEAR。反馈过期或轮速无效时等待重试，保留已有校准；运行中的拒绝指令仍触发故障保护。

从 MENU 进入 CONTROL，可浏览 Dynamic、Three-loop PID、Reference、Limits、Draft 和 Restore default。各字段使用界面显示的单位和步长。中键确认当前编辑到草稿，从 CONTROL 根页按左键应用草稿并保存到槽 0。成功显示 `CONTROL SAVED`，应用失败时保留草稿。串口使用同一组参数和校验规则，命令见 [调试协议](DEBUG.md)。

槽 0 是开机恢复档，PROFILE 的 Save/Load 操作使用备用槽 1～5。Save 将当前参数复制到指定备用槽。Load 将该槽的参数应用并写入槽 0。空档提示 `EMPTY SLOT`。存取和参数应用要求 STOP、无启动请求、确认输出关闭，并结束和排空活动采集。

配置协议为 v17（66 个字段）。Flash 布局 v18 使用 CRC32 和完成标记，交替写入末尾两个 4 KiB 区域（0x0807E000～0x0807FFFF），每份记录包含六个槽。启动选最新有效记录，两份都无效时使用源码默认值。固件可读取 Flash v5～v17，按旧布局的有效字段迁移。Flash v13 的平衡参考字段恢复为默认 OFF，v16 保留原字段并补 `fast.profile=0`，v17 保留原字段并补 `lqr.feedback_profile=0`。v5～v8 的旧默认 2000 rpm 门限迁移到 `WHEEL_TRIP_SPEED_RPM`。启动读取阶段仅迁移 RAM 副本，显式保存时写入新版。`driver_flash` 处理 DBANK 页差异，拒绝非 512 KiB 芯片和 Bank 重映射。

Flash 擦写可能阻塞取指，只在停车时进行；全片擦除会清掉存档。存储的中断写入/CRC 回退有主机测试，真实掉电与 ECC 行为需硬件验证。

## 外设维护

### CH040

USART2 当前为 921600、8N1，HI91 目标输出 500 Hz。0x91 帧校验 CRC 和数值后发布，角速度直接取陀螺仪。当前映射是 Pitch `eul[1]`、`-gyr[0]`，不加减 180°；直立偏置用于机械直立点微调，仍应在实车核对方向与安装。

一次性配置接口 `driver_imu_configure_once()` 只在 `driver_imu_init()` 之后、TIM7 启动之前调用，并保持中断开启。USART2 起始波特率要匹配传感器当前值。接口暂停输出和 DMA、设置 `LOG HI91 ONTIME 0.002` 与 `SERIALCONFIG 921600`、切换 MCU 波特率、查询后 `SAVECONFIG`，PA1 拉低 150 ms 复位，再检查一秒内 CRC 有效帧率为 475～525 Hz。

本板 2026-10-20 曾完成该配置，5009 ms 收到 2504 帧，约 499.9 Hz。正常固件不重复调用。配置成功后移除临时调用并保持 `.ioc`/USART2 的启动配置一致；返回 false 可能已有部分设置生效，应先确认实际波特率。该接口有阻塞等待，不在控制运行或中断中调用，也不使用旧 CH100 的 AT 指令。

### 调试 UART

默认 `APP_DEBUG_UART=1` 选择 USART1（921600、8N1），`3` 选择 USART3（921600、8N1）。只启动所选通道。USART3 TX/RX 为 DMA2 Channel1/2，USART1 为 Channel3/4，TX Normal、RX Circular。USART3 RTS 当前虽为输入，发送前尚未检查它。

`driver_uart_write/puts/printf` 复制数据后启动 DMA，忙时返回 false，没有发送队列和自动重传；write 上限 512 字节，printf 格式化上限 255 字节。`read` 取原始字节、不补 NUL；RX 使用 256 字节 DMA 和 512 字节软件环形缓冲，满时丢新字节。接口仅由主循环在中断开启时调用；所选通道的 HAL 收发/中止统一归驱动管理。

921600、8N1 的满速输入下，512 字节约 5.56 ms 即可填满，256 字节 DMA 半块约 1.39 ms 到达；必须结合实际主循环和中断延迟评估接收余量，不能沿用 115200 的旧时限。软件计数不能统计所有 DMA 覆盖。RX 错误后尝试一次异步重启，失败时 `rx_running=false`；TX 错误可能已发出部分字节。`get_stats` 逐项读取，不是严格同一时刻的快照。

### 按键与屏幕

按键低有效、内部上拉：上 PD8、左 PB14、右 PB13、中 PB15、下 PB12。扫描由 UI 主循环推进，消抖 20 ms，中键长按 1000 ms，只保留一个待消费事件。其他业务不要再次读取 UI 已消费的事件。

ST7789 使用 SPI3 TX DMA（DMA1 Channel4），240×320、RGB565。当前 SPI 分频 4，标称 42.5 MHz，配置统一由 CubeMX 管理。UI 以 50 ms 快照更新变化区域，主循环推进异步绘制；控制中断不调用绘图接口。

`driver_tft_ui_strip()` 复制字段描述，`driver_tft_text*()` 等基础绘图接口见 [driver_tft.h](driver_tft.h)。任务返回 true 仅表示已接受；一次一个任务、无队列，忙时下轮重试，`busy=false` 后看 `failed`。内部用扫描线缓冲，无全屏帧缓冲。DMA 错误或超时可能只更新部分区域；初始化包含复位/清屏等待。

UI 的字库和栅格函数位于 `tft_graphics.h`，只由驱动和主机预览包含。GNU 构建已启用 newlib-nano 浮点 printf 以支持 CSV；UI 数字有自己的格式化实现，不能据旧文档推断全工程不支持 `%f`。

## 维护边界

HAL 同名全局回调只定义一次，在 `hal_callbacks.c` 增加分发。解析后发布完整局部快照，临界区只做必要复制；不要在关中断区格式化、等待发送或轮询 SysTick。主机测试入口见 [tests/README.md](../tests/README.md)，模拟测试不替代传感器、CAN、Flash 和屏幕实机验证。
