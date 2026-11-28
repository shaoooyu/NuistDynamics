# 独立 FOC 台架测试

适用于 `APP_FOC_CURRENT_TEST=1`，与正常应用互斥，不启动平衡控制、IMU 或屏幕。CAN v5 帧布局和同步电压选项见 [FOC 接入说明](FOC_INTEGRATION.md)；本页维护单字节操作，CSV 和力矩计算见 [标定方法](FOC_TORQUE_CALIBRATION.md)。

## 模式与连接

在 [config.h](config.h) 设置模式后，在工程根目录执行 `cmake --preset Debug`、`cmake --build --preset Debug` 并烧录。Debug/Release 遵循该宏；当前源码默认是正常应用 0，台架结束后恢复 0 并重新构建烧录。

独立标定限流 `FOC_TEST_ILIMIT_MA=4000`，不跟随正常应用的 50 A 设置。FOC 端必须使用协议 v5，并核对实际校准、运行限流和采样保护配置。INIT 使用 FOC 自身校准流程，历史配套版本可能输出 8 A，4 A 运行限流不能约束 INIT。

先断电连接单块 FOC 的经典 CAN 总线。主控默认调试口 USART3 为 **921600、8N1**；若切换 `APP_DEBUG_UART=1` 则 USART1 为 115200。关闭自动重复发送，台架模式不要粘贴正常应用行命令或说明文字。

FDCAN1 参数由 CubeMX 管理：PCLK1 170 MHz、ClockDivider /2、NominalPrescaler=5、TimeSeg1=13、TimeSeg2=3、SJW=3，经典标准帧、关闭自动重发。应用只设置过滤/通知并启动 CAN，不重新初始化外设参数。

## 一次测试

1. 固定车架/电机机壳，给转轴留出运动空间，先准备 FOC，再复位主控。**上电自动 QUERY → INIT**，无需串口触发；成功应为 `state=idle reason=init_ok sent=0`、phase=0、limit=4000、fault=0。启动提示标识 `CAN 1M STD v5`。
2. 等机械接近静止，选择 `1..6`，看到档位反馈后再单独发送 `g`。默认档位 1。新 ARM 确认须有有效速度且绝对值 ≤5 rpm，之后才开始分段目标。
3. 执行零电流基线 → 激励 → 带电零电流观察 → STOP，正常结束为 `state=done reason=completed stop_tx=1 stop_ok=1`。stop_tx 表示总线 ACK，stop_ok 表示新反馈确认输出关闭，都不代表机械已静止。
4. 等自动 CSV 完整输出至 `# foc_cal_end samples=...`，保存到实验批次 raw/。等机械接近静止后再选档/运行。正常 STOP 保留对齐，下一次无需重复 INIT；CLEAR 或 FOC 复位后，`g` 可能重新 INIT。

| 单字节 | 动作 |
| --- | --- |
| `i` | 单独 QUERY → INIT，成功保持 idle，不 ARM |
| `1..6` | 仅选档，不运行 |
| `g` | QUERY → 必要时 INIT → ARM → 分段试验 → STOP → CSV |
| `s` / `!` | 普通 STOP / 锁存 ESTOP，保留更早故障 |
| `c` | QUERY 新序号后 CLEAR，成功 idle，不自动运行 |
| `?` | 状态与选定档位 |
| `d` | 空闲时重导上一轮 CSV，不运行电机 |

| 档位 | 激励电流 | 激励时长 |
| --- | ---: | ---: |
| 1（默认） | +3 A | 500 ms |
| 2 | +4 A | 500 ms |
| 3 | +4 A | 1000 ms |
| 4 | −3 A | 500 ms |
| 5 | −4 A | 500 ms |
| 6 | −4 A | 1000 ms |

各档都有 300 ms 零电流基线、2000 ms 带电零电流观察，目标每 2 ms 更新，斜坡为 0；0 A 仍保持使能，不是主动锁轴或 STOP。不要在尚有明显正转时直接切负档。

忙碌/导出期间选档和启动不排队。同批接收优先 STOP/ESTOP，其次 c、i、选档，最后 g；`2g` 同批只选档。重复 g 不延长试验。STOP/ESTOP 在运行和导出期间仍受理。数据保留至下一轮实际试验或复位，重导另存完整文件。

## 截止与排障

| 检查/原因 | 当前实现 |
| --- | --- |
| INIT / 普通设置截止 | 32 s / 1 s；与正常应用的 40 s INIT 不同 |
| 设置阶段心跳 | 100 ms 内须有新完整反馈 |
| 运行反馈/序号推进 | 50 ms 期限；一次硬件 TX 最长 4 ms，控制调度间隔不超过 10 ms |
| `start_speed_invalid_or_moving` | ARM 后速度无效或绝对值 >5 rpm，不开始目标流 |
| `baseline_moving` / `speed_invalid` / `overspeed` | 基线移动、运行速度无效或达到 ±300 rpm |
| `capture_full` | 2048 样本满即冻结并急停，不覆盖旧数据 |
| `stop_feedback_timeout` | 发出停止后未取得新输出关闭确认，不能判成功 |

异常在完整反馈接收时锁存，后续正常反馈不覆盖；下一控制周期停止，不等待观察段结束。停止确认失败仍导出现场，stop_ok=0 的数据不能作为合格标定。CAN/主控串口错误锁存后需排查并复位主控。

setup 为操作/结果/序号，INIT=1、ARM=2、CLEAR=3，成功结果为 3。rx 是完整快照数，age 是该快照年龄；速度是编码器/PLL 估计，不代表实际力矩带宽。FOC 状态 bit6 为速度有效，bit7 为带电，停止后的电气量可能仅是缓存。

历史配套 FOC 的故障码 10/11/13/14/15 分别用于校准/时序/目标超时/急停/CAN，具体定义仍需对应当前 FOC 固件；CAN 不包含全部校准失败细节。CLEAR 可能清掉对端 TRIP，应先保存现场。ARM 的单次 CAN 重置兼容窗口见 [接入说明](FOC_INTEGRATION.md)，不代表任意 CAN 错误都可忽略。

## 维护与记录

`app_foc_test_init` 只启动 CAN、安排准备，返回成功不等于 init_ok；TIM7 的 `app_foc_test_tick` 消费请求并推进设置/激励/停止，接收中断发布完整反馈和标定样本，主循环输出状态与冻结 CSV。请求意图和握手状态分开，主循环不直接发送 CAN。

2026-10-26 的旧固件完成了低速六档与正负 4 A 重复性测试，见 [实验记录](../experiments/2026-10-26_torque/notes.md)。它不能替代当前协议、整车参数和机械配置的验收。主机测试命令见 [tests/README.md](../tests/README.md)。
