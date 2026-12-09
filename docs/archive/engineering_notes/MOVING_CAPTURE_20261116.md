# 500 Hz 平衡与低频行进联合采集

新增 `bike.py record --moving`。主数据保持原有 schema 5/6/7、500 Hz、164 字节 NDB3 帧；IMU 不增加字段，控制参数与电机控制周期不改变。联合采集支持显式后轮命令，不自动启动平衡、后轮或激励。

## 操作

先编译并烧录本次固件，车辆处于 STOP，运行：

```powershell
python "D:/shaoy/Desktop/NuistDynamics/NuistDynamics/tools/bike.py" --port COM11 --out "D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-16_moving_balance_next" record --moving --name R03_20rpm_stop_balance_on --seconds 240
```

等 `Recording ready`，使用现有车辆控制启动平衡。静止约 60 s → 后轮设定 20 rpm 行进 40～60 s → 后轮设为 0 rpm、继续保持平衡 40～60 s → 最后停止平衡。后轮设为 0 rpm 是速度环调零；`rear stop` 是关闭后轮功率级，两者不同。场地不足时缩短行进段，不为凑时长转弯。

控制台输入 `m forward`、`m rear_zero`、`m accidental_touch` 等可添加标签。标签可中文，1～120 字符；发送到主控的是数字 marker ID，文字写入 `.markers.jsonl`。只有成功收到事件 6 才有主控时间证据；文字文件中的主机时间只是请求时间。主控标记表示接收到指令，不代表真实接触时刻。

`q` 或 Ctrl+C 停止采集并排空，**不关闭平衡或后轮**。Enter 不启动激励。`--moving` 不与 `--profile` 同用；旧辨识命令不加 `--moving` 即保持原行为。只有一个电脑程序占用 COM11。

## 采集期间控制后轮（2026-11-18）

在同一个采集窗口逐行输入，按 Enter 发送。需要已经烧录支持 `rear speed` 的主控固件；本次只修改电脑脚本，无需因此重新烧录。后轮 INIT 仍在采集前按原方法完成。

| 命令 | 作用 |
|---|---|
| `rear speed 20` | 启动后轮或把运行目标改为20 rpm，持续运行 |
| `rear speed 30` | 运行中改为30 rpm，无需先停止 |
| `rear speed 20 40000` | 目标20 rpm，从受理起运行40000 ms后关闭后轮 |
| `rear speed` | 查询目标、速度模式、ready及continuous状态 |
| `rear status` | 查询实际反馈、enabled、fault等状态 |
| `rear speed 0` | 保持速度控制，目标设为0 rpm |
| `rear stop` | 关闭后轮，保留正在进行的飞轮平衡 |

转速为FOC轴rpm，支持负值；范围由主控校验。可选时长为1～600000 ms，省略表示持续运行。`rear speed 0`与`rear stop`含义不同。

除显式`rear stop`外，命令须等待`Recording ready`，且采集尚未进入收尾。提前输入的速度命令直接拒绝，不会排队在稍后自动启动。`rear stop`在准备和排空阶段仍可发送。普通采集或辨识模式不开放此入口，也不支持任意串口命令透传。

窗口显示请求ID和主控原始回复。`accepted=1`仅表示受理，通过`rear status`及实际速度遥测确认运行结果。两秒未收到回复会标记“执行未确认”，不自动重发；迟到回复会继续匹配原请求。结束采集时尚未回复的命令也不会记为成功。所有回复沿用现有混合二进制解码，不另开串口、不阻塞等待回复。

20→30→20测试：静止平衡60 s后输入`rear speed 20`，40 s后输入`rear speed 30`，再40 s后输入`rear speed 20`，再40 s后输入`rear stop`，继续平衡40 s。每个命令到相应时刻再输入；不要一次粘贴全部命令。最后按原方式停止平衡，用`q`收尾记录。退出采集本身不会关闭后轮或平衡。

## 输出

每次自动生成唯一时间戳前缀，不覆盖已有文件：

- `.csv`：原有 500 Hz 主数据。
- `.motion.csv`：20 Hz 后轮目标/实际 rpm、转向指令、有效标志、反馈年龄。
- `.slow.csv`：10 Hz 慢参考实际补偿角、滤波飞轮角速度、安静计时、状态位。
- `.events.csv`：主控时间的目标/状态变化与人工标记。
- `.markers.jsonl`：人工标记 ID 与文字对应关系。
- `.commands.jsonl`：显式后轮命令、请求ID、主机相对时间、回复及未确认事件。它不是实际动作发生的主控时间；准确运行时序看`.motion.csv`与`.events.csv`。`.quality.json`中另有`rear_commands`最终状态。
- `.bin`：完整原始字节流；`.config.json`、`.run.json`、`.quality.json` 保留配置、运行信息和质量。
- `analysis/<本次前缀>_overview.svg`：自动同步概览图，不作为性能评分。主数据保留 50 ms 窗口内极值用于绘图，原始文件不降采样。

采集前检查磁盘余量，按 450 kB/s 加 32 MiB 保守估算所需空间；采集中每 10 s 显示已收样本、观测到的 tick 缺失比例、CRC 错误、最长主数据间隔与辅助记录数量。存在尾部缺失时，以最终 quality 报告为准。

单独重放原始 BIN 时，选一个新输出文件名：

```powershell
python "D:/shaoy/Desktop/NuistDynamics/NuistDynamics/tools/debug_binary.py" "完整原始文件路径.bin" --moving --output "新的输出路径.csv"
python "D:/shaoy/Desktop/NuistDynamics/NuistDynamics/tools/moving_overview.py" "新的输出路径.csv"
```

## 字段含义

所有辅助样本使用主控 `tick` 和 `ms`。相对采集首个控制周期的时间为 `(tick−1)×0.002 s`。后轮与转向事件在下一个控制采样点观察到变化，分辨率为 2 ms；不是 FOC 实际执行确认。主控开机毫秒计数会回绕，跨回绕长记录使用 tick 对齐。

后轮目标是最后成功提交 CAN 的速度目标，实际值来自 CAN 反馈缓存；两者均为 **FOC 轴 rpm**，不是轮胎线速度。目标数值不能单独表明电机当前启用，必须结合使能/速度模式位。旧反馈不被伪造为新反馈，年龄一直增加。

当前 `driver_servo` 只有输出接口，`driver_comm` 是主机指令入口；没有实测转向角源。`steer_command_rad` 仅表示接收到的主机指令，不等于应用后的舵机角或车轮角；`steer_actual_rad` 为 NaN、实际角有效位为 0。不以零填充缺失。以后接入角传感器时必须一起补充其测量时间/年龄并升级辅助协议语义。

motion flags：

| 位值 | 含义 |
|---:|---|
| 1 | 存在后轮反馈缓存 |
| 2 | 缓存中的速度值有效，有限数值 |
| 4 | 曾提交速度指令且当前驱动诊断为速度模式，目标字段有效 |
| 8 | 后轮 enabled |
| 16 | 主机转向指令存在且为有限数值 |
| 32 | 实测转向角有效；本版始终为 0 |
| 64 | 后轮反馈年龄不超过配置的 `MOTOR_REAR_FEEDBACK_TIMEOUT_MS`（本版 80 ms） |

后轮目标/实际、转向指令/实测无效时对应数值为 NaN。`steer_command_age_ms` 是主机指令接收年龄，不是角传感器年龄。概览图只画新鲜且有效的后轮实际速度。

slow flags 沿用 `APP_SLOW_*`：VALID=1、ON=2、UPDATING=4、IDENT=8、MOTION=16、SATURATION=32、SETTLING=64、LIMIT=128、SLEW=256。必须有 VALID 才解释数值；10 Hz 快照不能重建每个 2 ms 的积分状态。

事件列为 `tick,ms,event,a,b,c`：

| event | a | b | c |
|---:|---|---|---|
| 1 后轮目标/速度模式/使能变化 | 目标 float32 的 uint32 位模式 | motion flags | 最后 CAN 指令序号 |
| 2 主机转向指令变化 | 角度 float32 位模式 | motion flags | 0 |
| 3 慢参考状态变化 | 新状态 | 旧状态 | 0 |
| 4 平衡模式变化 | 新模式 | 旧模式 | 故障位 |
| 6 人工标记 | marker ID | 0 | 0 |

事件整体最多 10 条/每 500 个控制 tick 的窗口；超出计入 `events_suppressed`，周期快照继续。人工标记若被限速/队列拒绝，返回 `MARK_REJECTED`，不会伪报成功。此限速意味着不能把事件文件当作完整的每次门控切换日志；500 Hz 主模式字段和低频状态用于交叉核对。

配置修改在现有控制接口中本来就禁止于采集中执行；本次继续保留该约束。采集前配置经读回与文件头核对，不允许文件头过期后继续改参。没有新增运行中改参接口。

## 传输与质量约束

NDX1 固定 64 字节：magic 4，version u8=1，type u8，payload size u16，sequence u32，payload 与零填充，末尾 CRC32/ISO-HDLC。与 NDB3 共用传输序号，所有整数小端。类型 6 motion：`<IIffIIffI`、36 字节；7 slow：`<IIfffI`、24 字节；8 event：`<6I`、24 字节；9 AUX_END：`<4I`、16 字节，依次为 produced/sent/dropped/events_suppressed。

普通主 BEGIN/END 保持原格式。在首个样本前发送 `# moving_v1` 元数据；正常结束先排空两个队列，发送 AUX_END，再发送普通 END。普通 END 的样本计数仅指 500 Hz 主数据。

新增队列 32 项，满时丢新记录并计数，不阻塞控制，不覆盖未发记录。UART 接收发送成功后才推进消费指针。主数据和辅助帧轮流获得发送机会；丢失、CRC、队列溢出、事件抑制、缺失 AUX_END 都不能被标为完整无损。即时取消会统计未发辅助记录为 dropped。

常态线速：164×500＋64×(20＋10)=**83,920 B/s**；事件满额时约 **84,560 B/s**。921600 baud、8N1 理论容量 92,160 B/s，占 **91.1% / 91.8%**，尚不含偶发回复和启动元数据。实际 USB/串口链路是否持续可靠需要首次短记录验证；不能用理论预算替代实测。

## 本地验证入口

`python -X utf8 tests/run_moving_tests.py`：真实 C 编码/控制台与 Python 解码回归。旧总入口依赖本分支缺失的可选 `comm_policy.c`；此入口仅在没有使用该策略的控制台 fixture 中关闭对应可选假实现，不替换车辆代码。

测试覆盖 500/20/10 Hz 频率、无意外电机启动、记录停止后平衡保持、过期与无效后轮数据、人工标记、拥塞丢弃、取消、混合帧碎片读取、CRC 损坏后恢复、辅助结束帧缺失、重放、SVG 输出和不覆盖文件。
