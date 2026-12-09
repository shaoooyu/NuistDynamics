# 后轮完整诊断：主控发起和导出（2026-11-12）

这版解决采集操作必须依赖后轮运行中 UART 的问题。后轮仍在本地每 4 ms 记录一条、最多 512 条；主控通过经典 CAN 发起采集，停车后逐包读取，再经主控调试串口输出。固定负载下卡顿原因尚待新日志确认。

## 固件与参数

需要更新主控 STM32G474 和后轮节点 1 STM32G431；飞轮不用更新。后轮 `FOCCFG` 为 `rear-foc-diag-v11 tuning=rear-load-v17`。主控 `info` 增加 `rear_trace_protocol=1`。

保持 1 毫欧采样电阻、20 倍放大、21:1 母线分压、50 A 命令限流与 60 A 相电流保护。FOC 控制算法文件与上一版字节一致，Kp 0.03 A/rpm、Ki 0.16..0.64 A/rpm/s、测速带宽 400 rad/s；本次不靠改变增益来解释或掩盖停顿。

## 操作（只使用主控调试串口）

921600、8N1、文本命令、CRLF；逐条发送并等待回复。

1. 完成正常的后轮 `rear init`。通过 `rear status` 确认 `prepared=1 stopped=1`，INIT 的机械校准条件仍同之前。
2. 发 `rear trace start`。必须等到 `rear_trace=started`，开头的通用 `result=ok` 只是命令受理。记录器会等运行后开始采样，不会启动电机。
3. 发 `rear speed 30 3000`，按原来的固定负载测试 30 rpm，3 秒到期自动停机。也可在采满约 2.1 秒后发 `rear stop`。
4. 停机后发 `rear trace status`，应显示 `state=2 samples=512 readable=1`。提前停机/故障时允许少于 512 条。
5. 发 `rear trace fetch`，保存从 `OK SPEEDTRACE source=rear_can` 到 `OK SPEEDTRACE END` 的完整文本。传输需要数秒，期间可操作 STOP，但不要重新启动、INIT 或重新采集。

START 也可在已运行的后轮速度模式下使用，采集约 2.1 秒后停机再 fetch。START 自动关闭后轮 FOCAUTO，运行中不打印记录内容。主控在 fetch 时只缓存头部和一条样本，不会额外占用 12 KiB 的主控 RAM。旧的 `capture rear` 仍是 10 ms CAN 缓存记录，不等同于本接口。

`output cancel` 中止主控取回/输出；不停止电机，不清除后轮已保存的记录，也不撤销已发出的 START。可以再次 fetch。重新 INIT/重启会使记录失效，新的 START 替换旧记录。

常见错误：`REAR_STOP_FIRST`/`STOP_AND_CAPTURE_FIRST` 表示仍运行或还未冻结；`CAN_TIMEOUT` 表示 250 ms 内没收到有效应答，需确认两端均烧录新固件；`CAPTURE_CHANGED` 表示读取途中发生 INIT/新 START。没有正常 END 的导出视为不完整，可停车后重新 fetch。

## 输出格式

沿用后轮 SPEEDTRACE 文本：

`index,t_ms,encoder,rpm_x10,target_x10,i_ma,cmd_ma,ref_ma,iq_ma,id_ma,adc_age_ms`

`t_ms` 是后轮时钟；encoder 是原始计数，方向以 edir 为准；速度单位 0.1 rpm；电流内部量化为 10 mA，文本已还原到 mA。END 附 samples 和 CRC32。CRC 覆盖 11 个头字段以及所有 24 字节点的小端二进制编码（IEEE CRC32，与 zlib.crc32 一致），用于核对导出完整性；CAN 本身另有硬件帧 CRC。

## 协议 v1 与时序

不改变现有控制协议 v4。使用扩展经典帧：请求 0x212（既有 rear SETUP ID），响应 0x294（新增 rear feedback+3）。8 字节请求为 `70 01 token:u16 word:u16 generation:u16`，均小端。

- word=0xfffe：状态；响应 value 高 16 位为 generation，低 10 位 samples，位 10..11 state，位 12 readable，位 13 supported。
- word=0xffff：START。要求 generation 匹配最近状态；响应 value 为新 generation。相同 token/旧 generation 重试返回首次结果，不会重新清空记录。
- word=0..10：头部 supported,state,samples,capacity,period_ms,readable,cpr,zero,limit_ma,fault,edir。
- word=11..3082：点数据，每点 6 个 uint32；布局与 BLDC_SpeedTracePoint 一致。
- 响应为 `token:u16 word:u16 value:u32`。错误 word=0xfffd，value：1 不支持，2 忙，3 未停车/冻结，4 批次改变，5 越界，6 START 被拒绝，7 版本错误，8 主控超时。

主控每次仅一个请求，30 ms 未应答重试，250 ms 总期限。按 token/word 拒绝旧帧/错位帧；开始导出和最后 END 前核对批次、计数与可读状态；数据读取每字均核对 generation。后轮不会通过诊断续期电机控制看门狗、改变目标或 ARM。普通反馈优先于诊断响应，主控正常控制/STOP 优先于诊断请求，诊断发送不改正常命令周期/ACK 统计。

## 验证

- 两端固件成功编译；无板上烧录或实际负载验证。
- 后轮真实 C 控制/协议在 Cortex-M4 仿真中验证 512 点逐字节一致、START 幂等重试、错误批次/越界/未冻结拒绝、坏帧、响应重试、运行中发起保持目标和看门狗、正常反馈优先。
- 主控真实驱动测试验证错 token/word 丢弃、重试、超时不锁存电机故障、诊断应答不能确认 STOP；双电机运行时保持原控制发送频率。
- 主控真实控制台完整导出 512 点，覆盖负电流、编码器回绕、串口背压、异常中断与取消；独立 Python 重组 CSV 校验 CRC32。
- 主控 23 组 C 套件/变体及 Python 120 项测试（1 项跳过）通过。后轮 CAN 速度 261 项、CAN 通用 411 项/26000 电流帧、控制台后轮 6952 项/飞轮 6736 项通过。采样 STOP 竞态和 PWM deadline 回归通过。

仿真不代表真实 CAN 时延或中断周期；需要此次主控导出的实际固定负载日志继续定位。
