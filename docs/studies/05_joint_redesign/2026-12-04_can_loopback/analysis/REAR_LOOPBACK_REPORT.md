# 后轮 CAN 内部回环实测

2026-12-04，使用后轮下载器 BF448F064476，经 SWD 在当前 STM32G431 固件上测试。用户明确要求后轮本地 CAN 回环。

## 结果

**256/256 帧通过。** 标准 ID 逐帧变化，DLC 覆盖 0～8 字节，逐帧验证发送完成、接收 ID、DLC 与每个有效载荷字节。测试结束 ECR=0，PSR=0x708，发送/接收错误计数均为 0。

保持原位时序 NBTP=0x04040C02、CKDIV=1；使用 CCCR.MON+TEST 与 TEST.LBCK 内部回环，测试报文不发到外部 CAN 总线。CPU 在测试期间暂停；仅临时复位和配置 FDCAN 外设、写消息 RAM，没有写 Flash 或修改持久参数。

测试前检查电机 state=0、armed=0、TIM1.BDTR.MOE=0、PB6 输出低。完成后 reset halt + resume 重启原固件；恢复状态 state=0、armed=0、MOE=0、PB6 输出低。后续 rear_after_loopback.log 再次检查运行时 tick 和状态。

## 意义与边界

- 未发现后轮 CAN 控制核、TX/RX FIFO、消息 RAM 或本次回环收发路径故障。
- 恢复外部正常模式后立即再次读到 PSR=0x70B（ACK 错误）、ECR=0x10008（TEC=8、REC=0、CEL=1），RX FIFO 为空。原外部通信故障仍存在。
- 内部回环不经过外部收发器与 CANH/L，且收发共用本地时钟，因此不能证明收发器、接线、终端或实际时钟精度正常。
- 主板先前也是 256/256 帧通过。下一步重点检查后轮收发器电源/待机脚、两端线路波形、终端电阻和实际位宽，不应据本次结果重调平衡算法或盲目重烧相同固件。

脚本 rear_loopback.tcl 使用当前已通过 Flash 校验的后轮固件 RAM 符号地址，不能未经核实用于不同构建。证据：rear_loopback.log、rear_after_loopback.log。
