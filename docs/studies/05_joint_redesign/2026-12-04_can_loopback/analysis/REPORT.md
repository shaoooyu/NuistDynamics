# 主板CAN内部回环实测

2026-12-04，CMSIS-DAP/SWD，STM32G474 FDCAN1。未烧写Flash，未更改参数，未请求电机INIT/ARM/启动。通过调试器暂停CPU、临时配置CAN内部回环，完成后复位并恢复原固件；串口确认最终为STOP、requested=0、torque_nm=0。

## 结果

- 内部回环256/256帧通过，标准ID变化，DLC覆盖0～8字节；逐帧检查发送完成、接收ID、DLC和全部有效载荷字节。
- 回环使用进入测试时的NBTP=0x04040C02与CKDIV=1；CCCR.TEST=1、MON=1、TEST.LBCK=1，测试数据不发送到外部CAN。
- 回环结束ECR=0，PSR=0x708；无发送/接收错误。覆盖CAN控制核、发送/接收FIFO和消息RAM，**不覆盖收发器、GPIO物理通道、接线、终端电阻和外部节点**。
- 初始状态CCCR=1、ECR=0xF8、PSR=0x7E7，Bus-Off=1，TEC=248、REC=0。LEC=7为没有新错误记录，不能据此确定最初错误类型。
- 恢复原程序后首次停止快照在494ms，原因TX_TIMEOUT；PSR=0x77B，LEC=3即ACK错误，ECR=0x80即TEC=128、REC=0。随后主控仍在STOP下重试停止报文，约29.6秒时反应轮rx_valid=0、rx_bad=0；后轮诊断link=UNSEEN、rx=0。can_errors是固件累计事件数，不是TEC。
- IMU和串口仍有正常数据。没有自动清故障或启动电机。

结论：本次内部回环未发现主控FDCAN核或消息RAM故障；外部正常模式没有获得ACK，且两个电机节点都未见反馈。不能凭内部回环认定收发器完好。协议ID/应用版本不匹配一般不会让一个正常且同速率的CAN节点拒绝物理层ACK，因此优先查节点供电、共同CAN链路、收发器模式与波特率。

下一步：确认实际电机驱动板也已供电（不仅主板USB），核对CANH/CANL/公共地；断电后量CANH到CANL总线等效电阻，两端各120Ω时应约60Ω；再核对双方实际CAN速率。如仍无ACK，用示波器检查主板PA12/TXD、CANH/L、PA11/RXD的对应波形。本报告未进行外部回环或主动驱动测试。

证据：initial.log、loopback.log、after.log、status.log。loopback.tcl为实测脚本，read_status.py仅查询状态。第一次reset run后调试目标仍停住，随后after.tcl显式resume，串口状态证明原固件已恢复运行。
