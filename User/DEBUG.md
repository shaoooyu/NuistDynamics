# 调试控制台与有限采集（CAN v4）

适用于正常应用 APP_FOC_CURRENT_TEST=0。当前控制台协议为 2，CAN 协议为 4，有限 CSV 为 debug_v3。默认 USART3 为 921600、8N1，选择 APP_DEBUG_UART=1 时改用 USART1（115200）。独立标定使用 [FOC 测试](FOC_CURRENT_TEST.md) 的单字节命令，不与这里混用。

## 命令与状态

正常应用使用完整行命令，附加 CR/LF；旧 i/c/l/s/x 不再是采集指令。逐条等待回复，可用 @数字 关联请求。accepted 仅表示受理，完成情况看实际状态和事件。

| 命令 | 用途 |
| --- | --- |
| help / info | 命令列表、控制台/CAN 版本、配置 |
| status / check | 完整状态快照 / 启动条件 |
| motor init | 显式初始化，成功回 STOP |
| balance start / balance stop | 请求启动 / 撤销请求并停止 |
| fault show / fault clear / fault forget | 首次故障 / 清运行故障 / 满足条件后删除现场 |
| log show / log clear | 事件历史 / 清事件 |
| log follow on/off / log level info/warn/error | 订阅和输出过滤 |
| capture control / capture imu / capture long | 512 周期 / 512 个新 IMU 帧 / 每 10 周期瞬时采样 |
| capture status / capture stop | 状态 / 提前冻结，不停止电机 |
| capture fetch / capture clear | 重导冻结记录 / 清记录 |
| output cancel | 取消当前输出，保留有限采集和独立故障 |

完整 status 的 FOC 行输出 Iq、Vq/Vbus、限流及回执；Vq 是限幅后电压指令，Vbus 是 ADC 母线电压，非带电或过期数据只作为缓存。STOP 不等于已确认失能，仍需 stopped=1；输出关闭不代表机械轴静止。初始化和清故障流程见 [FOC 接入说明](FOC_INTEGRATION.md)。

回复/事件/状态/故障/帮助前缀依次为 # R / # E / # S / # F / # H。一次只有一个批量输出；结束为 result=end，冲突为 OUTPUT_BUSY。日志为 64 条 RAM 环形历史，首次故障在控制清零前单独冻结；log clear、fault clear 不删除该现场。掉电不保留。

## 有限采集与电气字段

capture control → 等 capture status 为 ready → capture fetch。control 为 500 Hz、约 1.024 s；long 为 50 Hz、约 10.24 s，未抗混叠。采满不自动导出，可多次 fetch；取消的残缺导出与下一次完整导出应分开保存。

每条采样 84 字节，512 条约 42 KiB。头部为 debug_v3、can_protocol=4，记录实际控制参数；行末增加 vq_mv、vbus_mv，总计 25 列。Iq 在缓冲中使用 2 mA 单位，导出恢复为 mA，支持当前 50 A 配置，不以 int16 mA 截断。v4 不再上报 Id，CAN 累计诊断和握手阶段改从 status/故障现场读取。

```text
tick,ms,cycles,period_cycles,work_cycles,imu_seq,imu_age_cycles,motor_age_ms,mode,faults,flags,roll_rad,rate_rad_s,wheel_rpm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,foc_status,ilimit_ma,tx_seq,ack_seq,vq_mv,vbus_mv
```

姿态/角速度使用 rad、rad/s，轮速 rpm，力矩 N·m，电流 mA，电压 mV。目标和反馈不严格同步；功率关闭或反馈过期时电气量不能当作当前测量。FOC 状态 bit6 为速度有效、bit7 为带电；采样 flags 的 bit0～7 另表 IMU有效、电机有效、IMU新鲜、电机新鲜、电机使能、电机故障、新IMU、本周期执行平衡。

work_cycles 覆盖控制和电机调用，不含外围采样钩子；DWT 差值按 uint32 处理，170 MHz 下约 25.3 s 回绕。采集、导出、停止采集都不代替 balance stop。电脑解析工具和主机测试当前在本地提供，不随本次驱动提交。
