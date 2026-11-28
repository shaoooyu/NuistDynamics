# 2026-11-06 采集丢样定位与修复

主要问题在主控采集队列满：三组MCU dropped分别33779、31916、31422，占采样约36.9%。另外已发送但电脑未解码的样本115、105、124，约0.19%～0.23%。控制overruns=0，最长工作约52.7μs，日志缺样不等于控制丢周期。用户确认USART1 → DAPLink → USB → COM11。

BIN中233个CRC错误，多数损坏帧到下一帧头只有117～118字节，正常164字节，证实缺字节，不能仅归咎CSV解码，也不能单凭此断定DAPLink损坏。离线解码约56740样本/秒（空输出sink，未包含磁盘/串口调度），计算容量足够，未排除偶发接收停顿。

## 修复

driver_uart改为两个内部发送槽：一个DMA发送，一个主循环准备；UART完成回调立即续发已排队包。复制完成后才发布，防止覆盖DMA正在使用的缓冲。app_debug按空槽决定能否准备下一帧，END仍等待全部已接受包排空后释放。HAL暂时拒绝启动时保留包供主循环重试；中止的部分包不重传，仍统计tx_aborts。

原逻辑把准备/CRC与约1.78ms线缆发送串行执行，修复允许重叠。保持500Hz、schema5、164字节、921600和控制参数不变。额外RAM1040字节，总117056/131072（89.31%）；SPI测试关闭、USART1。实际吞吐和DAPLink能否承受连续82KB/s需上板验证，CRC未保证消失。

Debug已构建：FLASH203200字节，RAM117056字节。17组C测试通过，覆盖缓冲所有权、背压、回调续发、HAL重试、中止、回绕、schema5停止排空。Python回归108项（107通过、1历史样本跳过），检查器另行测试。固件未烧录。

产物：`build/Debug/NuistDynamics.hex`

SHA256：`86d1186952f7d496f3c28df3696da978a86880666829673bd5498d2937e61443`

## 上板操作

1. 停止平衡，结束并排空旧采集。按原流程烧录上述HEX，不主动全片擦除参数存储区。
2. 保持原DAPLink、USB口、921600不变，关闭其它占用COM11的软件，做同链路修复前后对照。
3. 工程根目录分别执行以下两组。第一组始终停机。第二组记录就绪后按原方式启动平衡，全程不推车、不注入激励。时限从脚本启动计；q/到时只结束采集，不停车。

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_capture_check record --name stopped --seconds 60
python tools/bike.py --port COM11 --out experiments/2026-11-6_capture_check record --name balance --seconds 60
python tools/check_capture_transport.py experiments/2026-11-6_capture_check
```

未使用--set，不修改参数。保留两组csv/bin/quality/config/run。检查器只读BIN，不打开串口；显示MCU丢样、传输缺样、CRC和控制超时，严格完整无损才pass=true，失败退出码1。

## 根据结果推进

- 两组MCU dropped=0、CRC=0、pass=true：再做180秒平衡长测，通过后恢复短推试验。
- MCU丢样消失但CRC仍在：检查DAPLink/USB/USART1链路。先可靠短USB线、电脑直连口、避免Hub；若仍丢字节，用能稳定921600的3.3V USB-UART接同一USART1 TX/RX/GND对照，避免两个发送器同时驱动MCU RX，不接5V供电。替换命令--port为新端口。
- MCU仍大量丢样：把新BIN和quality交回继续定位主循环准备时间/发送吞吐。只扩大缓冲不能解决长期产出高于消费。暂不做profile激励。
- 停机通过、平衡失败：是负载相关证据，需区分UI/CAN调度、桥接吞吐与干扰，不能直接认定电机干扰。

不要仅改PC波特率；板端不变会造成不匹配。普通250Hz流为schema1，缺少完整动态状态，本轮未用降采样替代修复。之前文档“单DMA缓冲、提交即启动”的描述已由双槽接受/排空语义取代。
