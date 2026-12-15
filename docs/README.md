# 文档中心

本目录汇总 NuistDynamics 动量轮平衡自行车 STM32G474 主控工程的全部技术文档、理论建模、实验分析与历史归档。

---

## 核心工程文档

| 文档 | 内容 |
| --- | --- |
| [《从零理解动量轮自平衡自行车》](handbook/intro/README.md) | 工程入门版，含十二章导读、教学实验、Python 运行说明和查阅资料 |
| [《动量轮自平衡自行车的建模、控制与实验验证》](handbook/README.md) | 完整技术版书稿，含模型推导、控制实现、实验评价、公开数据与复算脚本 |
| [系统物理原理与代码导读](principles.md) | 物理模型、三时间尺度、增量 LQR/观测器/平衡点估计分工、技术边界与源码导读 |
| [固件架构与开发说明](architecture.md) | 模块职责、500 Hz 调度链路、状态机、主动制动、Flash v18 存储与外设维护边界 |
| [FOC 接入与联调](guides/FOC_INTEGRATION.md) | 正常应用上板检查、经典 CAN v5 协议、参数总表与适用边界 |
| [FOC 独立台架测试与力矩标定](guides/FOC_CALIBRATION.md) | `APP_FOC_CURRENT_TEST=1` 单字节操作、六档激励、`foc_cal_v2` CSV 与 $K_t$ 标定 |
| [串口调试协议](guides/DEBUG_PROTOCOL.md) | 文本命令、故障现场、有限与连续采集 |
| [连续采集二进制协议](guides/DEBUG_BINARY.md) | NDB1 / NDB3 / NDX1 帧格式、CRC-32、schema 1～8 与配置 v17 字段定义 |

## 现行核心控制说明

| 文档 | 内容 |
| --- | --- |
| [增量 LQR 主平衡控制与反馈档位](control/LQR.md) | 离散增量 LQR 公式、响应/轮速倍率、`feedback_profile` 0/1/2/3（LQR172 / J1 / RF2 / D50）与 schema 8 审计 |
| [姿态观测器 (`gyro_hold_v4`)](control/OBSERVER.md) | 陀螺预测、受限创新校正、长期角度保持弱回靠与硬拒绝保护 |
| [平衡位置参考估计](control/EQUILIBRIUM_REFERENCE.md) | 角动量关系两级低通平衡点估计、小残差积分与力矩/余量约束 |
| [快扰动补偿与行进参考交接](control/FAST_BALANCE.md) | 有界快扰动补偿（`fast.profile` 0～3）与静止/行进参考平滑交接 |
| [飞轮余量监测与慢参考协调](control/MOMENTUM_REFERENCE.md) | 转速余量估计、趋势外推与慢参考增强协调 |

## 研究、实验与历史归档

| 入口 | 内容 |
| --- | --- |
| [控制研究与实验分析演进 (`studies/`)](studies/README.md) | 贯通 10-26 ～ 12-04 五个研发阶段的全部理论推导、系统辨识、控制器设计、实车分析报告与 15 张关键里程碑图表 |
| [历史方案与工程排障归档 (`archive/`)](archive/README.md) | 早期滤波/动态反馈/慢参考文档、阶段性辨识操作卡、重构与后轮排障记录 |

配套上位机工具与主机测试入口见 [`tools/README.md`](../tools/README.md) 和 [`tests/README.md`](../tests/README.md)。
