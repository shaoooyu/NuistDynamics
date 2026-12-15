# NuistDynamics 动量轮平衡自行车

STM32G474 主控嵌入式控制工程，面向动量轮自平衡自行车比赛项目。主控以 **500 Hz（2 ms）** 周期完成 CH040 姿态采集、姿态预测-校正观测、增量 LQR 动量轮平衡控制、平衡位置参考与快扰动补偿、经典 CAN v5 双电机（飞轮 + 后轮）FOC 接口、本地按键/ST7789 屏幕调参、Flash v18 六档参数存储及高速二进制遥测采集。

---

**工程入门版**　[《从零理解动量轮自平衡自行车》](docs/handbook/intro/README.md) 从一次实车挂载讲起，沿十二章学习建模、反馈与实验评价，配有 [31 组教学实验](docs/handbook/intro/experiments.md)。

**完整技术版**　[《动量轮自平衡自行车的建模、控制与实验验证》](docs/handbook/README.md) 从横滚动力学推到实车闭环，附六章推导、[实验数据说明](docs/handbook/public-data/README.md)和[复算方法](docs/handbook/full/B_计算与实验复现索引.md)。

## 系统架构与控制主线

```mermaid
flowchart LR
    IMU["CH040 IMU<br/>USART2 921600 / 500 Hz"] --> OBS["姿态观测器<br/>gyro_hold_v4"]
    IMU --> LP8["8 Hz 角速度低通"]
    IMU --> OMEGA["绝对轮速<br/>w = 飞轮相对速度 + 原始 q"]
    CAN_FW["经典 CAN 1 Mbps v5<br/>飞轮 FOC 反馈 (缓存)"] --> OMEGA
    CAN_RW["经典 CAN 1 Mbps v5<br/>后轮 FOC 反馈"] --> MOVE["行进偏置估计<br/>双圈均值 / 参考交接"]
    OBS --> EQ["平衡位置估计 &<br/>有界快扰动补偿"]
    OMEGA --> EQ
    MOVE --> EQ
    OBS --> LQR["增量 LQR 主反馈<br/>500 Hz (profile 0~3)"]
    LP8 --> LQR
    OMEGA --> LQR
    EQ --> LQR
    LQR --> CAN_TX["力矩 -> Iq 指令<br/>主动制动 & 超速保护"]
    CAN_TX --> FOC["G431 FOC 驱动板"]
    LQR -. "500 Hz NDB3 / NDX1" .-> UART["调试串口 DMA<br/>tools/bike.py & 分析套件"]
```

### 核心工程特性
- **多代控制架构完整闭环**：无有效 Flash 存档时默认运行三环 P 控制（`0.000035` / `11.765` / `8.5`，I/D 为 0），可通过 Flash 配置或串口切换至 500 Hz 离散增量 LQR 主反馈（支持 `LQR172` / `J1` / `RF2` / `D50` 四个主反馈档位），配套 `gyro_hold_v4` 姿态观测器、角动量平衡位置观测器（`equilibrium`）、有界快扰动补偿（`fast`）与行进参考交接。
- **双端软件超速保护与飞轮主动制动**：在电流会话与反馈健康前提下，主控软件超速门限 3000 rpm 自动触发两段斜率主动制动（最高 25 A；反馈电流与转速同向时 250 A/s 撤力，否则 50 A/s 建力），主控 4000 rpm 截止与 FOC 本地编码器 4000 rpm 关断形成双端软件保护（注意二者均为软件判据且共用编码器，独立硬件急停/吸能边界见 [FOC 接入与联调](docs/guides/FOC_INTEGRATION.md)）。
- **高可靠持久化与遥测**：配置协议 v17（66 字段）、Flash v18 双区交替写入 + CRC32 校验与 v5～v17 历史版本自动迁移；双槽 DMA 传输 500 Hz 二进制遥测（NDB3 / schema 8 + NDX1 旁路）与离线公式审计。
- **主机端完整仿真与回归测试**：无需连接硬件即可在 PC 上编译运行 **31 组 C 行为测试** 与 **190 项 Python 协议/CLI/分析测试**。

---

## 快速开始

### 1. 构建 STM32 固件

需要 CMake 3.22+、Ninja 及 PATH 中的 `arm-none-eabi-*` 工具链，在仓库根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
# Release 同理：cmake --preset Release; cmake --build --preset Release
```

默认输出位于 `build/Debug/NuistDynamics.elf` 与 `.hex`。构建成功不等于已经烧录。

- **运行模式**：[`User/config.h`](User/config.h) 中 `APP_FOC_CURRENT_TEST` 选择正常应用（`0`，默认）或独立 FOC 台架标定（`1`）。
- **辨识开关**：`APP_IDENTIFICATION_ENABLE`（`1` 启用小激励系统辨识，`0` 编译关闭辨识激励与记录命令）。
- **默认电流边界**：正常应用 CAN v5 源码限流 50 A（按 `MOTOR_IQ_MA_PER_NM=31250` 对应名义力矩上限 1.6 N·m），独立台架标定 4 A；具体参数总表与适用边界见 [FOC 接入与联调](docs/guides/FOC_INTEGRATION.md)。

### 2. 运行主机回归测试（无需硬件）

需要主机 `gcc`、Python 3.10+、NumPy 和 Matplotlib：

```powershell
python -m pip install numpy matplotlib
python -X utf8 tests/run_refactor_tests.py
```

其他专项回归入口（平衡参考/快补偿、飞轮主动制动）见 [`tests/README.md`](tests/README.md)。

---

## 文档导航

完整目录见 [文档中心 (`docs/README.md`)](docs/README.md)：

| 主题 | 文档入口 |
| --- | --- |
| 工程入门版与教学实验 | [从第一章读起](docs/handbook/intro/01_一辆不会轻易倒下的自行车.md) · [十二章目录](docs/handbook/intro/README.md#contents) · [运行说明](docs/handbook/intro/python/README.md) |
| 完整技术版书稿与实验复算 | [书稿目录](docs/handbook/full/README.md) · [公开数据](docs/handbook/public-data/README.md) |
| 系统物理原理与控制思想导读 | [系统物理原理与代码导读](docs/principles.md) |
| 固件架构、调度、状态机与存储 | [固件架构与开发说明](docs/architecture.md) |
| 上板联调、FOC 接入与参数总表 | [FOC 接入与联调](docs/guides/FOC_INTEGRATION.md) |
| 独立 FOC 台架与力矩常数标定 | [FOC 独立台架测试与力矩标定](docs/guides/FOC_CALIBRATION.md) |
| 串口命令与二进制遥测协议 | [串口调试协议](docs/guides/DEBUG_PROTOCOL.md) · [二进制采集协议](docs/guides/DEBUG_BINARY.md) |
| 现行核心控制算法 | [增量 LQR](docs/control/LQR.md) · [姿态观测器](docs/control/OBSERVER.md) · [平衡位置参考](docs/control/EQUILIBRIUM_REFERENCE.md) · [快扰动补偿](docs/control/FAST_BALANCE.md) · [飞轮余量监测](docs/control/MOMENTUM_REFERENCE.md) |
| 控制研究与实验演进（10-26 ～ 12-04） | [五阶段研究与实验总览 (`docs/studies/`)](docs/studies/README.md) |
| 上位机工具与主机测试 | [上位机工具 (`tools/`)](tools/README.md) · [命令行助手 (`BIKE_CLI.md`)](tools/BIKE_CLI.md) · [主机回归测试 (`tests/`)](tests/README.md) |
| 历史方案与排障记录 | [历史归档 (`docs/archive/`)](docs/archive/README.md) |

---

## 目录结构

| 目录 | 说明 |
| --- | --- |
| [`Core/`](Core/)、[`Drivers/`](Drivers/)、[`cmake/`](cmake/) | STM32CubeMX 外设初始化、ST HAL 库与 ARM CMake 工具链配置 |
| [`User/`](User/) | STM32G474 主控应用、控制算法与外设驱动源码 |
| [`tools/`](tools/) | Python 上位机 CLI（`bike.py`）、NDB 二进制解码器与离线分析脚本 |
| [`tests/`](tests/) | C + Python 主机仿真、驱动替身与协议/控制回归测试套件 |
| [`docs/`](docs/) | 架构文档、联调协议、核心控制说明、理论研究、实验分析归档与历史记录 |
| `experiments/`（本地忽略） | 原始实车二进制/CSV 采集数据包（约 8.5 GB，不入库；全周期研究与实验分析已归档至 `docs/studies/`） |
| `build/`（本地忽略） | 固件构建输出与主机测试临时可执行产物 |
