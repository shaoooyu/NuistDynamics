# NuistDynamics 动量轮平衡自行车

比赛用 STM32G474 控制工程。主控完成 CH040 姿态采集、动量轮平衡控制、经典 CAN FOC 接口、按键屏幕、参数存储和调试采集；控制周期为 2 ms（500 Hz）。RK3588 通信和后轮驱动目前仍是预留接口。

## 从哪里开始

| 任务 | 入口 |
| --- | --- |
| 理解代码、调度、外设和参数存储 | [固件开发说明](User/README.md) |
| 正常应用上板、启停和首次方向检查 | [FOC 接入与联调](User/FOC_INTEGRATION.md) |
| 串口命令、故障现场、有限/连续采集 | [调试协议](User/DEBUG.md) |
| 独立 FOC 台架测试 | [测试操作](User/FOC_CURRENT_TEST.md) |
| 从电流与转速估算力矩常数 | [标定方法](User/FOC_TORQUE_CALIBRATION.md) |
| 电脑采集、画图、对比 | [工具说明](tools/README.md) |
| 查找实验数据、结论和复算入口 | [实验索引](experiments/README.md) |
| 控制理论、硬件对比和历史估算 | [研究索引](docs/research/README.md) |
| 运行本地主机测试 | [测试说明](tests/README.md) |

`tests/`、`tools/`、`experiments/`、`docs/` 目前受本地忽略规则影响，新克隆不保证包含这些入口。Git 跟踪范围待单独整理，本次只更新文档。

## 构建与模式

需要 CMake 3.22+、Ninja，以及 PATH 中的 ARM GNU 工具链 `arm-none-eabi-*`。在工程根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

默认 GNU 构建输出 `build/Debug/NuistDynamics.elf` 和 `.hex`。Release 使用同名 Release preset。烧录使用本机调试器配置，构建成功不等于已经烧录。

[User/config.h](User/config.h) 的 `APP_FOC_CURRENT_TEST` 选择模式：`0` 为带菜单的正常应用，`1` 为独立标定。改后必须重新构建、烧录；独立标定上电会自动准备 FOC，正常应用需显式选择 FOC INIT。

小激励辨识由 `User/config.h` 的 `APP_IDENTIFICATION_ENABLE` 控制：调试采集时设为 `1`，比赛固件可设为 `0` 重新构建，此时辨识激励和 schema=2 辨识采集均关闭，普通平衡控制不变。

2026-10-31 文档按当前源码核对：正常应用、CAN v4、运行限流 50000 mA（50 A），按现有换算系数计算软件力矩上限为 1.6 N·m；独立标定使用 4 A。**这些是源码设置，不是已经验证的整车额定能力。** 参数总表及适用边界统一见 [FOC 接入说明](User/FOC_INTEGRATION.md)。Flash 中保存的 PID/零点可能覆盖代码默认值，实验应以实际参数快照为准。

## 目录约定

| 目录 | 用途 |
| --- | --- |
| `Core/`、`Drivers/`、`cmake/` | CubeMX 初始化、ST 库和构建配置 |
| `User/` | 应用、驱动及当前固件说明 |
| `tools/`、`tests/` | 可复用电脑工具、本地主机测试 |
| `experiments/<批次>/` | `raw/` 原始记录、`analysis/` 单次结果、`comparisons/` 多次对比、`notes.md` 条件与结论 |
| `docs/research/` | 有日期和假设边界的理论、硬件及历史联调资料 |
| `build/` | 构建、主机测试和临时验证产物；仍包含待另行清理的历史资料 |

根目录只保留项目入口与构建文件。通用分析命令写在 tools/README.md，实验专用命令写在对应 notes.md，历史报告不随当前参数变化而改写结论。
