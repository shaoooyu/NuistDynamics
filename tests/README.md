# 主机仿真与回归测试

本目录提供一套不依赖开发板的 **C + Python 主机测试套件**，利用外设/CAN/Flash/UART 替身直接编译运行 [`User/`](../User/) 中的真实固件源码，并与 [`tools/`](../tools/) 中的二进制解码器、CLI 与离线分析脚本做端到端互操作回归。

> **说明**：主机测试用于快速验证控制算法、状态机、故障优先级、Flash 迁移、UI 草稿和二进制协议编解码；不能替代传感器、CAN 总线、真实 Flash 掉电与屏幕的实机验证。

---

## 环境要求

- 主机 C 编译器：`gcc`（支持 C11，Windows 下可用 MinGW-w64）
- Python 3.10+，安装 `numpy` 与 `matplotlib`：
  ```powershell
  python -m pip install numpy matplotlib
  ```

---

## 测试入口（从仓库根目录执行）

### 1. 全量主回归（推荐）

```powershell
python -X utf8 tests/run_refactor_tests.py
```

依次在 `build/` 下编译运行 **31 组 C 行为/编译变体测试**（涵盖 LQR、平衡位置参考、动量余量、行进偏置、慢参考、观测器 `gyro_hold_v4`、控制台/Flash 迁移、UI、CAN 电机驱动、FOC 生命周期、辨识波形、按键与 TFT 驱动等），随后自动发现并运行全部 **190 项 Python 单元测试**（解码、CLI、协议契约与分析工具）。

> 若本地未存放历史无线实测样本，Python 套件中对应的 1 项历史样本测试会自动 `SKIP`，其余全部通过。

### 2. 专项回归脚本

| 命令 | 覆盖范围 |
| --- | --- |
| `python -X utf8 tests/run_equilibrium_tests.py` | 18 组 C 测试 + 95 项 Python 测试：快扰动补偿（含超前档）、平衡位置参考、RF2/D50 四系数反馈、参考约束、观测器、行进采集隔离 |
| `python -X utf8 tests/run_flywheel_stop_tests.py` | 6 组 C 测试（含正反向安装编译变体）：飞轮两段斜率主动制动、超速自动制动、停止确认与首页按键互锁 |
| `python -X utf8 tests/run_moving_tests.py` | 行进参考、偏置估计、采集与控制集成回归 |
| `python -X utf8 -m unittest discover -s tests -p "test_*.py" -v` | 单独运行全部 Python 单元测试（需已存在或先由 C 测试生成 `build/` 下的模拟二进制夹具） |

---

## 测试目录组织

| 路径 | 作用 |
| --- | --- |
| `tests/run_*.py` | 一键编译与运行入口脚本 |
| `tests/test_*.c` | 直接链接 `User/*.c` 的 C11 主机单元测试与集成测试 |
| `tests/test_*.py` | `tools/` 解码器、CLI、分析器与固件真实编码输出的互操作测试 |
| `tests/*_stubs/`、`tests/*_fake.*` | STM32 HAL、CAN、UART、Flash、按键与 TFT 的主机替身 |
| `tests/fixtures/` | 历史 NDB 二进制回归夹具（用于向后兼容验证） |

测试生成的可执行文件（`.exe`）和临时模拟采集输出均写入 `build/`，不污染源码与实验记录目录。更多工具说明见 [`tools/README.md`](../tools/README.md)。
