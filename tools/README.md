# 上位机调试、采集与分析工具

本目录提供与 STM32G474 固件配套的 Python 上位机工具（Python 3.10+），统一从仓库根目录运行。日常调参和采集优先使用 [`bike.py`](BIKE_CLI.md)。

- 串口文本与二进制协议：[调试协议](../docs/guides/DEBUG_PROTOCOL.md) · [二进制采集协议](../docs/guides/DEBUG_BINARY.md)
- 控制研究与实验分析：[五阶段演进总览](../docs/studies/README.md) · [实验记录模板](../docs/studies/TEMPLATE.md)
- 主机回归测试：[tests/README.md](../tests/README.md)

---

## 依赖安装

```powershell
# 串口通信与采集
python -m pip install pyserial
# 频响、LQR 审计与绘图
python -m pip install numpy matplotlib
# 仅重新生成 TFT 字库时需要
python -m pip install Pillow
```

---

## 工具清单

| 脚本 | 用途 | 依赖 |
| --- | --- | --- |
| [`bike.py`](bike.py) | 统一命令行助手：列串口、中文参数查询、批量改参（带自动备份/读回校验）、配置导入导出、自动命名采集与实时标记；详见 [BIKE_CLI.md](BIKE_CLI.md) | pyserial |
| [`bike_view.py`](bike_view.py) | `bike.py` 的中文参数字典与终端视图模块 | 标准库 |
| [`config_contract.py`](config_contract.py) | 配置协议 v5～v17 字段定义、校验与反序列化契约 | 标准库 |
| [`debug_binary.py`](debug_binary.py) | 离线解码 NDB1 / NDB2 / NDB3 与 NDX1 旁路二进制流，输出 CSV 与质量 JSON | 标准库 |
| [`record_debug.py`](record_debug.py) | 100 / 250 / 500 Hz 常规连续采集器（支持 `csv` / `bin`） | pyserial |
| [`record_identification.py`](record_identification.py) | 小激励系统辨识采集器（支持无激励基线、交互式激励启动与安全排空） | pyserial |
| [`moving_capture.py`](moving_capture.py) / [`moving_overview.py`](moving_overview.py) | 行进/联合遥测采集（NDX1 旁路）与行进数据概览 | pyserial / NumPy, Matplotlib |
| [`analyze_debug.py`](analyze_debug.py) | 检查 CSV 样本完整性、时序、噪声与 FOC 反馈统计 | 标准库 |
| [`analyze_balance.py`](analyze_balance.py) | 单次平衡实验统计、限幅计数、延迟误差与可选频谱绘图 | 标准库 / NumPy, Matplotlib |
| [`compare_balance_runs.py`](compare_balance_runs.py) | 多次平衡记录对比并输出汇总图与频谱图 | NumPy, Matplotlib |
| [`analyze_lqr.py`](analyze_lqr.py) | LQR schema 8 离线公式审计、命令记忆与限幅核验 | NumPy |
| [`analyze_identification.py`](analyze_identification.py) | 多正弦辨识（profile 5–16）频响与逐周期幅相分析 | NumPy, Matplotlib |
| [`analyze_phase_blocks.py`](analyze_phase_blocks.py) | 单频相位/幅值分段辨识（profile 17–22，兼容 schema 8 LQR 审计） | NumPy, Matplotlib |
| [`analyze_rate_filter.py`](analyze_rate_filter.py) / [`analyze_dynamic_feedback.py`](analyze_dynamic_feedback.py) / [`analyze_slow_reference.py`](analyze_slow_reference.py) | 8 Hz 角速度滤波、旧动态反馈与慢参考离线核验 | NumPy, Matplotlib |
| [`replay_observer.py`](replay_observer.py) | 姿态观测器离线回放核验 | NumPy, Matplotlib |
| [`analyze_foc_torque.py`](analyze_foc_torque.py) | 基于已知惯量与阻力修正的 FOC 力矩常数 $K_t$ 标定分析 | 标准库 / Matplotlib |
| [`rear_diagnose.py`](rear_diagnose.py) / [`rear_ground.py`](rear_ground.py) | 后轮故障只读诊断与落地行程制动记录分析 | pyserial / 标准库 |
| [`check_capture_transport.py`](check_capture_transport.py) | 采集传输链路与丢样诊断检查 | 标准库 |
| [`generate_ui_font.py`](generate_ui_font.py) | 重新生成 [`User/tft_graphics.h`](../User/tft_graphics.h) 中的 TFT 字库（常规构建无需运行） | Matplotlib, Pillow |

---

## 常用工作流示例

### 1. 日常调参与联合遥测（`bike.py`）

```powershell
python tools/bike.py ports
python tools/bike.py show
python tools/bike.py fields
python tools/bike.py record --out experiments/my_run --name baseline --seconds 180 --progress 5
python tools/bike.py record --out experiments/my_run --name hold_test --moving --seconds 240 --progress 5
```

采集脚本仅控制记录，结束或 `Ctrl+C` 排空缓存时**不会停止平衡电机**。详细用法见 [BIKE_CLI.md](BIKE_CLI.md)。

### 2. 离线解码与常规分析

```powershell
# 将原始二进制重新解码到新路径（不覆盖原文件）
python tools/debug_binary.py experiments/<批次>/raw/run_001.bin --output build/redecoded_001.csv

# 完整性与单次平衡分析
python tools/analyze_debug.py experiments/<批次>/raw/run_001.csv --strict
python tools/analyze_balance.py experiments/<批次>/raw/run_001.csv

# LQR schema 8 公式与限幅审计
python tools/analyze_lqr.py experiments/<批次>/raw/lqr_run.csv

# 多次记录对比
python tools/compare_balance_runs.py run_a.csv run_b.csv --out build/compare_ab
```

### 3. 力矩标定分析

```powershell
python tools/analyze_foc_torque.py experiments/2026-10-26_torque/raw/3.csv `
  --inertia 0.006632096 --json build/torque_3.json --plot build/torque_3.png
```

标定须传入与当次飞轮匹配的转动惯量，完整方法见 [FOC 独立台架测试与力矩标定](../docs/guides/FOC_CALIBRATION.md)。

---

## 数据质量与兼容说明

- 二进制模式同时保存 `.bin`（原始字节）、`.csv`（通过 CRC-32 校验的解码结果）与 `.quality.json`（丢帧、板端丢样与结束完整性）。若停止后缺失 END 帧，工具会轮询 `capture status` 确认板端排空，但不会伪造 `normal_end=true`。
- 离线解码器与分析器兼容配置协议 v5～v17、历史有限 CSV v1～v3 及连续 NDB1/NDB2/NDB3 流；不会修改原始文件或插值补齐缺样。
- 当板端返回 `OUTPUT_BUSY` 且确认要丢弃旧输出时，可在采集命令附加 `--cancel-output`。
