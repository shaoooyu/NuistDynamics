# 历史平衡实验

本目录归档原项目根目录的 17 个 CSV。实验日期、主控/FOC 的精确固件版本没有统一记录，暂标为未知；保留原文件名，不从序号推断时间或硬件配置。

| 原始数据 | 已知情况 | 现有分析 |
| --- | --- | --- |
| [run_001.csv](raw/run_001.csv) | 缺少完整采集头，包含 OUTPUT_BUSY；保留失败现场 | 无完整分析 |
| [run_250_001.csv](raw/run_250_001.csv) | 仅 UNKNOWN_COMMAND 回复，无采样数据 | 不作为有效实验数据 |
| [run_002.csv](raw/run_002.csv) | 保留有效样本和坏行记录 | [专项报告](analysis/run_002/report.md) |
| [run_003.csv](raw/run_003.csv) | 报告记录扶车/脱手情况，具体接触时刻未知 | [专项报告](analysis/run_003/report.md) |
| [run_test_001.csv](raw/run_test_001.csv) | 参数见采集头 | [分析](analysis/run_test_001/) |
| [run_test_002.csv](raw/run_test_002.csv) | 参数见采集头 | [分析](analysis/run_test_002/) |
| [run_test_003.csv](raw/run_test_003.csv) | 参数见采集头 | [分析](analysis/run_test_003/) |
| [run_test_004.csv](raw/run_test_004.csv) | 参数见采集头 | [分析](analysis/run_test_004/) |
| [run_test_005.csv](raw/run_test_005.csv) | 参数见采集头 | 未发现已有专项结果 |
| [run_test_006.csv](raw/run_test_006.csv) | 参数见采集头 | 未发现已有专项结果 |
| [run_test_007.csv](raw/run_test_007.csv) | 参数见采集头 | 未发现已有专项结果 |
| [run_test_008.csv](raw/run_test_008.csv) | 参数见采集头 | 未发现已有专项结果 |
| [run_test_009.csv](raw/run_test_009.csv) | 与 0010、0011 同组对比 | [对比结论](comparisons/compare_009_0011/control_theory_recommendation.md) |
| [run_test_0010.csv](raw/run_test_0010.csv) | 沿用历史命名 | 同上 |
| [run_test_0011.csv](raw/run_test_0011.csv) | 沿用历史命名 | 同上 |
| [run_test_0012.csv](raw/run_test_0012.csv) | 参数见采集头 | 未发现已有专项结果 |
| [run_test_0013.csv](raw/run_test_0013.csv) | 参数见采集头 | 未发现已有专项结果 |

009/0010/0011 报告记载三次安装、程序一致、全程自主平衡，三次日志参数相同；这不等同于已有精确固件版本记录，也不应当作三组不同增益的试验。

## 后续理论分析

[2026-10-31 理论与辨识报告](../../docs/research/balance_theory_20261031/report.md) 使用 run_test_001～0012，记录了新增硬件/工况信息和候选参数的边界。run_test_0013 因外部扰动被排除在该次判断之外，原文件仍保留；不要从“已归档”推断所有记录均适合相同分析。

## 复算

从工程根目录执行；专用脚本会覆盖对应目录的派生结果，手写报告保留。

```powershell
python experiments/balance_legacy/analysis/run_002/analyze.py
python experiments/balance_legacy/analysis/run_003/analyze.py
python tools/analyze_balance.py experiments/balance_legacy/raw/run_test_001.csv
python tools/compare_balance_runs.py experiments/balance_legacy/raw/run_test_009.csv experiments/balance_legacy/raw/run_test_0010.csv experiments/balance_legacy/raw/run_test_0011.csv --out experiments/balance_legacy/comparisons/compare_009_0011
```

通用分析和专用分析的统计口径可能不同。对 run_002/run_003 使用通用分析时，指定新的 `--out-dir`，保留专用脚本的结果。
