# 2026-10-26 力矩标定

从原 reports/torque_20261026 归档。日期来自原报告；精确主控/FOC 固件版本未知。原始十份 CSV 保留在 [raw/](raw/)，文件内容和名称均未改动。

| 内容 | 输入 | 结果 |
| --- | --- | --- |
| 六档力矩标定 | raw/1.csv～6.csv | [标定报告](analysis/report.md) |
| 正负 4 A 重复性 | raw/3.csv、3-2.csv、3-3.csv、6.csv、6-2.csv、6-3.csv | [重复性报告](repeatability/report.md) |

原报告采用飞轮惯量 0.006632096 kg·m²，不含转子和连接件；结论适用范围与误差说明以对应报告为准。本次归档没有重新标定或修改运行参数。

## 复算

从工程根目录执行。需要 Matplotlib；命令会重新生成对应报告和图表。

```powershell
python experiments/2026-10-26_torque/analysis/analyze_session.py
python experiments/2026-10-26_torque/repeatability/analyze_repeats.py
```

相关操作说明：[力矩标定](../../User/FOC_TORQUE_CALIBRATION.md)。
