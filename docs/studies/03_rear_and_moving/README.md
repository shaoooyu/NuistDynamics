# 阶段 3：后轮驱动、行进平衡与动量余量管理（11-16 ～ 11-25）

本阶段围绕整车直行与启停展开，完成了后轮 FOC 速度闭环与按轴转数落地提前制动、行进平衡两圈均值偏置估计与参考接入、采集与控制实时隔离验证，以及飞轮动量余量监测与慢参考协调。返回 [演进总览](../README.md)。

![行进平衡两圈均值参考实测总览](2026-11-19_moving_reference_v3/analysis/v3_measured_overview.png)

## 实测与实验批次

| 批次 | 主报告 | 主题 |
| --- | --- | --- |
| `rear_ground_braking` | [README.md](rear_ground_braking/README.md) | 后轮 20～160 rpm 落地行程与提前制动实测图表摘要 |
| `2026-11-16_moving_balance` | [report_20261116.md](2026-11-16_moving_balance/analysis/report_20261116.md) · [followup](2026-11-16_moving_balance/analysis/report_20261117_followup.md) | 后轮持续行进平衡首轮测试与振荡排查 |
| `2026-11-18_moving_compare` / `_cycle_check` | [report_20261118.md](2026-11-18_moving_compare/analysis/report_20261118.md) · [speed30_40](2026-11-18_moving_compare/analysis/report_20261118_speed30_40.md) · [cycle_check](2026-11-18_moving_cycle_check/analysis/report_20261118_cycle_check.md) | 行进不同车速对比与后轮旋转周期谐波分析 |
| `2026-11-19_moving_reference_on` / `_v3` | [on](2026-11-19_moving_reference_on/analysis/report_20261119_moving_reference_on.md) · [v3](2026-11-19_moving_reference_v3/analysis/report_20261119_v3.md) · [v3_deeper](2026-11-19_moving_reference_v3/analysis/report_20261119_v3_deeper.md) | 行进两圈均值偏置估计接入慢参考的实车验证 |
| `2026-11-19_periodic_compare` / `2026-11-20_periodic_compare` / `_isolation` | [findings](2026-11-20_periodic_isolation/analysis/FINDINGS_20261120.md) · [rear_findings](2026-11-20_periodic_compare/analysis/REAR_FINDINGS.md) · [mode_audit](2026-11-19_periodic_compare/analysis/MODE_PATH_AUDIT_20261120.md) | 周期附加阻尼对照（后拆入草稿分支）及采集对控制零干扰隔离审计 |
| `2026-11-21_momentum_reference` / `2026-11-25_momentum_impact` | [impl](2026-11-21_momentum_reference/analysis/IMPLEMENTATION_20261121.md) · [impact](2026-11-25_momentum_impact/analysis/REPORT_20261125.md) | 飞轮转速余量监测、趋势外推与慢参考增强协调 |
