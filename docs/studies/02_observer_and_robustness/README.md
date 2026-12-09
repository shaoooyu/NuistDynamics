# 阶段 2：姿态观测器与抗扰鲁棒性（11-05 ～ 11-11）

本阶段完成了配置 v5 控制/UI 重构、短推脉冲回摆设计、姿态预测-校正观测器从 v1 迭代至 `gyro_hold_v4`（解决 CH040 长时间角度保持漂移问题）、慢参考积分优化以及 K/W 鲁棒性审计。返回 [演进总览](../README.md)。

![姿态观测器 gyro_hold_v4 离线回放对比](2026-11-9_slow_opt/analysis/observer_v4/replay_comparison.png)

## 理论与重构设计专题

| 主题 | 入口 | 说明 |
| --- | --- | --- |
| 控制精简与屏幕参数设计 | [control_ui_plan_20261105.md](control_ui_plan_20261105.md) | 配置 v5、慢参考与本地菜单调参重构蓝图 |
| 短推约束控制设计 | [report.md](impact_design_20261105/report.md) · [三组对照步骤](impact_design_20261105/TEST_STEPS_CONFIG_V5.md) | 引入回摆改善与力矩/轮速边界约束 |
| C/B 数据后模型更新 | [report.md](cb_model_update_20261106/report.md) | 结合新辨识数据更新条件模型集 |
| 控制结构与 K/W 敏感性 | [report.md](control_architecture_20261106/report.md) | 评估 K/W 参数耦合与慢平衡接入结构 |

## 实测与实验批次

| 批次 | 主报告 | 主题 |
| --- | --- | --- |
| `2026-11-6_070_identification` / `_CB_p21` / `_E_p21` / `_F_p21` | [070](2026-11-6_070_identification/analysis/report_20261106.md) · [CB](2026-11-6_CB_p21/analysis/report_20261106.md) · [E](2026-11-6_E_p21/analysis/report_20261106.md) · [F](2026-11-6_F_p21/analysis/report_20261106.md) | 0.70 Hz（profile 22）及多组参数频响标定 |
| `2026-11-6_CF_impact` / `_EF_impact` / `_impact_compare` / `_impact_next` | [impact_compare](2026-11-6_impact_compare/analysis/report_20261106.md) · [impact_next](2026-11-6_impact_next/analysis/report_20261106.md) | 多组动态增益短推冲击对比实测 |
| `2026-11-6_observer` / `_slow_reference` | [observer](2026-11-6_observer/analysis/report.md) · [imu_hold](2026-11-6_slow_reference/analysis/imu_hold_report.md) | 姿态观测器首版与 CH040 角度保持现象定位 |
| `2026-11-8_kw_scan` / `_observer_v2` | [kw_scan](2026-11-8_kw_scan/analysis/report_20261108.md) · [observer_v2](2026-11-8_observer_v2/analysis/report_v2_pair.md) · [hold_v3](2026-11-8_observer_v2/analysis/hold_v3/report.md) | K/W 扫描与观测器 v2/v3 保持策略迭代 |
| `2026-11-9_damping_next` / `_kw_scan` / `_model_candidates` / `_robustness_RL15` | [damping](2026-11-9_damping_next/analysis/report_20261109.md) · [models](2026-11-9_model_candidates/analysis/report_20261109.md) · [robustness](2026-11-9_robustness_RL15/analysis/report_20261109.md) | 候选模型族更新与非线性鲁棒性审计 |
| `2026-11-9_slow_opt` | [report_20261109.md](2026-11-9_slow_opt/analysis/report_20261109.md) · [observer_v4](2026-11-9_slow_opt/analysis/observer_v4/report.md) | 慢参考优化与 `gyro_hold_v4` 弱回靠生产 C 回放验证 |
| `2026-11-11_foc_review` | [report.md](2026-11-11_foc_review/report.md) | FOC 驱动、总线与限流复查 |
