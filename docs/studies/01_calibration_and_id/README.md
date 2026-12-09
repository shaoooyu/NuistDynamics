# 阶段 1：标定、理论建模与闭环系统辨识（10-26 ～ 11-04）

本阶段完成了硬件与 FOC 驱动边界评估、动量轮力矩常数标定、三状态动力学推导、多频/相位/幅值闭环系统辨识，以及 8 Hz 角速度滤波和动态角速度反馈的初步设计。返回 [演进总览](../README.md)。

![FOC 六档力矩标定总览](2026-10-26_torque/analysis/overview.png)

## 理论与离线设计专题

| 主题 | 入口 | 说明 |
| --- | --- | --- |
| 平衡性能估算 | [report.md](balance_performance_20261027/report.md) | 早期质量/惯量/限流假设下的平衡能力评估 |
| ODrive v3.6 硬件对比 | [report.md](odrive_comparison_20261027/report.md) | 自研 FOC 原理图、GaN 热曲线与硬件规格评估 |
| 早期 FOC 接入记录 | [firmware_integration_20261028_30.md](firmware_integration_20261028_30.md) | 早期协议排障与 40 A 构建记录 |
| 三状态控制理论与辨识边界 | [report.md](balance_theory_20261031/report.md) · [辨识模式草案](balance_theory_20261031/identification_mode_design.md) · [日志可行性](balance_theory_20261031/local_identification_followup.md) | 15.8 kg 整车与新飞轮（0.00835 kg·m²）理论建模基石 |
| 状态估计与动量管理路线 | [plan_and_replay.md](balance_architecture_20261102/plan_and_replay.md) | 姿态观测器离线回放与动量管理构想 |
| 模型可辨识性分析 | [report.md](balance_model_20261102/report.md) | 两点辨识敏感性、状态反馈与慢参考理论 |
| 快速平衡参数扫描 | [report.md](control_sweep_20261102/report.md) | 2898 组参数扫描与 524 模型复核 |
| 高频约束与 8 Hz 滤波 | [report.md](high_frequency_20261102/report.md) | 约 23 Hz 实测分解与角速度滤波比较 |
| 候选模型集合与留出检验 | [report.md](model_ensemble_20261102/report.md) | 37 严格候选 / 524 放宽候选与频点筛选 |
| 三频增强辨识操作 | [three_tone_identification.md](three_tone_identification.md) | profile 11/12（0.55 / 0.7 / 3 Hz）辨识设计 |
| 联合增益设计 | [report.md](joint_gain_design_20261103/report.md) | 可证伪候选参数与实测顺序 |
| 动态角速度反馈设计 | [report.md](next_controller_20261103/report.md) | 从静态增益推进到动态角速度反馈 |
| 相位分段条件模型 | [report.md](phase_block_design_20261103/report.md) | 相位分段数据与条件模型集合构建 |

## 实测与实验批次

| 批次 | 主报告 | 主题 |
| --- | --- | --- |
| `balance_legacy` | [notes.md](balance_legacy/notes.md) | 早期平衡测试与 `run_002/003` 专项分析 |
| `foc_vibration_005` | [notes.md](foc_vibration_005/notes.md) | 早期 FOC 振动排查记录 |
| `2026-10-26_torque` | [notes.md](2026-10-26_torque/notes.md) · [标定报告](2026-10-26_torque/analysis/report.md) · [重复性](2026-10-26_torque/repeatability/report.md) | 阻力修正力矩标定（$K_t \approx 0.032\text{ N}\cdot\text{m/A}$） |
| `2026-11-1_imu_check` | [report.md](2026-11-1_imu_check/analysis/report.md) | CH040 500 Hz 姿态流核查 |
| `2026-11-1_identification` / `_next` / `_multisine` | [identification](2026-11-1_identification/analysis/report.md) · [next](2026-11-1_identification_next/analysis/report.md) · [multisine](2026-11-1_multisine/analysis/report.md) | 脉冲与多正弦小激励闭环辨识 |
| `2026-11-2_gain_scan` / `_manual_disturbance` / `_speedP_probe` | [gain_scan](2026-11-2_gain_scan/analysis/report.md) · [manual](2026-11-2_manual_disturbance/analysis/report.md) · [speedP](2026-11-2_speedP_probe/analysis/report.md) | 增益扫描、手工扰动与速度环探测 |
| `2026-11-2_rate_filter` / `_three_tone` | [rate_filter](2026-11-2_rate_filter/analysis/combined_20261103/report.md) · [three_tone](2026-11-2_three_tone/analysis/report.md) | 8 Hz 滤波验证与三频（profile 11/12）辨识 |
| `2026-11-3_damping_baseline` / `_independent_audit` / `_joint_gain` / `_phase_blocks` | [damping](2026-11-3_damping_baseline/analysis/report.md) · [audit](2026-11-3_independent_audit/report.md) · [joint_gain](2026-11-3_joint_gain/analysis/report.md) · [phase_blocks](2026-11-3_phase_blocks/analysis/review/report.md) | 阻尼基线、独立审计与相位分段对照 |
| `2026-11-4_amplitude` / `_dynamic` / `_manual` | [amplitude](2026-11-4_amplitude/analysis/report_20261104.md) · [dynamic](2026-11-4_dynamic/analysis/report_20261104.md) · [manual](2026-11-4_manual/analysis/report_20261105.md) | 同次幅值对照（profile 21）与动态反馈实测 |
