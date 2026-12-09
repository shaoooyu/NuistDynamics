# 控制研究与实验分析演进（10-26 ～ 12-04）

本目录将项目全周期的**理论推导、系统辨识建模、控制器设计与实车验证分析**统一按 5 个研发阶段组织，贯通 2026-10-26 至 2026-12-04 的完整技术演进路线。

> **数据边界说明**：仓库内保留全部 80+ 个研究与实验批次的文字报告（`.md`）、核心建模/复算脚本（`.py`）及代表性里程碑图表（`.png`）；约 **8.5 GB** 的原始 500 Hz 二进制/CSV 采集数据包与超大型扫描缓存仅保存在本地 `/experiments/`（已由 `.gitignore` 忽略）。新建实验记录模板见 [TEMPLATE.md](TEMPLATE.md)。

---

## 一、五阶段总览

| 阶段目录 | 时间范围 | 核心目标与关键里程碑 |
| --- | --- | --- |
| [`01_calibration_and_id/`](01_calibration_and_id/README.md) | 10-26 ～ 11-04 | FOC 硬件边界评估、±4 A 阻力修正力矩标定（$K_t \approx 0.032\text{ N}\cdot\text{m/A}$）、三状态动力学理论、多正弦/三频/相位分段闭环辨识、8 Hz 角速度滤波与动态反馈 |
| [`02_observer_and_robustness/`](02_observer_and_robustness/README.md) | 11-05 ～ 11-11 | 配置 v5 架构重构、短推脉冲设计、姿态预测-校正观测器演进至 `gyro_hold_v4`、慢参考积分与 K/W 鲁棒性审计 |
| [`03_rear_and_moving/`](03_rear_and_moving/README.md) | 11-16 ～ 11-25 | 后轮速度控制与 20～160 rpm 落地提前制动、行进平衡两圈均值偏置参考、采集与控制隔离验证、飞轮动量余量管理 |
| [`04_lqr_and_equilibrium/`](04_lqr_and_equilibrium/README.md) | 11-27 ～ 11-30 | 500 Hz 离散增量 LQR172（短推恢复中位数缩短 ~23%）、角动量平衡位置观测器 v2（60 s 重物持载）、有界快扰动补偿（`fast.profile` 0～2）与行进交接、独立综合复盘 |
| [`05_joint_redesign/`](05_joint_redesign/README.md) | 12-01 ～ 12-04 | 联合反馈基准 J1/J2 实机对比、400 组 DARE 与独立四系数重设计（RF2 / D50 同重物重复实测）、模型约束边界审查与 CAN 环回诊断 |

---

## 二、核心演进主线与精选结果展示

### 阶段 1：标定、理论与闭环辨识
- 关键入口：[力矩标定](01_calibration_and_id/2026-10-26_torque/analysis/report.md) · [三状态控制理论](01_calibration_and_id/balance_theory_20261031/report.md) · [高频约束与 8 Hz 滤波](01_calibration_and_id/high_frequency_20261102/report.md)

![FOC 六档力矩标定总览](01_calibration_and_id/2026-10-26_torque/analysis/overview.png)

### 阶段 2：姿态观测器 `gyro_hold_v4` 与短推鲁棒性
- 关键入口：[短推约束设计](02_observer_and_robustness/impact_design_20261105/report.md) · [观测器 v4 回放](02_observer_and_robustness/2026-11-9_slow_opt/analysis/observer_v4/report.md) · [鲁棒性审计](02_observer_and_robustness/2026-11-9_robustness_RL15/analysis/report_20261109.md)

![姿态观测器 gyro_hold_v4 离线回放对比](02_observer_and_robustness/2026-11-9_slow_opt/analysis/observer_v4/replay_comparison.png)

### 阶段 3：后轮提前制动、行进参考与动量余量
- 关键入口：[行进两圈均值参考 v3](03_rear_and_moving/2026-11-19_moving_reference_v3/analysis/report_20261119_v3.md) · [后轮落地制动](03_rear_and_moving/rear_ground_braking/README.md) · [动量余量管理](03_rear_and_moving/2026-11-25_momentum_impact/analysis/REPORT_20261125.md)

![行进平衡两圈均值参考实测总览](03_rear_and_moving/2026-11-19_moving_reference_v3/analysis/v3_measured_overview.png)

![后轮 50～160 rpm 落地提前制动实测](03_rear_and_moving/rear_ground_braking/braking_50_to_160.png)

### 阶段 4：增量 LQR172、平衡位置观测器与快扰动补偿
- 关键入口：[LQR 桥接设计](04_lqr_and_equilibrium/2026-11-27_lqr_bridge/analysis/REPORT.md) · [LQR 首轮短推实测](04_lqr_and_equilibrium/2026-11-27_lqr_trial/analysis/REPORT.md) · [平衡参考 v2 实机对比](04_lqr_and_equilibrium/2026-11-29_equilibrium_v2/analysis/first_hardware/REPORT.md) · [快补偿档位实测](04_lqr_and_equilibrium/2026-11-30_fast_profiles/analysis/HEAVY_REPORT.md) · [综合复盘](04_lqr_and_equilibrium/2026-11-30_independent_reassessment/analysis/comprehensive_review/COMPREHENSIVE_REASSESSMENT_REPORT.md)

![LQR172 与旧基线归一化短推冲击对比](04_lqr_and_equilibrium/2026-11-27_lqr_trial/analysis/normalized_impacts.png)

![平衡位置参考 v2 实机重物持载对比](04_lqr_and_equilibrium/2026-11-29_equilibrium_v2/analysis/first_hardware/heavy_compare.png)

![快扰动补偿重物持载表现](04_lqr_and_equilibrium/2026-11-30_fast_profiles/analysis/heavy_overview.png)

### 阶段 5：联合候选 J1 与独立四系数 RF2 / D50 重设计
- 关键入口：[联合设计筛选](05_joint_redesign/2026-12-01_joint_design/analysis/REPORT.md) · [J1/J2 实机对比](05_joint_redesign/2026-12-01_J1_J2_compare/analysis/REPORT.md) · [RF2/D50 重设计](05_joint_redesign/2026-12-02_lqr_redesign/analysis/REPORT.md) · [RF2/D50 重复实测](05_joint_redesign/2026-12-02_feedback_pair/analysis/repeat/REPORT.md)

![J1 与 J2 实机持载对比总览](05_joint_redesign/2026-12-01_J1_J2_compare/analysis/overview.png)

![RF2 与 D50 同重物三次重复持载对比](05_joint_redesign/2026-12-02_feedback_pair/analysis/repeat/three_records.png)
