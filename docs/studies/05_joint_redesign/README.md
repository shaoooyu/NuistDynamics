# 阶段 5：联合反馈基准 J1 与独立四系数重设计（12-01 ～ 12-04）

本阶段在增量 LQR + 平衡位置参考 + 快扰动补偿基础上进一步开展联合参数优化与主反馈独立重设计：通过实机对比确立 **J1（`feedback_profile=1`）** 为核心基准，完成 400 组 DARE 与独立四系数搜索，并通过同重物重复持载验证 **D50（`feedback_profile=3`）** 的撤载快速衰减优势（保留 **RF2 / `profile=2`** 为对照），同时补充了模型约束边界审查与 CAN 环回诊断。返回 [演进总览](../README.md)。

![联合反馈候选多目标权衡](2026-12-01_joint_design/analysis/candidate_tradeoffs.png)

![J1 与 J2 实机持载对比总览](2026-12-01_J1_J2_compare/analysis/overview.png)

![RF2 与 D50 离线筛选分布](2026-12-02_lqr_redesign/analysis/screening.png)

![RF2 与 D50 同重物三次重复持载对比](2026-12-02_feedback_pair/analysis/repeat/three_records.png)

## 设计与实验批次

| 批次 | 主报告 | 主题 |
| --- | --- | --- |
| `2026-12-01_control_cleanup` | [REPORT.md](2026-12-01_control_cleanup/analysis/REPORT.md) | 控制链路清理与接口核对 |
| `2026-12-01_filter_observer` | [REPORT.md](2026-12-01_filter_observer/analysis/REPORT.md) | 滤波与观测器组合敏感性复核 |
| `2026-12-01_joint_design` | [REPORT.md](2026-12-01_joint_design/analysis/REPORT.md) | LQR + 平衡参考 + 快补偿联合候选（J1 / J2）多目标筛选 |
| `2026-12-01_J1_J2_compare` | [REPORT.md](2026-12-01_J1_J2_compare/analysis/REPORT.md) | J1 与 J2 同重物实机对比，确立 J1 为实测基准 |
| `2026-12-02_model_constraints` | [REPORT.md](2026-12-02_model_constraints/analysis/REPORT.md) | 已知模型约束与物理辨识边界审查 |
| `2026-12-02_joint_transient` | [REPORT.md](2026-12-02_joint_transient/analysis/REPORT.md) | `fast.profile=3`（4 Hz 有界超前）与瞬态候选 T2 筛选 |
| `2026-12-02_lqr_redesign` | [REPORT.md](2026-12-02_lqr_redesign/analysis/REPORT.md) · [PAIR_TEST.md](2026-12-02_lqr_redesign/analysis/PAIR_TEST.md) | 400 组 DARE 与独立四系数搜索（RF2 / D50） |
| `2026-12-02_feedback_pair` | [REPORT.md](2026-12-02_feedback_pair/analysis/REPORT.md) · [重复实测](2026-12-02_feedback_pair/analysis/repeat/REPORT.md) | RF2 与 D50 同重物双侧持载及重复组实测对比 |
| `2026-12-04_can_loopback` | [REPORT.md](2026-12-04_can_loopback/analysis/REPORT.md) · [带电复测](2026-12-04_can_loopback/analysis/POWERED_FOLLOWUP.md) · [后轮联通](2026-12-04_can_loopback/analysis/REAR_CONNECTED_REPORT.md) | CAN 环回与后轮节点通信联调诊断 |
