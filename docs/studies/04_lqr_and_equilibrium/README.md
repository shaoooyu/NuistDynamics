# 阶段 4：增量 LQR、平衡位置观测器与快扰动补偿（11-27 ～ 11-30）

本阶段是主平衡控制架构的核心跃升：从旧动态反馈切换至 500 Hz 离散增量 LQR（候选 172），并引入基于角动量关系的平衡位置参考观测器（`equilibrium`）、有界快扰动补偿（`fast.profile` 0～2）以及静止/行进参考平滑交接。返回 [演进总览](../README.md)。

![增量 LQR 离线桥接设计](2026-11-27_lqr_bridge/analysis/bridge_overview.png)

![LQR172 与旧基线归一化短推冲击对比](2026-11-27_lqr_trial/analysis/normalized_impacts.png)

![LQR172 两频辨识频响对比](2026-11-27_lqr_trial/analysis/lqr_two_frequency_comparison.png)

![动量轮可恢复包络重评估](2026-11-27_lqr_trial/analysis/open_reassessment/recoverability_envelope.png)

![平衡位置参考 v2 实机重物持载对比](2026-11-29_equilibrium_v2/analysis/first_hardware/heavy_compare.png)

![快扰动补偿重物持载表现](2026-11-30_fast_profiles/analysis/heavy_overview.png)

## 设计与实验批次

| 批次 | 主报告 | 主题 |
| --- | --- | --- |
| `2026-11-27_lqr_bridge` | [REPORT.md](2026-11-27_lqr_bridge/analysis/REPORT.md) · [实现说明](2026-11-27_lqr_bridge/analysis/IMPLEMENTATION_LQR.md) · [辨识依据](2026-11-27_lqr_bridge/analysis/REPORT_IDENTIFICATION.md) | 离线增量 LQR 求解（`lqr_incremental.py`）与候选 172 桥接设计 |
| `2026-11-27_lqr_trial` | [REPORT.md](2026-11-27_lqr_trial/analysis/REPORT.md) · [P21](2026-11-27_lqr_trial/analysis/REPORT_P21.md) · [P22](2026-11-27_lqr_trial/analysis/REPORT_P22.md) | LQR172 首轮短推对比（恢复中位数缩短 ~23%）与 0.55 / 0.70 Hz 两频实测 |
| `2026-11-28_equilibrium_reference` | [IMPLEMENTATION_REPORT.md](2026-11-28_equilibrium_reference/analysis/IMPLEMENTATION_REPORT.md) | 平衡位置观测器首版实现与离线验证 |
| `2026-11-29_equilibrium_v2` / `_hold20` / `_hold60` | [REPORT.md](2026-11-29_equilibrium_v2/analysis/REPORT.md) · [实机首测](2026-11-29_equilibrium_v2/analysis/first_hardware/REPORT.md) · [20s 持载](2026-11-29_equilibrium_v2_hold20/analysis/REPORT.md) · [60s 持载](2026-11-29_equilibrium_v2_hold60/analysis/REPORT.md) | 平衡位置参考 v2 与 20 s / 60 s 重物持续受力实测 |
| `2026-11-29_transient_design` | [REPORT.md](2026-11-29_transient_design/analysis/REPORT.md) · [二轮重评估](2026-11-29_transient_design/analysis/round2_open_reassessment/ROUND2_OPEN_REASSESSMENT_REPORT.md) | LQR 响应倍率（`response_scale`）与加载瞬态筛选 |
| `2026-11-30_fast_balance` / `_fast_design` / `_fast_profiles` | [fast_balance](2026-11-30_fast_balance/analysis/REPORT.md) · [fast_design](2026-11-30_fast_design/analysis/REPORT.md) · [HEAVY_REPORT](2026-11-30_fast_profiles/analysis/HEAVY_REPORT.md) | 有界快扰动补偿（`fast.profile` 0/1/2）筛选与重物持载对比 |
| `2026-11-30_moving_handover` / `_next` | [handover](2026-11-30_moving_handover/analysis/REPORT.md) · [next](2026-11-30_moving_handover_next/analysis/REPORT.md) | 静止平衡参考与行进轮速均值参考平滑交接 |
| `2026-11-30_independent_reassessment` | [综合复盘报告](2026-11-30_independent_reassessment/analysis/comprehensive_review/COMPREHENSIVE_REASSESSMENT_REPORT.md) · [历史索引](2026-11-30_independent_reassessment/analysis/HISTORY_INDEX.md) | 全阶段控制与数据证据独立综合复盘 |
