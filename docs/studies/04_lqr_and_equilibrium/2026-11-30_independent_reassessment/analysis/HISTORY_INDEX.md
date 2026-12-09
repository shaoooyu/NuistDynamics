# 历史材料索引

配合 `REVIEW_PROMPT.md` 使用。以下材料按需要查阅，用于核对分析依据、实现和试验，不规定阅读顺序或结论。相对路径均以 `D:/shaoy/Desktop/NuistDynamics/NuistDynamics` 为根。

## 开放评估报告

1. `experiments/2026-11-27_lqr_trial/analysis/open_reassessment/OPEN_REASSESSMENT_REPORT.md`
   - 同目录 `FIRST_PASS.md`、`stage1_metrics.json`、`stage2_results.json` 及两个阶段的脚本。
2. `experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/ROUND2_OPEN_REASSESSMENT_REPORT.md`
   - 同目录 `round2_results.json`、`round2_audit_and_experiments.py`。

## 后续实现、分析和实测

- `experiments/2026-11-29_equilibrium_v2/analysis/REPORT.md`
- `experiments/2026-11-29_equilibrium_v2_hold60/analysis/REPORT.md`
- `experiments/2026-11-29_transient_design/analysis/REPORT.md`
- `experiments/2026-11-30_fast_balance/analysis/REPORT.md`
- `experiments/2026-11-30_fast_design/analysis/REPORT.md`
- `experiments/2026-11-30_fast_profiles/analysis/REPORT.md`
- `experiments/2026-11-30_fast_profiles/analysis/P2_REPORT.md`
- `experiments/2026-11-30_fast_profiles/analysis/HEAVY_REPORT.md`
- `experiments/2026-11-30_moving_handover/analysis/REPORT.md`
- `experiments/2026-11-30_moving_handover_next/analysis/REPORT.md`

## 其它模型的核对意见（不是本轮目标或结论）

- `experiments/2026-11-29_transient_design/analysis/continuation_review/CURRENT_STATE_AND_NEXT_REVIEW.md`

本节材料可选读，其中阶段安排和优先级不限制当前评估。需要复算证据时可直接检查相应脚本、指标及原始数据。

## 实现说明

`User/FAST_BALANCE.md`、`User/EQUILIBRIUM_REFERENCE.md`、`User/LQR_RESPONSE.md`、采集协议文档及相关测试。旧计划与当前实际启用状态可能不同，应由源码、配置读回和原始记录核实。
