# 历史文档与工程过程归档

本目录保存迭代过程中产生的早期控制方案文档、阶段性小激励辨识操作卡以及带日期的重构/排障记录，供追溯演进历史与解码早期采集数据参考；现行操作请以 [文档中心](../README.md) 中的核心文档为准。

---

## 1. 早期控制演进文档 (`control_legacy/`)
- [8 Hz 角速度反馈滤波与双频辨识](control_legacy/RATE_FILTER.md)
- [固定 K100 动态角速度反馈](control_legacy/DYNAMIC_FEEDBACK.md)
- [慢参考积分初版说明](control_legacy/SLOW_REFERENCE.md)

## 2. 阶段性系统辨识操作卡 (`identification/`)
- [相位分段辨识（profile 17–20）](identification/PHASE_BLOCK_IDENTIFICATION.md)
- [同次幅值对照辨识（profile 21）](identification/AMPLITUDE_BLOCK_IDENTIFICATION.md)
- [0.70 Hz 高幅值辨识（profile 22）](identification/PROFILE22_IDENTIFICATION.md)

## 3. 工程重构与排障记录 (`engineering_notes/`)
- 配置 v5 重构交接与操作记录：[CONTROL_REFACTOR_OPERATIONS_20261105.md](engineering_notes/CONTROL_REFACTOR_OPERATIONS_20261105.md) · [CONTROL_REFACTOR_HANDOFF_20261105.md](engineering_notes/CONTROL_REFACTOR_HANDOFF_20261105.md) · [CONTROL_REFACTOR_BUILD_20261105.txt](engineering_notes/CONTROL_REFACTOR_BUILD_20261105.txt)
- 双槽 DMA 采集丢样修复：[CAPTURE_TRANSPORT_FIX_20261106.md](engineering_notes/CAPTURE_TRANSPORT_FIX_20261106.md)
- 后轮 CAN 追踪与负载测试：[REAR_CAN_TRACE_20261112.md](engineering_notes/REAR_CAN_TRACE_20261112.md) · [REAR_LOAD18_ROLL_20261112.md](engineering_notes/REAR_LOAD18_ROLL_20261112.md) · [REAR_LOAD22_20261113.md](engineering_notes/REAR_LOAD22_20261113.md)
- 行进采集与两圈均值参考演进：[MOVING_CAPTURE_20261116.md](engineering_notes/MOVING_CAPTURE_20261116.md) · [MOVING_BIAS_SHADOW_20261118.md](engineering_notes/MOVING_BIAS_SHADOW_20261118.md) · [MOVING_REFERENCE_ON_20261119.md](engineering_notes/MOVING_REFERENCE_ON_20261119.md) · [MOVING_REFERENCE_V3_20261119.md](engineering_notes/MOVING_REFERENCE_V3_20261119.md)
- 周期阻尼分支拆分记录：[PERIODIC_BRANCH_SPLIT_20261121.md](engineering_notes/PERIODIC_BRANCH_SPLIT_20261121.md)
