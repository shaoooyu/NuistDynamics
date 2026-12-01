# 联合反馈候选 J1（2026-12-01）

**同日后续更新：** 补齐角速度滤波与输出记忆的交叉筛选后，首测建议更新为J2组合（仍使用feedback_profile=1，LP6、response1.2）。本页保留J1来源与回退说明。当前操作见[滤波联合设计测试步骤](../experiments/2026-12-01_filter_observer/analysis/NEXT_TEST.md)，证据见[补充报告](../experiments/2026-12-01_filter_observer/analysis/REPORT.md)。

本次新增可选反馈档，不改变默认档或已保存的旧配置。J1 是模型族筛选的反馈变体，不是重新求解 Riccati 方程得到的全局最优 LQR。

| 参数 | 原实测组合 | 联合候选 J1 |
|---|---:|---:|
| lqr.feedback_profile | 0 | 1 |
| 基础离散角度系数 | 4.81433238 | 5.29576562 |
| 基础离散角速度系数 | 1.14856998 | 1.32085548 |
| lqr.wheel_scale | 1.5 | 1.75 |
| lqr.response_scale | 1 | 1 |
| equilibrium.cutoff_hz | 0.4 | 0.5 |
| fast.profile | 2 | 2 |

`feedback_profile` 只改变两项反馈系数，不会隐式修改轮速倍率或参考带宽。因此应使用完整候选命令。姿态 observer、LP8、共用限幅、残差积分、静止/行进交接、快补偿0.60Nm目标界均沿用当前配置。

## 实现

实际系数统一由 `app_balance_lqr_coefficients()` 提供；输出递推、参考变化到力矩的映射、fast 注入及 shadow memory 均使用同一组实际系数。参考变化对应：

```
delta_raw = -angle_actual * delta_reference
          + (1-memory_actual) * delta_fast_target
```

过去 fast ON 强制 response=1 的限制已解除。新档首测仍用1，避免把未推荐的组合混入J1。

配置v17新增末尾字段，Flash v18沿用统一迁移表。v5～v17补入 profile0。schema8样本长度不变，`# lqr`输出实际系数，配置行保存档位。采集和审计必须使用当前工程tools。

## 不采集也可以先测试

先按原流程停止平衡。首次烧录前导出参数，烧录保留参数区：

```powershell
python tools/bike.py save experiments/2026-12-01_joint_design/config_before.json --port COM11
```

烧录当前 Release 后，先确认旧参数恢复，且新增字段为0：

```powershell
python tools/bike.py show --port COM11
```

本候选以已经测试过的 `lqr=on / observer=on / LP8 / slow=on / equilibrium=on / fast=on / fast.profile=2 / momentum=shadow` 为基础。先确认这些状态，然后在STOP下切换：

```powershell
python tools/bike.py set lqr.feedback_profile=1 lqr.wheel_scale=1.75 lqr.response_scale=1 equilibrium.cutoff_hz=0.5 --port COM11 --out experiments/2026-12-01_joint_design
```

先空载约1～2分钟；正常后同一物品、同一位置左右各20～30秒，取下后看恢复。暂不增加重量，不要求激励或短推。重点观察是否新增持续振动，放上/取下时飞轮是否更少冲高，以及恢复是否更顺畅。无记录的测试用于初步实机验收，不计算提升百分比。

STOP后回退到原实测组合：

```powershell
python tools/bike.py set lqr.feedback_profile=0 lqr.wheel_scale=1.5 lqr.response_scale=1 equilibrium.cutoff_hz=0.4 --port COM11 --out experiments/2026-12-01_joint_design
```

如果原配置不是表格中的原实测组合，用烧录前导出的完整备份恢复；电脑工具加载旧备份时自动补入 profile0。

## 愿意记录时的可选命令

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_joint_design --name J1_baseline --seconds 180 --progress 5
python tools/bike.py record --port COM11 --out experiments/2026-12-01_joint_design --name J1_hold60 --moving --seconds 320 --progress 5
```

两条分开运行。第二条的 `--moving` 用于联合遥测，不需要后轮行驶；可以输入 `m L_load`、`m L_release` 等标记。持载流程为空载45秒、一侧60秒、撤载45秒、另一侧60秒、撤载至少45秒。采集命令不启动电机，结束采集也不停止平衡。

## 证据边界

详见 `experiments/2026-12-01_joint_design/analysis/REPORT.md`。这是静止持续受力/撤载及接触压力场景筛选；行进、转弯和真实高频机械响应尚未由本次筛选验证。J1不是更大力矩限值，也不是轮速余量管理升级。没有修改启动优化、前叉协同或FOC。
