# 增量 LQR 主平衡控制与反馈档位

本文整合增量 LQR 状态反馈架构、响应倍率机制与联合反馈候选档位（原 `LQR.md`、`LQR_RESPONSE.md`、`JOINT_FEEDBACK.md`）。当前固件配置协议为 **v17（66 个字段）**、Flash 存档为 **v18**，编译开关为 [`User/config.h`](../../User/config.h) 中的 `APP_LQR_ENABLE=1` 与 `APP_LQR_RESPONSE_ENABLE=1`。

出厂及从 Flash v5～v11 迁移时默认 `lqr=off`、`lqr.feedback_profile=0`、`lqr.wheel_scale=1`、`lqr.response_scale=1`；从 Flash v12～v17 迁移时会保留原已保存的 LQR 模式与倍率（其中 v17 仅对新增的 `lqr.feedback_profile` 补入 `0`）。显式应用后随配置保存到槽 0，重新上电保留但不自动启动电机。

---

## 1. 控制结构与递推公式

基础方案为 500 Hz（2 ms 周期）带控制增量惩罚的离线离散状态反馈，将上一拍限幅后的力矩命令引入增广状态。角度单位 `rad`，角速度单位 `rad/s`，输出名义力矩单位 `N·m`：

```text
reference = clamp(upright_trim + applied_reference_offset, ±roll_reference_limit)
Omega     = relative_wheel_speed + raw_body_rate
u_raw     = a_act * u_prev
          + k_theta_act * (observer_angle - reference)
          + k_q_act * rate_lp8
          + k_w_act * Omega
          + (1 - a_act) * u_fast          (fast=on 时)
u_base    = clamp(u_raw, ±torque_limit)
u_prev    = u_base
```

实际系数统一由 `app_balance_lqr_coefficients()` 计算，同时用于主递推、平衡参考的力矩增量约束（`delta_u = -k_theta_act * delta_ref + (1 - a_act) * delta_u_fast`）、快补偿注入和 shadow 记忆。

### 响应倍率（`lqr.response_scale`）与轮速倍率（`lqr.wheel_scale`）

设某档位基础系数为 $(a, k_\theta, k_q, k_w)$，响应倍率为 $s \in [1, 1.5]$，轮速倍率为 $w \in [1, 2]$：

```text
a_act       = 1 - s * (1 - a)
k_theta_act = s * k_theta
k_q_act     = s * k_q
k_w_act     = s * k_w * w
```

由于 $s / (1 - a_{\text{act}}) = 1 / (1 - a)$，在线性无限幅条件下改变 `response_scale` **保持低频/DC 状态反馈增益不变**，仅缩短输出记忆时间常数（例如 `profile=0` 下 $s=1.5$ 将时间常数从 52.19 ms 缩至 34.45 ms，代价是高频增益与噪声敏感度上升）。

---

## 2. 四个主反馈档位（`lqr.feedback_profile`）

| `feedback_profile` | 代号 | 来源说明 | 基础记忆 `a` | 基础角度 `k_theta` | 基础角速度 `k_q` | 基础轮速 `k_w` | 典型配套设置 |
| ---: | --- | --- | ---: | ---: | ---: | ---: | --- |
| `0` | **LQR172**（默认） | 11-27 离散增量 LQR 候选 172 | `0.96240251` | `4.81433238` | `1.14856998` | `0.0001425305` | `wheel=1` 或 `1.5`, `response=1` |
| `1` | **J1**（实测基准） | 角度 +10% / 角速度 +15% 联合筛选变体 | `0.96240251` | `5.29576562` | `1.32085548` | `0.0001425305` | `wheel=1.75`, `response=1`, `eq.fc=0.5 Hz`, `fast.profile=2` |
| `2` | **RF2**（独立四系数） | 12-02 四系数独立搜索与边界收缩 | `0.96287024` | `5.22431709` | `1.50480871` | `0.0003036542` | `wheel=1`, `response=1`, `eq.fc=0.5 Hz`, `fast.profile=2` |
| `3` | **D50**（持续受力探索） | D116 向 J1 收缩 50% 四系数候选 | `0.96541750` | `4.83635230` | `1.47950507` | `0.0003342612` | `wheel=1`, `response=1`, `eq.fc=0.5 Hz`, `fast.profile=2` |

> **说明**：
> - `feedback_profile` 1/2/3 是基于多模型族筛选的离散状态反馈变体（RF2 / D50 来自独立四系数搜索后的收缩组合），不是重新求解单个 Riccati 方程得到的全局最优解。
> - 切换 `feedback_profile` **不会**自动联动修改 `lqr.wheel_scale`、`lqr.response_scale`、`equilibrium.cutoff_hz` 或 `fast.profile`（例如单切 `feedback_profile=1` 时默认 `wheel_scale=1`，不同于历史 J1 实测采用的 `1.75`），切换工作档时必须显式给出完整参数组合。

---

## 3. 运行模式、依赖与保护边界

| `lqr.mode` | 行为说明 |
| --- | --- |
| `off` | 运行原控制器（PID 或旧 dynamic），LQR 记忆清零 |
| `shadow` | 原 dynamic ON 驱动实际电机，LQR 在同一输入下维护独立限幅记忆并输出遥测对照，不影响慢参考与实际力矩 |
| `on` | LQR 驱动实际电机；原控制器仅做诊断对照，旧 dynamic 的 K/W/R 不再参与实际输出 |

### 前置依赖与互锁
- 启用 `lqr=shadow/on` 必须同时满足：`observer=on`、`filter=on` 且滤波截止频率在 `4～12 Hz`（所有已实测工作配置均采用 **8 Hz**）。`lqr=shadow` 额外要求 `dynamic=on`。
- LQR 没有旧串级控制器的内部“速度修正/角速度参考”中间限幅（`rate_ref_rad_s=0`），总参考限幅与力矩上限继续执行；倾倒、超速、IMU/CAN 断流、observer 硬拒绝等独立保护不变，故障时直接停机，不自动切回旧控制器。
- 辨识激励注入叠加在 LQR 限幅之后，不进入 LQR 命令记忆 `u_prev`；停止、配置变更或非有限输入均会重置命令记忆。
- 所有参数修改仅在 `STOP`、电机停止确认且活动采集排空后受理，不支持平衡中热切换。屏幕路径：`CONTROL → Dynamic → LQR ...`。

---

## 4. 常用配置与调试命令

默认串口为 `COM11`（可加 `--port COMx`）。所有命令不主动启动平衡电机：

```powershell
# 查看当前 LQR 与参考配置
python tools/bike.py show

# 备份当前配置到 JSON
python tools/bike.py save build/config_backup.json

# 切换到已实测基准 J1（profile=1）
python tools/bike.py set lqr=on lqr.feedback_profile=1 lqr.wheel_scale=1.75 lqr.response_scale=1 `
  filter=on lp=8 observer=on slow=on momentum=shadow `
  equilibrium=on equilibrium.cutoff_hz=0.5 fast=on fast.profile=2

# 切换到静止持载工作配置 D50（profile=3）
python tools/bike.py set lqr=on lqr.feedback_profile=3 lqr.wheel_scale=1 lqr.response_scale=1 `
  filter=on lp=8 observer=on slow=on momentum=shadow `
  equilibrium=on equilibrium.cutoff_hz=0.5 fast=on fast.profile=2

# 回退到基础 LQR172（profile=0）或关闭 LQR
python tools/bike.py set lqr.feedback_profile=0 lqr.wheel_scale=1.5 lqr.response_scale=1 equilibrium.cutoff_hz=0.4
python tools/bike.py set lqr=off
```

---

## 5. 采集与离线公式审计（schema 8）

LQR 非 OFF 时，`ident record` / `bike.py record` 自动使用 **NDB3 / schema 8**（164 字节/帧，500 Hz），详细字节布局见 [二进制采集协议](../guides/DEBUG_BINARY.md#lqr-schema-8)。元数据 `# lqr` 记录实际生效的四个浮点系数及算法标识 `incremental_feedback_v2`。

- **LQR flags 位值**：`1` VALID、`2` SHADOW、`4` ON、`8` TORQUE_CLIPPED、`16` REF_CLIPPED、`32` SEEDED、`64` LEGACY_UNAVAILABLE。
- **离线审计**：
  ```powershell
  python tools/analyze_lqr.py <采集解码后的CSV>
  ```
  自动核验递推公式、独立命令记忆、轮速单位与相邻采样时序（控制计算位于 `driver_motor_tick` 发布新轮速之前，因此审计使用上一行 `wheel_rpm` 加本行 `roll_rate`）、参考选择与限幅比例。`tools/analyze_phase_blocks.py` 也已接入 schema 8 分段频响分析。

---

## 6. 实测验证演进索引

各阶段详细建模依据与实测对比均归档在 [实验分析归档](../studies/README.md)：

1. **LQR172 离线设计与首轮短推/频响验证（2026-11-27）**：八次短推全部恢复，匹配初始状态后恢复时间中位数较旧基线缩短约 23%，同时归一化峰值力矩增加约 16.7% 且出现 3/8 次短暂削顶；0.55 Hz / 0.70 Hz 角速度响应分别降低约 17%～24%。见 [LQR 桥接设计](../studies/04_lqr_and_equilibrium/2026-11-27_lqr_bridge/analysis/IMPLEMENTATION_LQR.md) 与 [首轮实测报告](../studies/04_lqr_and_equilibrium/2026-11-27_lqr_trial/analysis/REPORT.md)。
2. **响应倍率与瞬态筛选（2026-11-29）**：见 [瞬态设计分析](../studies/04_lqr_and_equilibrium/2026-11-29_transient_design/analysis/REPORT.md)。
3. **联合候选 J1 实测基准（2026-12-01）**：在同重物实机对比目标下，J2 未展示一致收益且第二侧加载峰值与限幅占用更高，因此确立 J1 为核心已测基准。见 [联合设计报告](../studies/05_joint_redesign/2026-12-01_joint_design/analysis/REPORT.md) 与 [J1/J2 实测对比](../studies/05_joint_redesign/2026-12-01_J1_J2_compare/analysis/REPORT.md)。
4. **独立四系数重设计 RF2 / D50 实测（2026-12-02）**：同重物重复持载复算显示，D50 撤载峰后 80%→20% 衰减缩短约 16.6%～19.3%（联合恢复缩短约 1.9%～8.4%），但首轮第一侧加载曾出现 1041.4 rpm 及 400 ms 已观测削顶；保留 D50 作为静止持载方向探索配置、RF2 为同条件对照、J1 为回退基准。见 [LQR 重设计报告](../studies/05_joint_redesign/2026-12-02_lqr_redesign/analysis/REPORT.md) 与 [RF2/D50 重复实测报告](../studies/05_joint_redesign/2026-12-02_feedback_pair/analysis/repeat/REPORT.md)。
