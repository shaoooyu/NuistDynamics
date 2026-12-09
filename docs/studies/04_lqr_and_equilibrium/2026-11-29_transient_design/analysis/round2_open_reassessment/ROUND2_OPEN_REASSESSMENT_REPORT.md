# 动量轮平衡自行车第二轮开放式重新评估报告（仅动量轮阶段）

> **边界与阶段约束声明**：本报告严格遵守第二轮评估要求——仅分析与讨论，未修改、编译或烧录任何控制固件，未操作硬件，未覆盖任何历史日志或 `experiments/2026-11-29_transient_design/analysis/` 下既有产物。所有控制建议均限定在**仅动量轮（Reaction-Wheel-Only）**平衡与卸载方案内，不引入前叉转向协同或后轮主动平衡/卸载；车速与转向角仅作为工况识别与状态冻结风险分析信息。

**分析与复现文件**
- 独立计算与仿真脚本：[round2_audit_and_experiments.py](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/round2_audit_and_experiments.py)
- 完整结构化结果：[round2_results.json](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/round2_results.json)
- 关键核查图件：
  - 图 1 实测冲击特征与高电流磁饱和复核：[fig1_real_load_and_saturation_reaudit.png](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig1_real_load_and_saturation_reaudit.png)
  - 图 2 偏载质量/惯量时变、时延与噪声稳健性：[fig2_item_inertia_delay_noise_robustness.png](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig2_item_inertia_delay_noise_robustness.png)
  - 图 3 参考约束工况消融与行进态冻结问题：[fig3_constraint_regimes_and_alternatives.png](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig3_constraint_regimes_and_alternatives.png)

---

## 0. 执行摘要与证据分级总览

| 维度 | 事实（实测与源码直接观测） | 模型/仿真结果（C 内核等价复算） | 未经验证的假说与缺失证据 |
| --- | --- | --- | --- |
| **最新实机配置与现状** | `equilibrium v2 + lqr.wheel_scale=1.5` 已完成 `10 s / 20 s / 60 s` 双侧物品偏载及 `8` 组行进日志（全为 `config version=13, fields=61`）；**零组**实机日志运行过 `lqr_response_scale != 1`（`v14` 仅存在固件源码与文档中） | `round2_audit_and_experiments.py` 通过生产 C 内核等价校验（255 模型 `full.json` 绊倒数 `0` 失配，浮点差异 `< 1e-3 rpm`） | `response=1.25/1.50` 实机瞬态与高频噪声表现完全未经过闭环硬件验证 |
| **真瓶颈定位** | 静态平衡与 `~0.5 Nm` 缓变偏载已可稳定 `60 s`（P95 飞轮 `57.5 / 41.1 rpm`）；实测峰值冲击来自放置接触动态载荷（`hold60` Side 2 达到 `-0.789 Nm = 1.61x` 稳态，`hold20` Side 1 达 `1.97x`），`hold60` 连续削波 `0.420 s`；行进态 `equilibrium.mode=2` 冻结 `38.6%–50.6%` 导致飞轮漂移至 `-1451.8 rpm` | 固定质量外力模型低估了重物偏载的倾覆与失稳风险；`contact048` 加上 `2.5 kg` 物品后 `M0_base` 255 模型失稳从 `19/255` 跃升至 `146/255`，`hesitant048` 从 `0/255` 跃升至 `100/255` | 缺少真实物品的 $(\Delta m, z_{\text{item}}, \Delta J_b)$ 物理标定与 CH040 之外的姿态传感器带宽标定 |
| **早先强结论复核** | `hold60` Side 2 连续 `0.42 s`（`N=206`）维持 `-49.90±0.38 A` 满电流斜坡段直接线性拟合 `dw_abs/dt = -180.485 rad/s^2`，扣摩擦后斜率 `3.675` vs 全程 `3.723 rad/(s^2·A)`，仅下降 `1.29%` | 理想阶跃-释放 Pontryagin 上界在 $\omega_0=0$ 为 `1.267°–4.034°`（对应名义力矩约 `1.56–1.60 Nm`）；`~0.75–0.90 Nm` 失稳边界并非物理常数，而是当前滤波器+迟滞+波形下的控制器边界 | 早期将 `-7.81%` 归因于强磁饱和已被推翻；`-7.81%` 系自由拟合 `tc` 与 `-sign(w)` 共线导致（`hold20` 上同一拟合方法竟反向变成 `+0.95%`） |
| **候选控制对比** | 无 `response` 实机数据；`hold60` 存在明显高频传感器抖动环境 | `M2_resp150` 在 `contact048` 显着降低绊倒率（`19 -> 3/255`），但静止稳态 `>= 8 Hz` 高频力矩噪声 RMS 增加 `+45.9% ~ +46.4%`；`S1_sched150`（条件增益调度）实现 `>= 8 Hz` 噪声 `+0.0%` 增幅且保持 `3/255`；`S2_dob_lead` 在 `2.5 kg` 犹豫放置 `hesitant048` 上仅 `1/255` 失稳且将随机怠速 `rpm_std` 从 `32.39` 降至 `22.74 rpm`（`-29.8%`） | 本轮与旧报告的 255 模型比例均只是特定后验集合内的模型通过计数，**不可**作为真实实机成功率或统计置信区间 |

---

## 1. 现状核查与早先强结论复核

### 1.1 实机与代码核查（Round 2 独立核查）
1. **`lqr_response_scale` 无任何实机数据**：检索全部日志与配置指纹可见（`round2_results.json -> module_a_hardware_audit`），`response_scale_hardware_dir_exists = false`、`v14_response_configs_found = []`。`2026-11-29` 所有实测（包含 `10/20/60 s` 偏载及 `ground_stop_pi4` / `2026-11-29_debug` 行进试验）均运行在 `config version=13, fields=61`（配置校验码 `d93f4c31` / `f003b6a9` / `4c9d0a20`），[LQR_RESPONSE.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/LQR_RESPONSE.md) 中 `v14` 参数尚未在实机上跑过。
2. **数据链与传感器约束依然存在**：在 [2026-11-29_equilibrium_v2_hold60](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_equilibrium_v2_hold60/analysis/REPORT.md) 与前序日志中，本轮复算确认连续 tick `roll_rad` 冻结率高达 **`67.7%`**（`hold10`）、**`66.9%`**（`hold20`）和 **`77.0%`**（`hold60`），缺帧率分别为 `3.28%`、`7.24%`、`4.093%`。任何脱离实机 CH040 刷新粒度去高频加微分增益的方案都必须面对这一链路噪声结构。

### 1.2 早期“7.8% 磁饱和”与“0.75–0.90 Nm 物理极限”复核（Round 2 独立复算）
1. **“7.8% 高电流磁饱和”被证伪为回归共线伪影**：
   - 前序 Stage 1 在 `1127_LQR_impact` 上对 `|Iq| > 15 A` 子集重新自由拟合库仑摩擦参数 `tc`，得到 `tc_hi = -1.136`（符号翻转，全程拟合为 `tc_all = +2.744`），从而压低 `k_iq` 斜率产出 `-7.81%` 假象。
   - **Round 2 独立验证**：若用同一自由拟合方法跑 `1129_hold20`，`tc_hi` 跑到 `+9.949`，表观斜率反而变为 **`+0.95%`**（过线性化），说明误差完全源自 `|Iq|>15A` 片段内 `Iq` 与 `-sign(w)` 强共线。
   - 改用全程标定的固定库仑+粘滞摩擦后，5 次实机运行的高电流斜率降幅全部收窄至可忽视水平（`round2_results.json -> module_a_saturation_reaudit`）：`1127_new_foc` `+0.44%`、`1127_LQR_impact` `+0.19%`、`hold10` `+1.05%`、`hold20` `+0.68%`、`hold60` `+0.50%`。
   - **直接满电流平台验证**：`hold60` Side 2 出现长达 **`0.42 s`**（`t = 163.10..163.52 s`，`N = 206`）的连续 `-49.90±0.38 A` 限幅平台（`u_cmd = -1.5989 Nm`、`w_rel = -169.8 -> -890.3 rpm`、`Vbus = 22.59 V`、`Vq = -2.52 V`）。实测 `dw_abs/dt = -180.485 rad/s^2`，扣摩擦后有效增益 **`3.675 rad/(s^2·A)`**，相对全程 `3.723` 仅下降 **`1.29%`**。因此，在 `50 A` 工作区内**电机力矩线性度保持在 `~1.1%–1.4%` 以内，不存在显著磁饱和**。
2. **“~0.75–0.90 Nm 物理极限”是控制结构边界而非普遍物理极值**：
   - 基于理想阶跃-释放的 Pontryagin 解析上界 $\theta_{\max}(\omega_0) = \frac{u_{\max}}{G}(1 - e^{-\lambda J_w (\omega_{\max} - \omega_0)/u_{\max}})$（`round2_results.json -> pontryagin`），在 $\omega_0 = 0$ 时，`center_p22` / `low_G` / `high_G` 对应静态极限分别为 **`1.529° / 4.034° / 1.267°`**（名义承受等效阶跃力矩 **`1.599 / 1.561 / 1.600 Nm`**）；当 $\omega_0 = 2500\text{ rpm}$ 时才分别衰减到 `1.131 / 0.739 / 1.266` 名义 Nm。
   - 早期报告中的 `~0.80 Nm` 失稳边界实质是当前具体控制链路（`LP8` + `0.4 Hz` 慢参考二阶滤波 + `52.2 ms` 相位滞后 + `0.25 s / 0.15 s` 锐利边缘波形）共同造成的**控制器边界**，并非飞轮硬件的物理极值。
3. **关于“转向能力”与本轮约束边界的区分**：
   - 物理事实：反应飞轮净角动量受 $\pm\omega_{\max}$ 上限约束，长期单向恒力矩最终必饱和；而滚动前轮转向产生地面侧向约束反力不消耗角动量。
   - **但需严格区分**：早期报告把“转向理论可行性”上升为唯一出路属于**未在实机转向控制闭环上验证的推论**；按本轮**仅动量轮**阶段约束，讨论聚焦于**不靠转向协同时，仅动量轮在静止偏载瞬态与已有的行进态之间还能挖掘多少性能与修正哪些代码缺陷**。

---

## 2. 对五个核心问题的独立判断

### 问题 1：目前主要瓶颈究竟是什么？哪些旧问题已经得到解决？

**已解决的旧问题（实测已验证）**：
- **纯缓变持续偏载下的稳态参考跟踪与长时飞轮累积问题已基本解决**：引用 [hold60 REPORT.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_equilibrium_v2_hold60/analysis/REPORT.md)（见 [CURRENT_STATE_AND_NEXT_REVIEW.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/continuation_review/CURRENT_STATE_AND_NEXT_REVIEW.md) 校验），在 `equilibrium v2 + wheel_scale=1.5` 下，1 分钟双侧挂重全流程稳定，单双侧后 `60 s` 飞轮转速 P95 分别为 **`57.5 rpm` / `41.1 rpm`**，净积聚斜率仅为 `+1.027 / +3.414 rpm/s`。`hold60` 两翼稳态等效外力矩高度对称（Side 1 `+0.498 Nm`，Side 2 `-0.491 Nm`），取下（unloading）峰值转速也近乎对称（`798.6 rpm` vs `850.5 rpm`）。

**当前真正的双核心瓶颈**：
1. **瓶颈一：物体接触放置瞬态的非对称冲击 + 大物体高质心惯量耦合（静态/操作工况）**
   - 实测显示真正逼近甚至打满 `-50 A` 限幅的不是静态偏载，而是**单侧放置时的接触冲击**（见图 1，`round2_results.json -> module_a_waveforms`）：`hold60` Side 1 峰值 `+0.601 Nm`（`1.21×` 稳态，峰值 `782.9 rpm`），而 Side 2 峰值冲至 **`-0.789 Nm`（`1.61×` 稳态）**，触发 `-50.99 A` 连续削波 **`0.420 s`**，飞轮骤升至 **`1359.7 rpm`**；`hold20` Side 1 更是达到 `1.97×` 冲击倍增（`0.343 -> 0.674 Nm`）。
   - 物理成因是**单边接触非对称性**：放手/落位时法向力 $N(t) = m_p(g + a_z)$ 可大幅超过 $m_p g$；取下时物体离开车体，$N(t) \ge 0$ 截断了反向过冲。
   - **现行 `wheel_scale=1.5` 下，对瞬态姿态误差与角速度响应偏弱**（[CURRENT_STATE_AND_NEXT_REVIEW.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/continuation_review/CURRENT_STATE_AND_NEXT_REVIEW.md) 所指瞬态瓶颈真实存在）。
2. **瓶颈二：行进态（`equilibrium.mode=2`）参考冻结导致的飞轮持续单向跑飞（结构性源码缺陷，此前报告漏判）**
   - 本轮审计 `ground_stop_pi4`（`fwd50/80/120/140/160`）与 `2026-11-29_debug`（`fwd80/120/160_brake_trial`）共 `8` 组行进日志（全无 `clip_ticks=0`、无报错 `faults=[0]`），发现全部存在 **38.6%–50.6% 时间周期内 `APP_EQ_SOURCE (2048)` 锁死平衡参考**（`eq_source_held_frac` 为 `0.386, 0.506, 0.386, 0.445, 0.400, 0.486, 0.460, 0.452`）。
   - 根因在 [app_balance.c](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c#L324) 与 [app_balance.c](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c#L377) 的耦合逻辑：当启用 `equilibrium.mode == 2` 时，`slow_reference_update` 强制关闭旧版 `moving_bias`；同时进入 [equilibrium_advance](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c#L256) 时，一旦后轮运动（且实测 `rear_actual_peak_rpm` 达到 `73.9–165.1 rpm`，超过 [app_moving_bias.c](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_moving_bias.c#L15) 的 `BIAS_MAX_RPM = 60.0f`），`APP_EQ_SOURCE` 冻结 `eq_candidate`——两套参考机构同时拒止，导致 `lqr_reference_rad` 一半时间完全走平（图 3 Panel B），动量轮只能硬扛转向离心力矩与路面偏移，实测行进中飞轮单向狂飙至 **`-1259.4 rpm`**（`fwd120`）、**`-1451.8 rpm`**（`fwd80_brake_trial`）和 **`-1430.7 rpm`**（`fwd160_brake_trial`）。若未来要在行进条件下加偏载，这个参考真空比稳态增益大小更致命。

![图1：实测双侧载荷冲击倍数、0.42s饱和平台与磁饱和线性度复核](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig1_real_load_and_saturation_reaudit.png)

---

### 问题 2：物品偏载同时改变质量分布和惯量，现有外力模型是否足以评价候选？

**结论：不足以。固定车体 $(\bar{G}, \bar{J}_b)$ 外力矩模型会系统性地高估“高惯量/高质心挂重”工况下的裕度，且可能颠倒部分候选控制器的安全性排序。**

当在高度 $z$ 挂载质量 $m_{\text{item}}$、偏心矩对应 $\tau_{\text{item}} = m_{\text{item}} g y$ 时，车体滚转惯量同步增加 $\Delta J_b \approx m_{\text{item}}(z^2 + y^2)$，重力刚度增加 $\Delta G = m_{\text{item}} g z$。Round 2 在 255 组物理辨识后验模型上通过 C 内核注入时变 $(G(t), J_b(t))$ 进行复算（`round2_results.json -> module_b_item_inertia`，见图 2 Panel A）：

| 工况（255 模型：`trips / 255`，括号内为存活样本峰值转速中位数 rpm） | 仅外力假设 (`0 kg`) | `+0.5 kg` (`z=0.35 m`) | `+1.2 kg` (`z=0.45 m`) | `+2.5 kg` (`z=0.50 m`) |
| --- | --- | --- | --- | --- |
| **`hold048` 缓放**：全 `6` 组控制器 | `0`（`M0: 753.9` / `S2: 629.0`） | `0` | `0` | `0`（`M0: 793.0` / `S2: 662.7`） |
| **`contact048` 冲击** (`-0.48 - 0.90` Nm) — `M0_base` (`resp=1.0`) | `19 (1254)` | `24 (1289)` | `38 (1399)` | **`146 (1494)`** |
| **`contact048` 冲击** — `M1_resp125` (`resp=1.25`) | `5 (1129)` | `7 (1156)` | `14 (1244)` | `61 (1435)` |
| **`contact048` 冲击** — `M2_resp150` (`resp=1.50`) | `3 (1054)` | `3 (1077)` | `5 (1154)` | `32 (1332)` |
| **`contact048` 冲击** — `S1_sched150`（条件响应调度） | `3 (1075)` | `3 (1101)` | `7 (1180)` | `38 (1372)` |
| **`contact048` 冲击** — `S2_dob_lead`（扰动观测+超前） | `4 (1093)` | `4 (1119)` | `9 (1191)` | `48 (1361)` |
| **`hesitant048` 犹豫二次触碰** — `M0_base` | `0` | `0` | `0` | **`100`** |
| **`hesitant048` 犹豫二次触碰** — `M1_resp125` / `M2_resp150` / `S1_sched150` | `0` / `0` / `0` | `0` / `0` / `0` | `0` / `0` / `0` | `56` / `24` / `26` |
| **`hesitant048` 犹豫二次触碰** — `S2_dob_lead` | `0` | `0` | `0` | **`1 (1204.6)`** |

**机理洞察**：
1. 在纯缓放（`hold048`）下，$\Delta G, \Delta J_b$ 仅轻微推高转速中位数，**不会触发失稳**，这解释了为何 `hold60` 缓放挂物一切正常；
2. 一旦伴随接触冲击或犹豫二次放手（`hesitant048`），更大的 $J_b$ 削弱了飞轮力矩产生的姿态角加速度响应 $\ddot{\theta} \approx (\tau_w + \tau_d + G\theta)/J_b$，使纯靠 $(\theta, \dot{\theta})$ 线性反馈滞后，随后更大 $G$ 快速放大倾倒力矩；同时控制器内置固定 `JG_NOM` 估计外扰偏差 $\hat{\beta}$ 也会低估物理倾角；
3. **仅看固定惯量无法发现结构差异**：例如 `hesitant048 + 2.5 kg` 时，`M2_resp150` 失稳达到 `24/255`、`M0_base` 高达 `100/255`，而带残差观测与相位超前的 `S2_dob_lead` 仅 **`1/255`** 失稳。

---

### 问题 3：`response` 候选的瞬态收益对波形、模型、时延、噪声和饱和假设是否稳健？

**总结判断：在模型失配、额外时延和轻度非线性下相对排名稳健（`1.50 > 1.25 > 1.00`）；但在重度高质心惯量耦合和 CH040 真实高频噪声下存在明显的“收益-代价剪刀差”，`response=1.5` 不可直接视作无条件最优解。**

基于 `round2_results.json -> module_d_robustness` 与图 2（Panel B, C, D）的跨维度压力测试：
1. **传输时延敏感性（`+0 -> +8 ms`）**：
   - 在 `contact048` 上增加额外采样/控制环路滞后 `0 / 2 / 4 / 6 / 8 ms` 时，`M0_base` 失稳从 `19 -> 25 -> 30 -> 36 -> 44/255`（存活峰值由 `1254 -> 1415 rpm`）；`M1_resp125` 为 `5 -> 9 -> 13 -> 16 -> 22/255`；`M2_resp150` 为 **`3 -> 3 -> 4 -> 7 -> 11/255`**（`1054 -> 1166 rpm`）；`S1_sched150` 紧跟其后为 `3 -> 4 -> 6 -> 9 -> 13/255`。
   - 短促推力脉冲 `push130` (`+0 / +4 / +8 ms`) 上，`M0` `4 -> 8 -> 13`，`M1` `3 -> 4 -> 6`，`M2` `2 -> 3 -> 4`，`S1` `2 -> 3 -> 4`。
   - 说明在 `<= 8 ms` 时延扰动范围内，适当抬高 `response` 不仅未提前激发高频振荡失稳，反而压缩了相位落后引发的峰值。**但若实机未知时延远高于此或存在更高频结构模态，仍需实测扫频确认。**
2. **执行器非理想斜率（摩擦+饱和压降）敏感性**：
   - 将仿真器执行器分别设定为 `linear`（理想）、`empirical`（实测 `1.4%` 高电流压降+拖拽）和 `stress`（历史误判的 `7.8%` 压降+拖拽），`contact048` 绊倒数：`M0` `19 -> 41 -> 98`；`M1` `5 -> 18 -> 61`；`M2` **`3 -> 8 -> 38`**；`S1` `3 -> 10 -> 44`；`S2` `4 -> 13 -> 48`。增益相对排序一致，但执行器高负荷下所有高增益方案均需承受绝对通过率下降。
3. **核心短板：静止与稳态的高频执行噪声直通放大（Round 2 独立定量发现）**：
   - 在实测 `hold60_preload_35_55s` 静稳偏载残差段、实测基线噪声 `on_baseline` 以及随机怠速噪声下，计算控制输出 `>= 8 Hz` 高频力矩抖动 RMS：
     - `M0_base`: `1.581 mNm` / `1.453 mNm` / `1.386 mNm`（怠速飞轮抖动 `rpm_std = 32.39`）
     - `M1_resp125`: `1.955 mNm` (**`+23.6%`**) / `1.794 mNm` (**`+23.5%`**) / `1.696 mNm`
     - `M2_resp150`: `2.315 mNm` (**`+46.4%`**) / `2.120 mNm` (**`+45.9%`**) / `1.995 mNm`
   - 原因在于现有 [app_balance.c](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c) 直接将 `lqr_response_scale` 线性乘在 $(K_1 e_\theta + K_2 \dot{\theta})$ 全通道上，把稳态时原本来自传感器/CH040 冻结台阶的高频分量一并放大近 `1.5×`。这会直接表现为电机高频电流声、发热增大，甚至触发齿隙敲击感（需实机 `v14` 验证用户主观听感与热耗是否可接受）。

![图2：偏载质量惯量时变、控制时延、执行器斜率降额与稳态高频噪声稳健性矩阵](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig2_item_inertia_delay_noise_robustness.png)

---

### 问题 4：当前参考约束在哪些状态下有帮助、无效或妨碍恢复？

在 [app_balance.c](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c) 的 6 个约束标志中，Round 2 独立消融（`round2_results.json -> module_c_constraints`，图 3 Panel A, B）给出明确分工诊断：

| 约束机制（源码位标） | 有帮助的工况 | 基本无效/沉睡的工况 | 妨碍恢复或存在边界缺陷的工况 |
| --- | --- | --- | --- |
| **`APP_EQ_RANGE`（`±1.0°` 限幅）** | 防止静止或低速下因误触发无限歪斜导致倾倒安全兜底 | 正常标称中心模型下 `hold060` 平衡角 `< 1.0°`，几乎不触碰 | 对 **`lowG < 34` 轻载/高质心车体（13 个后验模型）** 抵消能力受限：`hold060` 中将限幅扩至 `1.25°` 后恢复率从 **`7/13 -> 9/13`**、参考滞后从 `0.505° -> 0.315°`；`hold080` 全集失稳从 `2 -> 1/255`、完全恢复从 `245 -> 249` |
| **`APP_EQ_SLEW`（`1.5°/s` 速率限制）** | 抑制慢参考对快速外部扰动产生高频追随 | `hold060` 期间几乎无影响（0 失稳，动作由二阶 `0.4 Hz` 主导） | 若外扰切换快于 `0.5 s` 且存在明显偏置变化，`1.5°/s` 会略微延迟偏心收敛 |
| **`APP_EQ_TORQUE_GUARD`** | **显著保护重冲载阶段避免持续饱和**：`hold080` 实测关闭此约束后削波时长翻近一倍（`0.368 s -> 0.656 s`），最大触发达 `1.716 s` | `hold060`（`0.60 Nm` 正常缓载）全程 **`guard_s = 0`**，基本不触发 | **双刃剑**：在突然卸重/反向拉回阶段，当前判断未区分向内回零与向外拉偏，直接锁死参考导致 **`ref_lag_max_deg` 从 `0.751°` 恶化到 `1.494°`**。测试改用仅允许向零回归解锁的 **`inward_unwind`** 变体后，`guard_s` 从 `1.716 -> 0.914 s`，滞后由 `1.494° -> 0.941°` 且削波控制在 `0.524 s`，`hold080` 失稳同为 `2/255` |
| **`APP_EQ_RESERVE`（`0.5 s` 转速储备裕度）** | 在高预载工况（`preload_2150_hold060`）下按预期触发长达 `0.638 s` 做保护，且 `0/255` 无副作用 | 常规中低转速缓载（`hold060`、`hold080`）下 **`reserve_s = 0`** 完全沉睡 | 无直接负面证据，仅作高轮速边界保护；但在重冲击下相比轮速饱和提前抢占参考调整权有限 |
| **`APP_EQ_RESIDUAL`** | 配合 `APP_EQUILIBRIUM_RESIDUAL_LEAK_PER_S = 0.10` 在长期持续静稳下压住残差零漂 | 短冲击期间影响微弱 | 若漏泄过快，在极重持续负载下会轻微留存残余稳态转速，当前 `0.10/s` 量级温和可控 |
| **`APP_EQ_SOURCE`（`2048` 输入门控）** | 本意是在有后轮速度或非静止时暂停静态偏心辨识，防止转向离心力误学为永久倾角 | 严格静止（`stopped_ms >= 1000` 且 `|v_rear| <= 60`）时保持放行 | **结构性故障**：在行进 `equilibrium.mode=2` 时同时阻断 `moving_bias` 和 `equilibrium_advance` 导致 **`38.6%–50.6%` 时间参考彻底失灵**，实测飞轮跑飞至 `-1451.8 rpm`（见瓶颈二与图 3 Panel B） |

---

### 问题 5：在“仅动量轮”阶段，是否存在比继续单纯调高 `response` 倍率更值得推进的方案？

**回答：存在三个高确定性、可逐步推进的结构优化方向（完全不涉及前叉转向协同或后轮主动平衡/卸载）：**

1. **工程最优先且最低风险替代：`S1_sched150`（基于姿态角/角速度误差包络的条件 `response` 调度）**
   - **做法**：不全局乘以固定 `response=1.5`，而在 `|e_theta|` 与 `|gyro|` 超过小静区阈值时平滑过渡至 `1.5×`（即大冲击瞬态给足 `1.5×`，静稳小误差保持 `1.0×`）。
   - **收益**：在 C 内核仿真上保留了 `M2_resp150` 约 `~90%` 的瞬态抗冲能力（`contact048` 同样为 **`3/255` 失稳** vs 基线 `19/255`，延迟 `+8 ms` 下 `13/255` vs `M0 44/255`），**同时将静止和静稳偏载 `>= 8 Hz` 高频力矩抖动完全清零（增幅 `+0.0%`，`1.581 / 1.453 / 1.386 mNm` 维持原样，vs `M2_resp150` 的 `+46.4%`）**（图 2 Panel D & 图 3 Panel C）。
2. **应对重物惯量不确定与消除高频抖动的进阶替代：`S2_dob_lead`（扰动观测器前馈 + 轻度相位超前）**
   - **做法**：利用飞轮-车体动力学低通扰动估计结合姿态角加速度补偿，取代暴力抬高反馈高频增益。
   - **收益**：在 `2.5 kg` 犹豫二次放手（`hesitant048 + item_inertia`）下唯一压住失稳，仅 **`1/255` 绊倒**（对比 `M0` `100/255`、`M2` `24/255`、`S1` `26/255`），且将随机传感器噪声下的怠速飞轮晃动 `rpm_std` 从 `32.39 rpm` 压低到 **`22.74 rpm`（`-29.8%`）**，高频力矩仅增 `+13.8%`（图 3 Panel C）。代价是需要准确标定/整定观测器带宽，验证周期略长于 `S1`。
3. **行进态与卸载态必须同步修补的两个参考机制缺陷**
   - **行进态参考衔接修复**：解除 `equilibrium.mode == 2` 下 `moving_bias` 被完全关死而 `APP_EQ_SOURCE` 又半程锁死的真空，允许在 `mode=2` 动车期间退回基于转向角/车速前馈或可限幅低带宽参考更新（仅用转向角/车速做状态读取或零位前馈估计，不控制前叉转向或后轮平衡）。
   - **`inward_unwind` 解除 `TORQUE_GUARD` 单向锁滞**：允许当 `eq_candidate` 明显朝消除已积累倾角/零偏方向移动时提前放行参考回退，实测仿真中在不损失峰值抗饱和能力的前提下将 `TORQUE_GUARD` 滞留时间砍半（`1.716 s -> 0.914 s`）。

![图3：参考约束消融对比、行进态APP_EQ_SOURCE冻结实测证据与仅动量轮候选架构帕累托前沿](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/fig3_constraint_regimes_and_alternatives.png)

---

## 3. 确定性、不确定性与证据来源说明

1. **本轮独立计算 vs 既有报告引用边界**：
   - **本轮独立计算（[round2_results.json](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/round2_results.json)）**：全部固件配置版本号审计、8 组行进日志 `eq_source_held_frac` 与飞轮漂移、5 组实机日志固定摩擦再标定与 `hold60` `0.42 s` 平台直接斜率测算、255 组模型上 `item_inertia` / `delay` / `actuator_slope` / `CH040 noise` / `constraint ablation` C-kernel 全量仿真、Pontryagin 边界解析复算。
   - **引用既有报告核实**：`hold60` P95 `57.5 / 41.1 rpm` 与净斜率 `+1.027 / +3.414 rpm/s`、255 组物理辨识后验集合及 `full.json` 原始对比清单引用自 [2026-11-29_equilibrium_v2_hold60](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_equilibrium_v2_hold60/analysis/REPORT.md)、[CURRENT_STATE_AND_NEXT_REVIEW.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/continuation_review/CURRENT_STATE_AND_NEXT_REVIEW.md) 与 [2026-11-29_transient_design/analysis/REPORT.md](file:///D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-29_transient_design/analysis/REPORT.md)。
2. **不可辨识或缺失证据（明确不编造置信概率）**：
   - **255 模型通过率（如 `3/255`）≠ 实机成功概率**：255 模型是从历史试验辨识出的参数集（共享同一个简化刚体近似，未独立测量真实比赛货物 $(\Delta m, z_{\text{item}}, \Delta J_b)$，也未独立扫频实机延迟及 CH040 在高振工况下的真实传输丢包演化）。
   - **`response != 1` 实机表现完全缺失**：目前没有一组 `v14` 实机测试数据。实际传感器齿隙/高频啸叫、CH040 锁步抽样对微分倍率的放大程度只能在实机上看到。

---

## 4. 下一步最小可行试验、推进路线与决策阈值

### 4.1 立即可以做的离线/准备动作（无刷机风险）
1. 测量拟挂载“比赛/测试物品”的三个物理量并记录：**质量 $m_{\text{item}}$、相对地面/轴线质心高度 $z_{\text{item}}$、固定位置横向偏距 $y_{\text{item}}$**（只需秤与尺即可算出 $\Delta G$ 与 $\Delta J_b$，把 255 模型的 `2.5 kg` 盲猜收敛到真实工况）。
2. 检查行进日志中 `equilibrium.mode=2` 冻结问题与现有 `app_moving_bias.c` 逻辑耦合，为行进态设计好纯前馈/低通兜底切换补丁备选方案（不急于在本轮改固件）。

### 4.2 最小实机补测计划与可检验判定标准（无需大规模补测）

| 试验序列 | 最少动作 | 验证假设 | 明确判定标准（推进 / 修改 / 回退） |
| --- | --- | --- | --- |
| **Test A：`response` 噪声-瞬态基线校验**（静止 + 单侧轻放） | 依次跑现行 `response=1.0`（对照）、`1.25`、`1.50` 各 `1` 组完整静止 `20 s` + 双侧落放测试 | 验证实机上高频噪声放大是否与仿真 `+23.6% / +46.4%` 一致，及瞬态峰值转速下降幅度 | **采用 `1.25/1.50`**：静止期无刺耳电机抖动/热飙升，峰值轮速下降且无高频 `u_cmd` 连续贴边；**切向 `S1_sched150`**：若 `1.50` 瞬态稳，但静止出现高频啸叫/电流毛刺暴涨（`>=8 Hz RMS` 实测升幅 `>30%`）即升级为误差死区调度 `S1`；**止损**：若 `1.50` 触发实机未知延迟振荡则立即退回 `1.0` 并重点排查 CH040/环路时延 |
| **Test B：重物快速接触与犹豫二次触碰试验** | 用实际最重物按“干脆轻放”和“犹豫二次微碰”各测 `2` 次 | 检验固定 `JG_NOM` 的当前控制器在大 $(\Delta G, \Delta J_b)$ 下是否如模型预测般急剧恶化 | 若“干脆放”稳而“犹豫二次碰”大滑坡，直接证明核心短板已是**变惯量补偿不足**，跳过继续盲调 `response` 倍率，优先推进 `S2_dob_lead`（扰动观测前馈补偿） |
| **Test C：行进态参考衔接诊断**（如后续需要带偏载行驶） | 在 `ground_stop` 行进试验中记录 `eq_source_held_frac` 与零偏收敛变化 | 确认解除 `APP_EQ_SOURCE` 冻结真空后轮速累计是否被消减 | 若 `eq_source_held_frac` 依然 `> 30%` 且轮速持续跑飞超 `±600 rpm`，需在下一步固件迭代中优先解决 `mode=2` 真空后再谈行进态抗偏载 |
