# 动量轮平衡自行车项目开放式重新评估报告（OPEN REASSESSMENT）

> **评估原则**：本报告严格执行两阶段独立重评估流程：第一阶段仅基于源码（`User/`、`FOC/User/`、`NuistDynamics.ioc`）、物理第一性原理与原始 CSV/JSON 实测数据独立推导并保存 [FIRST_PASS.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/FIRST_PASS.md)（生成于 `stage1_metrics.json` 同期，先于任何历史报告阅读）；第二阶段才对历史报告、未提交补丁（`equilibrium v12`）及仿真脚本进行交叉核验，并在 255 模型不确定性包络与 4 极端跨度非线性模型上完成 `C0`–`C5` 公平闭环评测（[stage2_cross_check_and_envelope.py](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage2_cross_check_and_envelope.py)）。本轮不修改任何控制固件或硬件配置。

---

## 1. 核心结论与最优先事项

1. **短推性能已足够，持续受力/积速/撤力问题的首要症结既不是单一参数太保守，也不只是一处代码门控——而是“控制器结构性错配 + 未暴露的静止物理墙 + 被忽视的 6 轴传感与转向通道”**：
   - **当前已部署的 `slow_ref`（`0.2° / 0.006°/s`）与工作区未提交的 `equilibrium v12` 都挂在 `APP_SLOW_MOTION` + `quiet_ms >= 2000 ms` 静默门控之后**（[app_balance.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c#L270-L306)）。在贴近实际的 `0.60 N·m` 持续侧推（0.25 s 建立 + 12 s 保持 + 0.15 s 撤力）255 模型集合下：`C0_current` **251/255** 触及 `3000 rpm` 跳闸（门控阻塞中位时长 `3.44 s`）；工作区未提交的 `C1_eq_v12_coded` **248/255** 照样跳闸（门控阻塞 `3.61 s`）。历史 [sustained_load/REPORT.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/sustained_load/REPORT.md) 与 [IMPLEMENTATION_REPORT.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-28_equilibrium_reference/analysis/IMPLEMENTATION_REPORT.md) 未发现该失效，是因为其测试仅采用了 **`0.08 / 0.15 / 0.25 N·m` + `1.0 s` 极缓斜坡**（复算实证：该测试下 `eq_v12` 的 `motion_hold_s = 0.00 s`）。
   - **把“慢参考放宽到纯积分大倾角”同样无法解决问题**：在 `0.60 N·m` 下，仅把 `slow_ref` 去门控并扩幅至 `±1.2°`（`C2_integral_wide_ungated`）虽然能扛住保持阶段，但在 `0.15 s` 突然撤力时因为积分回归迟缓而产生剧烈反冲超调，仍导致 **166/255** 跳闸、**0/255** 在窗口内达标恢复。
   - **真正需要解决的结构目标**：建立**基于角动量守恒的无门控扰动/平衡角观测器（MDOB） + 与飞轮动能联动的动态安全倾角限幅 + 向零位非对称快释放（`C4`）**，在 `0.60 N·m` 255 模型下实现 **0/255 跳闸、244/255（95.7%）全恢复、峰值转速中位数 `1092.0 rpm`**。
   - **同时必须正视静止动量轮的两堵刚性物理墙**：
     1. **瞬间捕捉墙**：以实测 `>15 A` 存在 **~7.8% 磁饱和**后有效峰值力矩 $\tau_{\max,\text{actual}} \approx 1.48\text{--}1.51\,\text{N}\cdot\text{m}$ 计，快速施加超过 `0.75–0.90 N·m` 的侧推（含 0.25 s 冲击与后续 `0.15 s` 骤撤），没有任何纯静止飞轮控制器能避免撞上饱和倾倒墙（`0.95 N·m` 骤增或缓增+骤撤下，`C0`–`C4` 跳闸 **240–255/255**）。
     2. **撤力倾角墙**：静止平衡外力 $\tau_{\text{ext}}$ 时稳态需倾靠 $\Delta\phi_{\text{bal}} = -\tau_{\text{ext}} / G_{\text{eff}}$；一旦骤撤，车体直接暴露于 $|\tau_g| = G_{\text{eff}}|\Delta\phi_{\text{bal}}|$。绝对极限为 $|\Delta\phi| < \tau_{\max,\text{actual}}/G_{\text{eff}} \approx 1.1^\circ\text{--}2.0^\circ$（动态安全上线约 **`1.1°–1.2°`**）。
   - **行进/转向是根本性结构出口**：静止中“转向偏转 $\delta$”会通过前叉几何改写 $\phi_{\text{eq},0}(\delta)$；行进中（$v > 0.2\,\text{m/s}$）转向离心力矩是**唯一不饱和的滚转力矩源**。在 `v = 1.5 m/s`、`1.80 N·m` 持续推力（已超过静止物理天花板）下，纯飞轮 `C4` **4/4** 在 `<1 s` 倾倒；引入“滚转 PD + 飞轮转速直馈转向退饱和（`k_sw * w_meas`）+ 慢积分”的 `C5_coord_steer_moving` 实现 **0/4 跳闸、4/4 恢复**，峰值转速中位数仅 **`884.4 rpm`**、最大倾角 **`0.421°`**、零饱和。
   - **不可忽视的观测器隐患**：[driver_imu.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/driver_imu.c#L100-L125) 每 2 ms 从 CH040 完整解析了 6 轴 `acc[0..2], gyr[0..2]` 却主动丢弃 4 轴，导致全系统依赖存在 **68.6%–96.6% 帧冻结**、`±0.015°` 微幅衰减 **>96%** 的黑箱 `eul[1]`（且 `bias_ki=0` 使 `PREDICTION_TIMEOUT` 占 67.7%–93.3%）。继续依赖单一 `eul[1]`，未来转向与行进必遇视垂线与死区陷阱。

---

## 2. 证据分级、独立初评与历史交叉核验

为防止把参数假定或局部拟合当成已知事实，所有证据按可靠性分为四层：

| 证据等级 | 核心事实与定量结果 | 来源文件 |
| :--- | :--- | :--- |
| **A. 原始实测与源码直接确证** | 1) 旧盘 `10` 次标定 $\dot{\omega}_w/I_q = 4.7545 \pm 0.0405\,\text{rad/(s}^2\cdot\text{A)}$，滑行减速度 `3.586 rad/s²`（库仑阻尼 `~0.0238 N·m`）；<br>2) 新盘高电流冲击（`LQR172_on_impact`, `|Iq|` 达 `50.05 A`）全段 $\dot{\omega}_w/I_q = 3.7133$，$|I_q|>15\,\text{A}$ 降至 `3.4233`（**-7.81% 磁饱和**）；$k_e \approx 0.0198\,\text{V/(rad/s)}$；<br>3) `0.55/0.70 Hz` 电流跟踪 `|Iq/Iq_cmd| = 0.994–1.006`，相位滞后仅 `-0.1° ~ -0.7°`；<br>4) CH040 `eul[1]` 静止 180 s 冻结 **96.6%**（陀螺均值 `-0.00046°/s`, std `0.081°/s`），闭环冻结 **68.6%–95.5%**，微扰 `|eul[1]/(Q/jω)| = 0.004–0.038`；<br>5) `LQR172_on_impact` 8 次短推峰值 `+565.9 / -675.2 rpm`、偏角 $\le 0.65^\circ$、`144` ticks 限幅均稳健恢复；<br>6) `slow_ref` 阻塞机制实测验证：`reserve_on_impact` 中 `momentum` `mean_rpm_max = 668.8 < 1200 rpm`，`pressure_frac = 0.0, coord_frac = 0.0`；`20261118_e5ebac` 运行 3.5 s 即因转速达 `2000.2 rpm` 触发 `fault=4` 停机；`20261120_609925` 后轮曾跑至 `-361.6 rpm` 且单次持续事件拉至 `-2555.6 rpm`。 | [stage1_metrics.json](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage1_metrics.json)<br>[app_balance.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_balance.c)<br>[driver_imu.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/driver_imu.c) |
| **B. 无参数依赖物理推导** | 1) 绕胎接地点总角动量守恒：$J_w\dot{\omega}_{w,\text{abs}} + J_b\ddot{\phi} = G_{\text{eff}}(\phi - \phi_{\text{eq},0}(\delta)) + \tau_{\text{ext}} + \tau_{\text{cent}}$；<br>2) `LQR 172`（[config.h](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/config.h#L67-L71)）稳态等效直流比例 $(1-0.9624025)^{-1} = 26.5975$ 倍，$\tau_u \approx 53.2\,\text{ms}$，$K_\phi/K_w = 33778\,\text{s}^{-1} \implies$ **未补偿 `1°` 平衡偏置需 `5630 rpm`**，`3000 rpm` 对应仅 **`0.533°`**；<br>3) Routh-Hurwitz 条件要求静止线性静态 $K_w < \frac{J_w K_q (K_\phi - G_{\text{eff}})}{J_b K_\phi}$ 且受 `LP8` + `53 ms` 滤波器相移进一步压缩；<br>4) 静止持续受力撤力极限 $|\Delta\phi_{\text{bal}}| < \tau_{\max,\text{actual}}/G_{\text{eff}}$。 | [FIRST_PASS.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/FIRST_PASS.md)<br>[config.h](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/config.h) |
| **C. 交叉核验与非线性包络仿真** | 1) 历史 `P22` 中心值 $G=59.94, J=3.146, J_w=0.00859$ 拟合微扰高频，但本轮去趋势运动学独立复算显示两场次偏移 **14%–25%**（`bridge` `752.1/645.2` vs `trial` `937.4/732.3`）；<br>2) 历史 `P22` 报出的 $\tau_w = 17.3\,\text{ms}$ 并非 FOC 电流环慢（实测相移 `<0.8°`），主要源于 [app_control.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_control.c) CAN 转速缓存与微幅预滑摩擦；<br>3) 在计入 `>15 A` 7.8% 磁饱和、`0.0235 N·m` 摩擦、`LP8`、CAN 1 拍延迟后的 255 模型 + 4 跨度非线性模型中，对比得出 `C0`–`C5` 量化表现。 | [stage2_results.json](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage2_results.json)<br>[REPORT_P22.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/REPORT_P22.md) |
| **D. 当前不可辨识项（缺口）** | 1) 质心等效高度 $h_{\text{com}}$ 与轮胎侧向接触微刚度 $k_{\text{tire}}$ 不可从 $\pm 0.015^\circ$ 微扰单独分解（去趋势两频解 $G_{\text{eff}} \approx 41.5, J_b \approx 3.72$ vs 大冲击恢复 $53\text{--}76, J_b \approx 1.25\text{--}1.64$）；<br>2) 实机舵角对平衡零偏曲线 $\phi_{\text{eq},0}(\delta)$ 及舵机实际机械滞后（平台具备实际转向角获取能力，但当前 `User/` 控制与采集链路尚未接入 $\delta_{\text{meas}}$）；<br>3) 实机可控持续外推保持 + 骤撤的实测跌倒边界；<br>4) 静止转歪龙头单向积速的归因占比（H1 机械拖距几何偏移 vs H2 IMU 安装横滚/偏航交叉耦合 vs H3 欧拉死区+弱拉回）。 | [FIRST_PASS.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/FIRST_PASS.md) |

---

## 3. 问题重定义与四类工况工程指标

原路线把问题窄化为“调整慢参考参数去消转速”，建议重定义为**四工况统一的多目标平衡与动量管理问题**：

| 工况代号 | 物理场景 | 必须同时满足的验收指标 | 控制核心矛盾 |
| :--- | :--- | :--- | :--- |
| **S1** | **短时冲击推撞**（$0.25\,\text{s}$ 脉冲） | 无倾倒（$|\phi|<15^\circ$）、无 `3000 rpm` 跳闸；`3–5 s` 内转速回落至 `<100 rpm`；偏角峰保持紧凑。 | 不能为追求慢速消旋而牺牲内环带宽与相位裕度。 |
| **S2** | **持续侧向受力 + 突然撤力** | 保持期飞轮转速稳态趋零（如 `<150 rpm`）；`0.15 s` 骤撤后不超 `3000 rpm`、不失控，恢复至稳定（$\|\text{rpm}\|<100, \|\phi\|<0.05^\circ, \|q\|<0.3^\circ/\text{s}$）时间尽可能短。 | 静止要消旋就必须反倾 $\Delta\phi_{\text{bal}} = -\tau_{\text{ext}}/G_{\text{eff}}$，但反倾又直接消耗撤力后的可执行器余量。 |
| **S3** | **静止时转向偏转**（$\delta \neq 0$） | 允许任意转向偏角下 $\phi_{\text{ref}}$ 在 `1–2 s` 内跟踪新机械平衡角 $\phi_{\text{eq},0}(\delta)$，飞轮不单向积速触发 `3000 rpm`。 | 现有 `0.2°/0.5°` 门控慢参考无法覆盖拖距零偏，且缺少 $\delta$ 前馈。 |
| **S4** | **行进与转弯**（$v > 0.2\,\text{m/s}$） | 利用前叉转向 $\delta$ 的离心力矩持续为飞轮退饱和，使可扛持续侧向力矩**突破静止物理极限**（实测目标 `1.80 N·m @ 1.5 m/s` 不超限）。 | 单独仰仗飞轮无法提供地面外力矩支点；体倾角双偏置会与转向力矩双重计数产生震荡。 |

---

## 4. `C0`–`C5` 公平闭环基准对比（255 模型 + 4 跨度非线性仿真）

为回答“问题到底出在哪、哪类结构才有效”，我们在相同非线性对象（含实测磁饱和、库仑阻力、`LP8`、CAN 1 拍转速滞后）下对比了六种候选方案：

- **`C0_current`**：现网 `LQR172` + `slow_ref`（`0.2° / 0.006°/s`, `APP_SLOW_MOTION`, `momentum`）。
- **`C1_eq_v12_coded`**：工作区未提交的 `equilibrium v12` 原代码实现（含 `β` 公式，但**实际仍嵌套在 `APP_SLOW_MOTION` + `quiet_ms >= 2000` 门控内**，`limit=0.5°`, `slew=0.08°/s`）。
- **`C2_integral_wide_ungated`**：拆除所有运动门控、仅把旧纯积分器参数放宽至 `limit=1.2°, ki=1.2e-5, slew=0.8°/s`（验证“只放大旧慢参考行不行”）。
- **`C3_static_Kw_x5`**：保持 $\phi_{\text{ref}}=0$，尝试纯线性把静增益 $K_w$ 放大 `5×`。
- **`C4_MDOB_viability`（静态主推架构）**：**彻底去除 `APP_SLOW_MOTION` 与 `quiet_ms` 死锁**；使用二阶临界阻尼平滑微分估出实时广义平衡角 $\beta = \phi_{\text{LP}} - \frac{J_b}{G}\dot{q}_{\text{LP}} - \frac{J_w}{G}\dot{\omega}_{w,\text{LP}}$，叠加平静门控下的小残差校准（限幅 `±0.04°` 且回归零区渐衰），接入**随飞轮高转速自动降额的安全倾角钳位（`1.15° -> 0.35°`）** 与 **非对称回撤斜率（向外 `1.5°/s` 稳健跟进、向内 `4.0°/s` 快速撤力回正）**，以及**饱和反方向禁止防误拖保护**。
- **`C5_coord_steer_moving`（行进协同架构）**：$v > 0.2\,\text{m/s}$ 时退出体倾偏置（体参考衰减归零防止双重计数），由前叉转向执行 `δ = clip(3.0*θ + 0.65*qf + 0.0014*ω_meas + δ_int, ±25°)`，利用 **飞轮转速直馈转向退饱和** + 慢积分完成离心力矩卸载。

### 4.1 关键基准数值总表

| 工况与测试集合 | 方案 | 跳闸 / 总数 | 达标恢复 / 总数 | 门控阻塞中位数 (s) | 峰值转速中位数 (rpm) | 保持末转速 (rpm) | 恢复耗时中位数 (s) | 滚转峰中位数 (°) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **S1 短推** (`1.30 N·m×0.25 s`, `4` 模型) | `C0` / `C1` | 0/4 / 0/4 | 3/4 / 4/4 | 0.78 / 0.78 | 474.7 / 473.4 | 39.6 / 39.5 | 4.93 / 4.93 | 0.43 / 0.43 |
| （所有静止方案短推均可用） | `C3` / `C4` | 0/4 / 0/4 | 4/4 / 4/4 | 0.00 / 0.00 | 549.7 / 503.7 | 43.6 / 41.3 | 2.28 / 4.14 | 0.62 / 0.41 |
| **S2 缓推** (`0.25 N·m`, `255` 模型) | `C0_current` | 1/255 | 0/255 | 0.94 | 1296.2 | 931.0 | — | 0.41 |
| （历史报告所测量级） | `C1_eq_v12_coded` | 0/255 | 0/255 | 0.00 | 656.2 | 182.2 | — | 0.35 |
| | `C4_MDOB_viability` | **0/255** | **249/255** | 0.00 | 398.2 | **62.7** | 9.47 | 0.35 |
| **S2 中强持续推** (`0.60 N·m`, `0.25 s` 建立, `255` 模型) | `C0_current` | **251/255** | 4/255 | **3.44** | 3000.2 | — | — | 0.44 |
| | `C1_eq_v12_coded` | **248/255** | 7/255 | **3.61** | 3000.1 | — | — | 0.45 |
| | `C2_integral_wide_ungated` | **166/255** | 0/255 | 0.00 | 3000.1 | 124.3 | — | 1.18 |
| | `C3_static_Kw_x5` | 0/255 | **255/255** | 0.00 | 870.9 | **673.5** | 1.75 | 0.95 |
| | **`C4_MDOB_viability`** | **0/255** | **244/255** | 0.00 | **1092.0** | **50.7** | 9.16 | 0.97 |
| **S2 超墙持续推** (`0.95 N·m`, 快/缓保持+`0.15 s` 骤撤, `255` 模型) | `C0` / `C1` / `C2` | 255/255 | 0/255 | 0–2.53 | 2052–3001 | — | — | 0.46–14.9 |
| | `C3` / `C4` (骤建) | 240 / 249 | 15 / 1 | 0.00 | 2117 / 2178 | — | — | 14.9 |
| | `C4` (1.5s 缓建+骤撤) | 249/255 | 0/255 | 0.00 | 2142.9 | **45.5 (保持完)** | — (撤力倾倒) | 14.9 |
| **S3 静止转弯偏置** (`+0.80°`, `4` 模型) | `C0` / `C1` | 4/4 / 3/4 | 0/4 / 0/4 | 2.14 / 2.55 | 3000.3 / 2486.5 | — | — | 0.53 / 0.77 |
| | `C4` 无前馈 / `+90%舵角前馈` | **0/4** / **0/4** | 1/4 / **3/4** | 0.00 / 0.00 | 1230.0 / **173.1** | 240.0 / **78.9** | 8.93 / **3.29** | 1.14 / **0.13** |
| **S4 行进强持久力** (`1.80 N·m @ 1.5 m/s`, `4` 模型) | `C4` (仅飞轮) | **4/4** | 0/4 | 0.00 | 1624.8 | — | — | 14.95 |
| | **`C5_coord_steer_moving`** | **0/4** | **4/4** | 0.00 | **884.4** | **42.7** | **8.98** | **0.42** |

![持续推力对比与行进转向解耦退饱和](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/sustained_push_release_comparison.png)

![静止持力加骤撤恢复包络对比](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/recoverability_envelope.png)

### 4.2 重点结构洞见：为什么“只调参数”与“静态 $K_w$”都会撞墙？

1. **`C1`（工作区未提交代码）并不比 `C0` 强多少，症结就在同一堵逻辑门**：在 `0.60 N·m` 激励下，外力瞬间把 $|\phi - \phi_{\text{ref}}|$ 推过 `0.25°`，`APP_SLOW_MOTION` 立即复位静默计时器，使 `equilibrium_advance()` 完全停工，直至飞轮跑到 `3000 rpm` 跳闸（仅比 `C0` 少跳 3 个模型）。
2. **`C3`（强静态 $K_w \times 5$）是“假成功、高积速”**：虽然在 `0.60 N·m` 保持阶段不跳闸，但依靠车身倾靠与 `673.5 rpm` 飞轮稳态转速死扛，未满足“持续受力不积速”目标，且实机上因高 `K_w` 对大模型失配（$J_b$ 偏大或 `LP8` 相位余量不足）有振荡风险；在短推 `S1` 下滚转摆幅也是 `C4` 的 `1.5 倍`（`0.62° vs 0.41°`）。
3. **`C4` 的局部不达标模型（11/255 未在 35 s 内稳态 `<0.05°`）的机理**：并非失稳或跳闸，而是在极端低刚度模型（$G \approx 28\text{--}33$）与校准残差 `±0.04°` 下，`35 s` 截止时刻转速或角度刚处在 `~55 rpm / ~0.04°` 的慢衰减尾巴上（已稳定站在零位附近，保持末速度仅 `50.7 rpm`）。

---

## 5. 立即可开展工作、最小 3 项补测与决策树

### 5.1 无需新硬件或新实验即可马上推进的工作（0 现场风险）

1. **修复工作区未提交 `equilibrium v12` 的死锁并升级为 `C4` 规范**：
   - 将 `equilibrium_advance()` 从 `APP_SLOW_MOTION` 与 `slow_quiet_ms` 中解耦；
   - 增加动态安全倾角限幅（依据实机标定 $G_{\text{eff}}$ 初设 `1.10°`、按轮速超 `1400 rpm` 线性降额）+ 非对称快释放（向外 `1.5°/s`，回零 `4.0°/s`）+ 饱和方向防误拖护栏；
   - 小残差缓慢积分只保留在冷静区间并限幅 `±0.04°` 且空载渐消。
2. **打通遥测盲区（不改控制环路、只增采样视野）**：
   - 在 [driver_imu.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/driver_imu.c) 与 [app_capture.c](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/app_capture.c) 保留已解析出的 3 轴加速度计 `acc[0..2]` 与 3 轴陀螺 `gyr[0..2]` ，并将平台可获取的实际转向角 $\delta_{\text{meas}}$ 与转向指令同步接入采集链路；
   - 利用无感静止期对比自研互补滤波（纯重力矢量+陀螺去偏）与 CH040 `eul[1]`，评估能否在下一版观察器中摆脱 `eul[1]` 死区冻结与转弯视垂线污染。

### 5.2 最小化 3 项补测协议与硬决策树

仅在现有日志无法区分的位置设计 **3 项轻量级闭环测试**（全部耗时 < 30 分钟）：

| 编号 | 测试内容与采集量 | 为什么必须测（消歧目标） | 实测结果如何直接决定工程路线（决策树） |
| :--- | :--- | :--- | :--- |
| **T1** | **静止分段打舵测试**（60 s，开启 6 轴原始 `acc/gyr` 与实际转向角 $\delta_{\text{meas}}$ 录波）：在平衡状态依次维持 $\delta \in \{0^\circ, +15^\circ, 0^\circ, -15^\circ, 0^\circ\}$ 各 `10 s`。 | 直接区分静止转歪龙头单向积速的三竞争假设（H1 机械几何 $\phi_{\text{eq},0}(\delta)$ vs H2 IMU 偏角交叉耦合 vs H3 `eul[1]` 死区）。 | 1) 若 `acc_y/acc_z` 与 $\phi_{\text{eq}}$ 呈清晰奇函数反比（$|\phi_{\text{eq}}| > 0.3^\circ$）：确认 H1 主导 $\implies$ **开启 `C4` + `δ→φ_eq0` 查表前馈**（仿真预测积速可降 85%）；<br>2) 若仅 `eul[1]` 与 `acc` 计算倾角显著偏离或长期不变：确认 H3 $\implies$ **立刻在 `observer` 引入 `acc` 融合并激活极小 `bias_ki`**。 |
| **T2** | **静态已知倾角/横向拉力标定**（约 `0.4°, 0.8°, 1.1°` 稳态静测测力计拉力 + 力臂，10 分钟）：不依赖高频辨识，直接由 $\tau_{\text{ext}} = G_{\text{eff}}|\Delta\phi_{\text{bal}}|$ 测得大倾角刚度。 | 彻底打破 $\pm 0.015^\circ$ 微扰与大冲击之间 $G_{\text{eff}} \in [41, 76]$ 的辨识鸿沟，锁定 `JG_NOM` 与撤力红线精确值。 | 测得真值 $G_{\text{eff,real}}$ 后，安全静止撤力极限直接定死为 $0.75 \times (\tau_{\max,\text{actual}} / G_{\text{eff,real}})$；若 $G_{\text{eff,real}} \ge 65$（倾角红线 `< 1.0°`），必须收窄 `C4` 的 `base_safe` 至 `0.95°` 以下以保撤力安全。 |
| **T3** | **受控持续力 + 骤撤基准试车**（在有防倾倒保护绳下，由测力计给定 `0.40 N·m`、`0.70 N·m` 保持 `8 s` 后快撤，启用 `C4`）： | 验证 `C4` 的实机飞轮回撤峰值、实际 `u_sat` 占比以及大振幅下 `beta` 估计对 $J_b/G$ 失配的敏感度。 | 1) 若 `0.70 N·m` 稳态保持后转速 `< 150 rpm` 且撤力不触 `3000 rpm`、`10 s` 内回稳：静态方案结案；<br>2) 若比赛场景要求稳定承受 **`> 0.85 N·m`** 的长时持续侧力或频繁打舵：静止物理墙已至，必须把核心研发转向 **T3+ 行进转向协同 `C5`**（并将平台已具备的实际转向角与后轮转速反馈接入主控）。 |

---

## 6. 分阶段推进路线、收益代价与止损/换线判据

| 阶段 | 核心交付 | 预期收益（离线模型集仿真预测；注：模型集通过比例不等于实机成功率） | 代价与风险 | 止损 / 换线判据（Stop / Pivot） |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 1**<br>（立即启动，1–2 天） | **解耦 `C4` 固件草案 + 6 轴原始日志开启 + 执行 T1 & T2** | 消除门控死锁；确定真实 $G_{\text{eff,real}}$ 与 `φ_eq0(δ)` 曲线；在 `0.60 N·m` 内从 98% 跳闸压降至 **0/255**。 | 仅需在安全架上采集 `T1/T2`；几乎零改动内环 `LQR 172`，不影响现有短推手感。 | 若 `T1` 显示 `eul[1]` 与 6 轴重力垂线静态差持续 $>0.15^\circ$，先替换观测器输入再谈上层控制。 |
| **Phase 2**<br>（3–5 天） | **依据 T2 定标部署 `C4`（含动态安全钳位、非对称快撤、可选 $\delta$ 查表前馈）+ 执行 T3** | 静止持续力扛住上限由 `<0.30 N·m` 提至 **`~0.65–0.75 N·m`**；骤撤不跌倒、转速稳态归零；停机转把不触发飞轮单向狂飙。 | 若安全限幅设得过高（超过 `1.15°`），强力骤撤时易触发 `50 A` 饱和跌倒；`C4` 依赖大致可靠的 $J_b/G$ 比例与低延时的观测角速度。 | **换线条件**：若实机实测 `0.65 N·m` 保持后骤撤仍超 `2500 rpm` 或触及连续 `1.6 N·m` 饱和 $>0.3\,\text{s}$，说明对象高质心比大于中心估计，立即收紧静止侧推指标转入行进协同路线。 |
| **Phase 3**<br>（1–2 周，比赛场景进入行驶时） | **实装行进转向协同 `C5` + 接入平台实际转向角 $\delta_{\text{meas}}$ 反馈闭环与 6 轴离心/横滚自适应互补观测** | 利用移动离心力矩实现**高裕量退饱和**：在 `1.5 m/s` 下把扛持续侧推能力突破静止限额至 **`1.80 N·m+`**（`0/4` 跳闸，`884 rpm` 峰值）。 | 舵机响应须确保实测带宽 $\ge 4\text{--}5\,\text{Hz}$ 且无严重齿隙；必须改造 `observer` 避免转弯向心加速度骗过 CH040 内部加速度计。 | **换线条件**：若原舵机带载下出现明显齿隙振荡或相位延迟超过 `80 ms`，需先消除转向传动齿隙或提升转向伺服带宽，否则 `C5` 的滚转增稳分支会诱导车头摆振（shimmy）。 |

---

### 附录：本评估产出文件清单

- 阶段一独立审校脚本与指标：[stage1_independent_audit.py](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage1_independent_audit.py) / [stage1_metrics.json](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage1_metrics.json)
- 阶段一独立初评（早于历史报告阅读）：[FIRST_PASS.md](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/FIRST_PASS.md)
- 阶段二交叉核验与包络仿真：[stage2_cross_check_and_envelope.py](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage2_cross_check_and_envelope.py) / [stage2_results.json](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/stage2_results.json)
- 对比曲线图：[sustained_push_release_comparison.png](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/sustained_push_release_comparison.png) / [recoverability_envelope.png](file:///d:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-27_lqr_trial/analysis/open_reassessment/recoverability_envelope.png)
