# 系统物理原理、控制思想与代码导读

本文自顶向下解释 NuistDynamics 动量轮平衡自行车的物理机制、多时间尺度架构、核心控制链路与各模块分工，补充 [固件软件架构](architecture.md) 与 [单模块控制说明](control/LQR.md) 之间的原理视角。

本文以已实测基准 **J1**（`feedback_profile=1`）为主线解释核心路径，同时注明后续实测的独立四系数候选 **RF2 / D50**（`feedback_profile=2/3`）及已实现待实测的 **T2**（`fast.profile=3`）。源码支持某项功能不等于出厂默认启用，实际运行模式由 Flash 存档参数与烧录版本决定。

---

## 1. 项目是什么

这是一个以电机驱动动量轮、主动控制车身横滚的嵌入式机电系统。STM32G474 主控根据姿态和轮速计算名义力矩请求，STM32G431 驱动板通过 FOC 电流闭环执行请求。后轮另有速度控制，当前核心平衡控制不包含前叉转向与动量轮协同。

已测量的物理量：整车质量 **15.8 kg**、当地重力加速度 **9.7949 m/s²**；新飞轮自身 CAD 惯量 **0.008352841 kg·m²**（不含电机转子和连接件）。整车重心高度未知，不将早期估算值（0.4 m）当作已知物理参数；控制器中的等效比值不等于实测重心与严格物理惯量。

> **重要物理区分**：本项目主要利用电机加减速动量轮产生的**反作用力矩**控制车身横滚，不能简单概括为“飞轮高速旋转靠陀螺效应让车不倒”。三维运动可能存在陀螺耦合，但不是当前一自由度横滚主控制模型的基本机制。

---

## 2. 三个层次与不同时间尺度

| 层次 | 硬件 / 入口 | 主要任务 | 时间尺度 |
| --- | --- | --- | --- |
| 电机执行 | G431，`../FOC/User/control/current_loop.c` | dq 轴电流 PI、调制、电流/母线保护 | 正式预设 20 kHz 电流环 |
| 车辆平衡 | G474，[`app_control.c`](../User/app_control.c)、[`app_balance.c`](../User/app_balance.c) | 状态估计、力矩反馈、参考管理与补偿 | TIM7 名义 2 ms（500 Hz） |
| 人机与实验 | [`app_debug.c`](../User/app_debug.c)、[`app_capture.c`](../User/app_capture.c)、[`tools/bike.py`](../tools/bike.py) | 参数事务、遥测记录、分析与持久化 | 后台处理，主遥测 500 Hz、辅助流较低频 |

20 kHz 和 500 Hz 是执行/采样频率，不等于闭环带宽；8 Hz 角速度低通、2 Hz 快估计、0.5 Hz 平衡参考是另一类频率参数。两级串联低通的每级极点频率也不等于整体 −3 dB 截止频率。

主控通过 FDCAN 外设使用 **1 Mbps 经典 CAN 标准帧** 与驱动板通信（使用 FDCAN 外设不等于总线采用 CAN FD 数据帧）。

---

## 3. 物理模型：为什么要允许车身微倾

定义局部小角度横滚角 $\theta$、车身横滚角速度 $q = \dot{\theta}$、飞轮绝对角速度 $\Omega$、使飞轮沿正向加速的力矩 $u$、外部横滚力矩 $d$、等效车身横滚惯量 $J$、飞轮总旋转惯量 $J_w$ 及局部重力力矩斜率 $G$。

在固定支撑、轴向匹配等简化条件下：

$$
J \dot{q} \approx G \theta + d - u, \qquad J_w \dot{\Omega} \approx u
$$

忽略内部损耗时两式相加得到角动量平衡关系：

$$
J \dot{q} + J_w \dot{\Omega} \approx G \theta + d = G(\theta - \beta), \qquad \beta \approx -\frac{d}{G}
$$

若测量角含固定安装零偏，$\beta$ 也随之平移。当前估计器识别的是**有效平衡点**，不能仅凭 $\beta$ 区分“安装零偏”“新增偏载重物”“车头姿态”或其他低频偏置。

- 无人触碰时，固定竖直附近可能是平衡点；一侧挂重物后，新平衡点会偏移到某个小倾角 $\beta$。
- 若强迫车身始终维持 $\theta = 0$，电机必须持续输出平均力矩 $u_{\text{avg}}$，飞轮将单向持续加速 $\Delta \Omega \approx u_{\text{avg}} T / J_w$，有限的转速上限意味着平衡只能维持有限时间。
- 允许车身向新平衡点 $\beta$ 适度微倾后，重力力矩与持续外力矩相互抵消，平均电机力矩趋近于零，飞轮才不必无限加速。前提是新平衡点仍在允许倾角与机械支撑范围内，且执行器能安全完成过渡。
- “持续推车”与“挂放重物”物理上不同：前者可能引入平移与接触变化，后者还会改变质量、重心和惯量，不能仅凭力矩大小把两者等同。

---

## 4. 现行有效控制信号流

```mermaid
flowchart TD
    IMU["CH040 角度与角速度"] --> POSE["姿态 observer：预测与受限校正"]
    IMU --> QF["8 Hz 角速度低通"]
    IMU --> BE["角动量关系：平衡点估计"]
    ENC["飞轮编码器与 CAN 反馈"] --> OMEGA["绝对轮速换算"]
    IMU --> OMEGA
    OMEGA --> BE
    POSE --> BE
    BE --> REF["较慢通道：平衡位置参考与小残差校正"]
    BE --> FAST["较快通道：有界快扰动补偿"]
    POSE --> CTRL["增量 LQR 递推与限幅"]
    QF --> CTRL
    OMEGA --> CTRL
    REF --> CTRL
    FAST --> CTRL
    CTRL --> IQ["力矩转 Iq 请求，经 CAN 发送"]
    IQ --> FOC["G431 FOC 电流 PI 与 PWM 调制"]
    FOC --> BODY["飞轮及车身响应"]
    BODY --> IMU
    BODY --> ENC
```

旧三环 PID 与旧 `dynamic` 反馈保留作为历史对照及非 LQR 模式支持。在 `lqr=on` 时，最终选用 LQR 输出，旧 `dynamic` 的 K/W/R 不再参与主反馈。

---

## 5. 姿态观测器（`app_observer.c`）：估计“车现在在哪里”

CH040 虽然输出欧拉角，但收到新串口包并不代表角度字段每次都更新；主控需要防止角度保持（hold）、集中跳变或时序差异直接冲击姿态反馈。

[`User/app_observer.c`](../User/app_observer.c)（`gyro_hold_v4`，详见 [OBSERVER.md](control/OBSERVER.md)）的基本递推为：

```text
predicted  = previous_estimate + (gyro - bias) * dt
innovation = raw_roll - predicted
correction = 受幅值和每拍变化率限制的校正
estimate   = predicted + correction
```

- 每个 2 ms 控制周期以陀螺角速度预测；通过包序号与角度变化判断是否存在新的角度证据。
- 新角度到来时限速逐步校正，重复保持角度不视为独立新测量。
- 长时间保持（≥8 s）且满足安静门控时，启用极弱的保持角先验回靠（≤0.02 Hz、≤0.003°/s），不将其当成真实静止，也不据此学习零偏。
- 不确定性警告与硬拒绝分离；硬拒绝时直接触发控制故障停机，不突然切回可能跳变的原始角。

> 这是定制的预测-校正估计器，不是标准 Kalman 滤波 / LQG。当前 `bias_ki = 0`，未启用在线陀螺零偏自学习，也不是完整三维姿态重新解算。

另一路 `q_f` 是一阶双线性离散低通（工作配置为 8 Hz），主要抑制角速度反馈高频噪声，同时引入相位滞后，与姿态观测器相互独立。

---

## 6. 主反馈：为什么是“增量 LQR 来源的离散状态反馈”

基础 LQR 设计基于线性离散模型，将上一拍控制量引入增广状态，以惩罚相邻两拍的控制增量：

$$
\min \sum_k \left( x_k^T Q x_k + r_u u_k^2 + r_\Delta (u_k - u_{k-1})^2 \right)
$$

$Q/R$ 权衡倾角偏差、倾倒速度、轮速积累与控制平滑代价。Riccati 方程在电脑端离线求解（见 [`lqr_incremental.py`](studies/04_lqr_and_equilibrium/2026-11-27_lqr_bridge/analysis/lqr_incremental.py)），主控每拍仅执行固定系数递推，无在线矩阵求逆：

```text
theta_ref  = clamp(manual_trim + applied_reference_offset, ±roll_reference_limit)
Omega      = encoder_relative_rpm * (pi/30) + raw_body_rate
u_raw      = a * u_prev + b_theta * (theta_est - theta_ref)
             + b_q * q_filtered + b_w * Omega + (1 - a) * u_fast
u_base     = clip(u_raw, ±torque_limit)
u_prev     = u_base
```

- **三个状态在当前直采状态反馈中的分工**：倾角反映偏离程度，角速度反映倾倒趋势，飞轮轮速反映动量积累；在当前不引入额外状态重构器的结构下，只看姿态可能来不及刹住倾倒，忽略轮速则可能姿态看似良好却耗尽飞轮余量（完整可观性与动量有界性属于不同层面的控制条件）。
- **符号约定**：由电机安装方向、IMU 轴向与模型共同定义，不能仅看系数为正就误判为正反馈。
- **档位与倍率**：
  - 基础 `profile=0` 为离线求解的 LQR172；实测基准 **J1**（`profile=1`）取 $a=0.9624025051$、$b_\theta=5.2957656154$、$b_q=1.3208554825$、$b_w=0.0001425305237 \times 1.75$；12-02 后续进一步重设计并实测了独立四系数候选 **RF2**（`profile=2`）与 **D50**（`profile=3`，在同重物重复持载中撤载衰减更快）。完整参数表见 [LQR.md](control/LQR.md)。
  - 响应倍率 `response_scale` $s$ 按 $a_{\text{new}} = 1 - s(1-a_{\text{base}})$、$b_{\text{new}} = s b_{\text{base}}$ 同步缩放，保持线性通道直流静态比例 $b/(1-a)$ 不变、仅缩短输出记忆时间常数。
- **限幅与辨识隔离**：限幅后的 `u_base` 进入下一拍记忆，防止饱和命令累积；辨识激励注入叠加在记忆之外并有独立中止与最终总限幅。

---

## 7. 平衡点估计、慢参考与快补偿的分工

### 平衡点估计：应该平衡在哪里
由角动量方程两端施加相同两级低通（只差分滤波状态，不直接差分原始噪声）：

```text
beta_hat = LP2(theta_est) - (J/G) * d[LP2(q)]/dt - (Jw/G) * d[LP2(Omega)]/dt
```

> **核心区分**：主姿态 observer 估计**当前实际倾角 $\theta$**；平衡点估计器估计**当前负载下应该倾斜到的有效平衡角 $\beta$**。

### 较慢通道：把参考目标平滑移到新平衡点
J1 使用每级 0.5 Hz 的平衡点估计（T2 为 0.55 Hz）：

```text
target_offset = beta_slow - manual_trim + residual
theta_ref     = manual_trim + constrained_offset
```

小残差 `residual` 在安静门控下由低频轮速微调，并带泄漏、限幅及运动/饱和/辨识门控，仅用于修正模型小残差。`equilibrium=on` 时该通道取代旧慢轮速积分，不与之叠加。

### 较快通道：在参考完全跟上之前协助过渡
J1 使用 `fast.profile=2`（每级 2 Hz，增益 0.85，上限 ±0.60 N·m）：

```text
u_fast = blend * clip(0.85 * G * (theta_ref - beta_fast), ±0.60 Nm)
```

经 $(1-a) u_{\text{fast}}$ 进入 LQR 递推，确保“目标 N·m”含义在 `response_scale` 变化时一致，但仍受整机最终总力矩上限约束。新增 `fast.profile=3` 在快估计后附加 4 Hz / 0.5 单位直流超前环节（T2 离线筛选约 5% 峰值、7% 恢复改善，含噪声代价，尚待实机验证）。

### 参考管理：这一拍能否安全移动参考
参考变化同时受总范围、变化率、当前状态力矩增量与正反方向轮速余量约束（同时计入 `theta_ref` 变化对 LQR 与 `u_fast` 的即时影响）。原则是允许冻结，不为修复已有越界而跳过斜率界。这是当前时刻的局部约束管理，不是 MPC，也不是全局可恢复性证明。

---

## 8. 行进工况下哪些部分变化

行进时主 LQR 仍控制横滚；由于轮胎接触、车头与传动变化，静止平衡点假设不再完全适用：
- [`User/app_moving_bias.c`](../User/app_moving_bias.c) 计算与后轮运动关联的飞轮转速均值（优先使用完整双圈均值以抑制周期谐波，历史不足时按门控使用低通均值）。
- `equilibrium.moving_mode=on` 在后轮反馈新鲜且满足姿态/辨识/饱和门控时接管同一参考状态，停车后交还静止估计通道；`fast` 补偿在行进中按门控淡出。
- 后轮由 G431 本地速度环执行，主控发送的是电机轴 `rpm`（非车速 `m/s`）；本支路为参考源交接，不含前叉协同控制。

---

## 9. FOC 如何把力矩请求变为执行动作

主控按名义换算 $I_{q,\text{req}} = u / K_t$（当前历史标定 $K_t \approx 0.032\text{ N}\cdot\text{m/A}$，50 A 对应名义 1.6 N·m，不代表全速域全电流已验证实测力矩）通过 CAN 发送目标电流。G431 端 20 kHz 电流环流程为：
1. 采集 U/W 两相电流（重建第三相）、母线电压与编码器电角度；
2. Clarke / Park 变换得到 $I_d, I_q$；
3. d/q 轴 PI（通常 $I_{d,\text{ref}} = 0$）计算 $V_d, V_q$，并执行电压矢量限幅与抗饱和反算；
4. 逆变换叠加公共模偏移生成三相 PWM 驱动功率桥。

驱动端在 `shared RUN` 编译预设下启用了 q 轴电阻前馈（0.015 Ω）与逆变换 PWM 电压角预测（裸默认或部分校准预设未全部开启；电压角预测与平衡层快估计超前位于完全不同环路）。电流环高带宽不代表 CAN 通信、采样、编码器 PLL 与机械延迟可忽略；大改 FOC 驱动后外环须重新建立实机基线。

---

## 10. 每 2 ms 控制拍内究竟发生什么

常规 Release 路径由 TIM7 中断按固定顺序推进：

```text
capture_control_begin
  app_control_tick
    检查应用状态与 IMU / 电机健康
    姿态 observer 预测与校正；按所选角度检查倾倒保护
    构建控制输入，更新行进参考源
    app_balance_update：8 Hz 角速度滤波、绝对轮速、快估计、LQR、下一拍参考
    可选辨识激励注入、最终限幅、提交力矩请求
  driver_motor_tick：推进 CAN 事务、发布新反馈与发送待发帧
capture_control_end
```

因此同一条 CSV 行中，控制器读取的轮速早于 `driver_motor_tick` 发布的本拍新轮速；离线逐拍公式审计（[`tools/analyze_lqr.py`](../tools/analyze_lqr.py)）须按此顺序对齐，且在缺样处跳过相邻递推检查。后台主循环处理 UI、串口与协议输出，设计原则是不阻塞 2 ms 控制周期（但关中断临界区与高频 DMA/IRQ 组合的最坏时延仍需借助硬件逻辑分析仪或片内性能统计实测验证）。

---

## 11. 保护机制、参数事务与实验方法

- **状态与故障保护**：[`app_control.c`](../User/app_control.c) 统一管理 `STOP` / `PREPARING` / `ARMING` / `BALANCE` / `FAULT`；[`app_fault.c`](../User/app_fault.c) 检查时效、非有限数、倾倒与超速。单纯飞轮超速沿用当前会话主动制动，其他故障直接停机，绝不自动回退旧控制器。
- **配置事务与持久化**：参数修改仅在 `STOP` 且停机确认、采集排空后整组校验并原子发布；配置协议 v17（66 字段）、Flash v18 双区交替写入 + CRC32 校验，兼容 v5～v17 只读迁移。
- **分层实验验证**：小激励辨识用于提取局部频响；短推评估瞬态恢复；持载/撤载检验平衡点跟踪与动量余量；行进测试验证工况切换；固定输入回放只检验代码与信号处理，不替代闭环上机。

---

## 12. 技术名词与实现边界对照表

| 技术名词 | 当前工程状态与准确表述 |
| --- | --- |
| FOC / 电流 PI | G431 驱动侧已实现；主控通过 $I_q$ 请求间接控制名义转矩 |
| 增量 LQR | 基础候选 172 离线设计并部署；J1 / RF2 / D50 为模型族筛选的状态反馈变体 |
| 姿态 observer | 已实现陀螺预测 + 受限角度校正（`gyro_hold_v4`）；不是 Kalman 滤波 |
| 扰动 / 平衡点观测 | 已实现基于角动量关系的有效平衡点估计；不是标准 ESO |
| 参考管理器 | 已实现共享参考、门控、范围/斜率/局部力矩与轮速余量约束 |
| 动量管理 | 具备轮速反馈、持续负载参考调整与局部余量约束；独立协调模块在平衡参考 ON 时通常设 `shadow` |
| 超前校正 | `fast.profile=3`（4 Hz / 0.5）已实现并离线筛选，尚待实机验证 |
| LQG / MPC / $H_\infty$ | 理论讨论路线，未作为主控制器部署 |
| 前叉转向协同 | 当前未接入主平衡控制 |

---

## 13. 代码与关键分析入口索引

| 路径 | 阅读重点 |
| --- | --- |
| [`User/hal_callbacks.c`](../User/hal_callbacks.c) | TIM7 2 ms 执行顺序与全局 HAL 回调分发 |
| [`User/driver_imu.c`](../User/driver_imu.c) | CH040 串口 DMA、0x91 组帧、CRC 校验与单位转换 |
| [`User/app_observer.c`](../User/app_observer.c) | 姿态预测/校正、长期保持弱回靠与置信门限 |
| [`User/app_balance.c`](../User/app_balance.c) | 增量 LQR、旧控制器隔离、快慢平衡点估计与参考约束 |
| [`User/app_control.c`](../User/app_control.c) | 状态机、输出选择、辨识注入与前后轮职责 |
| [`User/app_moving_bias.c`](../User/app_moving_bias.c) | 行进双圈均值与参考源准入 |
| [`User/driver_motor.c`](../User/driver_motor.c) | CAN v5 事务、N·m / $I_q$ 换算、主动制动与反馈时序 |
| [`User/app_fault.c`](../User/app_fault.c) | 倾倒、超速、时效与非有限数保护 |
| [`User/app_config.c`](../User/app_config.c) / [`User/app_storage.c`](../User/app_storage.c) | 配置 v17 契约、原子发布与 Flash v18 迁移 |
| [`User/app_identify.c`](../User/app_identify.c) / [`User/app_capture.c`](../User/app_capture.c) / [`User/app_debug.c`](../User/app_debug.c) | 辨识激励、NDB 二进制采集与串口命令诊断 |
| [`tools/bike.py`](../tools/bike.py) / [`tools/debug_binary.py`](../tools/debug_binary.py) / [`tools/analyze_lqr.py`](../tools/analyze_lqr.py) | 上位机 CLI、二进制解码与逐拍公式审计 |
| `../FOC/User/control/current_loop.c`（独立驱动仓库） | dq 电流 PI、前馈、限幅反算与 PWM 调制 |
| [`lqr_incremental.py`](studies/04_lqr_and_equilibrium/2026-11-27_lqr_bridge/analysis/lqr_incremental.py) | 基础增量 LQR 离线求解脚本 |
| [`J1/J2 实测对比`](studies/05_joint_redesign/2026-12-01_J1_J2_compare/analysis/REPORT.md) | J1 实测基准确立依据 |
| [`RF2/D50 重复实测`](studies/05_joint_redesign/2026-12-02_feedback_pair/analysis/repeat/REPORT.md) | 独立四系数重设计同重物重复验证 |
| [`T2 联合瞬态报告`](studies/05_joint_redesign/2026-12-02_joint_transient/analysis/REPORT.md) | `fast.profile=3` 离线筛选与证据边界 |
