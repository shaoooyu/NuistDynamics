# 第一阶段独立初评（FIRST_PASS）

> 本文件在阅读 `INDEPENDENT_REVIEW_HISTORY.md` 及任何历史分析报告之前独立生成，全部依据工程源码（`NuistDynamics/User/`、`FOC/User/`、`NuistDynamics.ioc`）、物理第一性原理及由 `stage1_independent_audit.py` 对原始 CSV/JSON 数据的独立复算（结果保存在同目录 `stage1_metrics.json`）。

---

## 1. 真实物理对象、输入、测量、约束与目标，以及四类工况的本质区分

### 1.1 真实对象与第一性原理动力学
这是一辆质量 $m = 15.8\,\text{kg}$、重力加速度 $g = 9.7949\,\text{m/s}^2$、具备三个可控执行器的欠驱动两轮独轮/自行车系统：

1. **动量飞轮（Reaction Wheel, CAN 节点 0）**：
   - 飞轮盘几何惯量 $J_{\text{disk},2} = 0.008352841\,\text{kg}\cdot\text{m}^2$；结合旧盘（$J_{\text{disk},1} = 0.006632096\,\text{kg}\cdot\text{m}^2$）标定与新盘 `2026-11-27` 高电流冲击回归，在 $I_q \le 15\,\text{A}$ 线性区 $\dot{\omega}_w / I_q \approx 3.715\,\text{rad/(s}^2\cdot\text{A)}$（微扰辨识 `p21/p22` 给出 $3.683 \pm 0.033$）。按旧盘 $K_t \approx 0.03165\text{--}0.032\,\text{N}\cdot\text{m/A}$ 计，新盘含电机转子及联轴件总惯量 $J_w \approx 0.00852\text{--}0.00861\,\text{kg}\cdot\text{m}^2$。
   - **重要实测修正**：从 $2026\text{-}11\text{-}27$ 两份大冲击日志（$I_q$ 达 $\pm 50.4\,\text{A}$）回归可见，$|I_q| > 15\,\text{A}$ 时转矩常数存在约 **7.8% 磁饱和衰减**（`LQR172_on_impact`: $3.713 \to 3.423\,\text{rad/(s}^2\cdot\text{A)}$），且存在约 $\tau_c \approx 0.023\,\text{N}\cdot\text{m}$ 库仑/齿槽阻尼。因而名义 $50\,\text{A}$ 限流对应“名义 $1.60\,\text{N}\cdot\text{m}$”，实际极限机械输出更接近 **$1.46\text{--}1.52\,\text{N}\cdot\text{m}$**。
   - 电流环实测跟踪极好（`0.55–0.70 Hz` 处 `Iq/Iq_cmd ≈ 0.996–1.002`，相位滞后仅 $-0.5^\circ \sim -0.8^\circ$）；母线电压 $22.3\text{--}25.1\,\text{V}$，反电动势 $k_e \approx 0.0198\,\text{V/(rad/s)}$（$3000\,\text{rpm}$ 仅 $6.22\,\text{V}$），电流与电压裕量在 $4500\,\text{rpm}$ 以内都不是首要硬瓶颈，真正的硬上限是软件限速 `WHEEL_TRIP_SPEED_RPM = 3000 rpm`（角动量上限 $H_{\max} \approx 2.68\,\text{N}\cdot\text{m}\cdot\text{s}$）及 `MOTOR_BRAKE_TRIP_RPM = 4000 rpm`。
2. **前叉转向舵机（`TIM2_CH1` PWM，`driver_servo.c`）**：主控直接可控，当前仅在 `driver_comm` 收到外部 `run` 命令时转发，静止平衡与目前已知闭环试验中完全闲置（或由外部未接入的 `driver_comm` 存根置零）。实际转向角未回传至主控。
3. **后轮驱动电机（CAN 节点 1，`FOC/User/control/speed_loop.c`）**：由 FOC 本地运行 2 kHz 速度 PI，主控以 50 Hz 下发目标 RPM（上限 `2000 rpm`）。

绕轮胎接地线的**系统总滚转角动量守恒**给出不依赖未知内部摩擦与 $K_t$ 误差的精确物理方程：
$$J_w \dot{\omega}_{w,\text{abs}} + J_b \ddot{\phi} = G_{\text{eff}}(\phi - \phi_{\text{eq},0}(\delta)) + \tau_{\text{ext}}(t) + \tau_{\text{cent}}(\delta, v)$$
其中 $\omega_{w,\text{abs}} = \omega_{w,\text{rel}} + \dot{\phi}$，$G_{\text{eff}} = m g h_{\text{com}} - k_{\text{tire}}(\phi,\delta)$ 为有效重力-轮胎刚度（单位 $\text{N}\cdot\text{m/rad}$）。电机电磁转矩 $\tau_m$ 与飞轮轴承摩擦 $\tau_f$ 均是车体与飞轮之间的**内力偶**，对总角动量完全消去；车体单自由度方程为：
$$J_b \ddot{\phi} = G_{\text{eff}}(\phi - \phi_{\text{eq},0}(\delta)) + \tau_{\text{ext}}(t) + \tau_{\text{cent}}(\delta, v) - \tau_m - \tau_f(\omega_{w,\text{rel}})$$

### 1.2 测量链路的关键事实（直接查自 `driver_imu.c` 与原始日志）
- `driver_imu.c`（`parse_imusol`, L100–125）每 2 ms 解析 CH040 的 `0x91` 帧，**已经完整读出 `acc[0..2]` 与 `gyr[0..2]`**，但只把 `eul[1]` 赋给 `roll_rad`、把 `-gyr[0]` 赋给 `roll_rate_rad_s`，**直接丢弃了 `acc[0..2]` 与 `gyr[1..2]`**。
- 原始日志核查证明：CH040 内部欧拉角 `eul[1]` 存在极强的低幅冻结/死区！静态 `gyro_STOP_fixed_180s` 中新 IMU 帧里 `roll_rad` 与上一帧完全重复的比例高达 **96.6%**；各闭环运行中该冻结比例为 **68.6%～95.5%**；在 `0.55 Hz / 0.70 Hz` 微扰辨识（实际陀螺积分摆幅 $\pm 0.015^\circ$）中，`|eul[1] / (Q/jω)|` 仅有 **0.004～0.038**（信号被吃掉 >96%！）。这正是为什么 `observer.bias_ki = 0` 时，静止或微动工况下 `observer` 有 **68%～93%** 的时间处于 `PREDICTION_TIMEOUT` 告警锁定态。

### 1.3 四类工况的本质区分与核心物理冲突
1. **静止无外力（$v=0, \delta=0, \tau_{\text{ext}}=0$）**：$\phi_{\text{eq},0}(0)$ 相对人工标定 `upright_rad` 存在 $\sim 0.05^\circ\text{--}0.3^\circ$ 胎压/地面不平零偏；只需零偏估计与较小阻尼即可消除飞轮缓慢漂移。
2. **静止但转向偏转（$v=0, \delta \neq 0$）**：真实自行车有前叉后倾角与拖距（trail），转弯打歪龙头会改变前接地点轨迹并使车头下沉，从而**几何性地移动整车静平衡滚转角 $\phi_{\text{eq},0}(\delta)$**（典型量级 $0.5^\circ\text{--}2.5^\circ$）。此外地面不平或轮胎侧偏刚度也会耦合改变 $\phi_{\text{eq},0}(\delta)$。
3. **静止持续受力与突然撤力（$v=0, \tau_{\text{ext}} \neq 0 \to 0$）**：这是动量轮在 $v=0$ 下面临的**根本物理两难**：
   - 若要持续受力时不积累飞轮角动量（$\dot{\omega}_w = 0$），车体**必须**向受力反方向倾斜到新平衡角：
     $$\Delta\phi_{\text{bal}} = -\frac{\tau_{\text{ext}}}{G_{\text{eff}}}$$
     使重力矩抵消外力矩。
   - 一旦外力在 $\Delta t \to 0$ 瞬间撤去，车体在新的倾斜角 $\Delta\phi_{\text{bal}}$ 处承受突然出现的净重力失稳力矩 $|\tau_g| = G_{\text{eff}} |\Delta\phi_{\text{bal}}|$。电机在零转矩切换延迟与阻尼限制下要拉回直立，存在**绝对静态可控上限**：
     $$|\Delta\phi_{\text{bal}}| < \frac{\tau_{\max,\text{actual}}}{G_{\text{eff}}}$$
     按目前辨识的 $G_{\text{eff}} \in [41, 75]\,\text{N}\cdot\text{m/rad}$ 与 $\tau_{\max,\text{actual}} \approx 1.48\,\text{N}\cdot\text{m}$ 估算，静态极限倾角仅为 **$1.1^\circ \sim 2.0^\circ$**；考虑 `LP8`/CAN 延迟、磁饱和与动态回拉过冲，**动态安全撤力倾角边界约为 $0.9^\circ \sim 1.3^\circ$**。超过该角度即使“稳住了持续推力”，**撤力瞬间也必饱和倾倒**！
4. **行进与转向（$v > 0$）**：
   - 与静止完全不同，行进中转向 $\delta$ 会产生不饱和的离心/转向滚转力矩 $\tau_{\text{cent}} \propto \frac{m h v^2}{B} \delta$（以及转向速率 $\dot{\delta}$ 项），这是**唯一能在不倾倒车体的前提下向地面卸载飞轮积累角动量的通道**；
   - 同时，CH040 等内置 AHRS 若按重力视垂线融合加速度计，稳态转弯中加速度计感受的是 $\phi_{\text{true}} - \frac{v\dot{\psi}}{g} \approx 0$，会把有坡度/转弯时的离心力误当作“竖直”，这是行进中仅靠 `eul[1]` 的潜在传感器陷阱。

---

## 2. 当前实现实际调节什么，目标是否物理可实现？

### 2.1 `LQR 172`（当前主控制器）与 `Dynamic` 的等价控制律
从 `config.h`（L67–71）与 `app_balance.c`（L530–539）可读出 `LQR 172` 为 500 Hz 一阶增量反馈滤波器：
$$u_k = m u_{k-1} + k_\phi (\phi_k - \phi_{\text{ref}}) + k_q q_k + k_w \omega_{w,k}$$
其中 $m = 0.9624025$, $k_\phi = 4.8143324$, $k_q = 1.1485700$, $k_w = 0.0001425305$（且 $q_k$ 经 8 Hz 双线性低通 `LP8`，$\omega_{w,k} = \omega_{w,\text{rel}} + q_k$）。其稳态直流等效增益为 $(1-m)^{-1} = 26.5975$ 倍：
- 等效直流时间常数 $\tau_u \approx \frac{T_s}{1-m} = \frac{0.002}{0.0375975} = 53.2\,\text{ms}$（双线性等效约 $52.2\,\text{ms}$）；
- $K_\phi = 128.05\,\text{N}\cdot\text{m/rad}$（$= 2.235\,\text{N}\cdot\text{m/deg}$），$K_q = 30.55\,\text{N}\cdot\text{m/(rad/s)}$，$K_w = 0.003791\,\text{N}\cdot\text{m/(rad/s)}$。

因此，`LQR 172`（以及同样 $W = 0.0036414$ 的 `Dynamic`）实际等效为**固定刚度的零飞轮转速调节器**：
$$\frac{K_\phi}{K_w} = 33,778\,\text{s}^{-1} \implies \text{每 } 1^\circ\text{ 平衡点偏差需飞轮以 } \mathbf{5,630\,\text{rpm}}\text{ 平衡！}$$
换言之，只要未补偿的等效倾斜/外力偏置超过 **$0.53^\circ$**（仅约 $0.38\text{--}0.69\,\text{N}\cdot\text{m}$，即在车高 0.5 m 处约 $0.8\text{--}1.4\,\text{N}$ 的轻量持续侧推，或龙头偏转产生的小幅重心偏置），稳态飞轮平衡转速就必然超过 `3000 rpm` 触发停机！

### 2.2 为什么不能靠简单放大静态 $K_w$ 解决？
对三阶特征方程（飞轮绝对转速积分极点 + 车体倒立摆）作 Routh-Hurwitz 分析：
$$J_b J_w s^3 + (J_w K_q - J_b K_w)s^2 + J_w(K_\phi - G_{\text{eff}})s + G_{\text{eff}} K_w = 0$$
稳定性要求 $K_w > 0$ 且内稳定裕度满足：
$$K_w < \frac{J_w K_q (K_\phi - G_{\text{eff}})}{J_b K_\phi}$$
再叠加上 `LP8`（8 Hz 低通）和 $\tau_u \approx 53\,\text{ms}$ 增量滤波相位滞后，实机可用 $K_w$ 上限被大幅压低；进一步提高静态 $K_w$ 会直接侵蚀短推冲击下的相位裕度，引发高频振荡或低频摇摆失稳。这说明**纯高速线性增益无法兼顾“高带宽抗短推”与“大角度慢平衡点追随”**。

### 2.3 当前 `slow_reference` + `momentum`（v10）与未提交 `equilibrium`（v12）的致命瓶颈
从 `User/app_balance.c` 与实测 CSV 数据可直接验证：
1. **幅值与速率严重不足**：当前默认 `slow.limit_deg = 0.2°`（硬编码上限仅 `0.3°`），`slow.slew_deg_s = 0.006°/s`（移动至 `0.2°` 需要整整 **33 秒**！）。
2. **`APP_SLOW_MOTION` + `quiet_ms = 2000 ms` 死锁机制**（`app_balance.c` L270–297）：一旦受到持续侧推，只要 $|\phi - \phi_{\text{ref}}| > 0.25^\circ$ 或 $|\dot{\phi}_{\text{LP}}| > 0.3^\circ/\text{s}$，`slow_quiet_ms` **立即清零并停止积分**。也就是说，越是真正发生持续推力、需要调整 $\phi_{\text{ref}}$ 的时候，慢参考越被门控锁死！而在冲击或晃动间隙，它又只按极慢的积分速度爬行；一旦撤力后车体瞬间摆动超过 $0.25^\circ$，它又被锁死在旧偏置上长达 2 秒以上，把人造倾角偏差当成“平衡目标”压在车身上。
3. **`momentum` v10 实际上从未真正触发**：`stage1_metrics.json` 证实，在 `reserve_on_impact_b0f8ee` 和 `current_controller_new_foc_622631` 中，尽管单次推撞飞轮转速可达 `726–876 rpm`，但低通滤波 `mean_rpm` 最高只到 `668.8 rpm < 0.4 × 3000 = 1200 rpm`，因此 **`pressure_frac = 0.0, coord_frac = 0.0`**——该模块在所有冲击日志中增益始终为 `1.0`，且最高即使触发也只能把 `0.006°/s` 乘以 2，仍然比需要慢两个数量级。
4. **工作区未提交的 `equilibrium` v12 仍未解决核心问题**（`app_balance.c` L210–255, L298–306）：
   - 虽然它引入了正确的角动量守恒公式 $\beta = \phi_{\text{LP}} - \frac{J_b}{G}\dot{q}_{\text{LP}} - \frac{J_w}{G}\dot{\omega}_{w,\text{LP}}$，但 `equilibrium_advance()` **仍然被嵌套在 `slow_reference_update()` 的 `APP_SLOW_MOTION` 和 `slow_quiet_ms >= 2000 ms` 门控之后**（L296–298）！持续推力引起的瞬态晃动或误差超过 $0.25^\circ$ 仍会直接冻结平衡点更新；
   - 其范围上限被写死在 `limit_rad = 0.5°`（仅约 `0.45 N·m`），斜率上限仅 `0.08°/s`（撤力回归 $0.5^\circ$ 仍需 `6.25 s` + `2 s` 等待 = `>8 s`）；
   - 没有与飞轮当前余量/瞬态动能挂钩的**动态安全倾角钳位**（无法防止超出撤力极限或利用大倾角加速消旋），也没有接入转向和行进通道。

---

## 3. 现有测量能确认什么、不能区分什么？竞争性解释与区分证据

### 3.1 现有原始数据已高置信度确认的事实
- **FOC 电流与飞轮执行器**：`Iq/Iq_cmd` 幅值误差 $<0.5\%$、相移 $<1^\circ$；低电流区 $K_t/J_w = 3.715\,\text{rad/(s}^2\cdot\text{A)}$（微扰 $3.683 \pm 0.033$）；$|I_q| > 15\,\text{A}$ 存在 ~7.8% 磁饱和；库仑摩擦 $\tau_c \approx 0.023\,\text{N}\cdot\text{m}$；$V_{\text{bus}}$ 裕量充足。
- **CH040 传感特性**：陀螺噪声 $\sigma_q \approx 0.081^\circ/\text{s}$、零偏 $< 0.001^\circ/\text{s}$（180 s 静止日志）；`eul[1]` 在小角度下有强死区/保持（69%–96.6% 帧不更新，$\pm 0.015^\circ$ 正弦衰减 >96%）。
- **已验证短推表现**：在 2026-11-27 `LQR172_on_impact` 的 8 次短推中，最大飞轮转速 `+566 / -488 rpm`，滚转偏离 $\le 0.65^\circ$，3 次触及 `1.60 N·m` 饱和（共 `144` ticks）均稳定恢复，无 `faults`。

### 3.2 现有数据**不能**可靠辨识或存在分歧的量
1. **实际物理参数 $h_{\text{com}}$、$J_b$ 与轮胎接触刚度 $k_{\text{tire}}$ 的独立分解**：
   - 采用积分-分部去趋势后，纯运动学比值 $r(\omega) = -\operatorname{Re}(\tilde{\Omega}_w/\tilde{Q})$ 在同一天的两场试验之间出现显著偏移：`bridge_dyn` 为 `752.1`（0.55 Hz）与 `645.2`（0.70 Hz），`trial_lqr` 为 `937.4`（0.55 Hz）与 `732.3`（0.70 Hz）——相差 **14%～25%**！
   - 同时，$0.55\,\text{Hz}$ 与 $0.70\,\text{Hz}$ 之间的 $\Delta(1/\omega^2)$ 仅 $0.0320\,\text{s}^2$，使得两点法求解 $J_b/G_{\text{eff}}$ 对微小相位误差高度敏感：去趋势谐波联合解给出 $G_{\text{eff}} \approx 41.3\,\text{N}\cdot\text{m/rad}, J_b \approx 3.74\,\text{kg}\cdot\text{m}^2$，而大冲击自由恢复阶段回归则给出 $G_{\text{eff}} \approx 53\text{--}76\,\text{N}\cdot\text{m/rad}, J_b \approx 1.25\text{--}1.64\,\text{kg}\cdot\text{m}^2$。这强烈提示：在 $\pm 0.015^\circ$ 微幅下轮胎胎面弹性/静摩擦微刚度与 $\pm 0.5^\circ$ 大幅倾倒下的有效刚度不同，不能把某一组两频拟合数当成全量程精确物理常数。
2. **持续推力与瞬间撤力的实机边界**：现有仓库中没有任何可控的、标定了推力大小的“持续推力保持 + 突然撤力”完整实验日志（只有短推、故障停机或早期抓扶数据）。
3. **实际转向角 $\delta_{\text{meas}}$ 与舵机非线性连杆比**：硬件连接与固件中均无真实转向角反馈；舵机仅按理想比例写入 `TIM2_CH1` 脉宽。
4. **“停车仅转歪龙头也发生飞轮单向增速”的竞争性解释**：
   - **假说 H1（机械几何零偏主导）**：前叉倾角与拖距使静态平衡角 $\phi_{\text{eq},0}(\delta)$ 偏移 $>0.25^\circ$；此偏移既超出 `slow.limit_deg = 0.2°` 上限，又因 $|\phi - \phi_{\text{ref}}|$ 触发 `APP_SLOW_MOTION` 锁死慢积分，于是飞轮按 $5630\,\text{rpm/deg}$ 持续单向加速。
   - **假说 H2（IMU 安装偏角 + AHRS 交叉耦合）**：车体转向歪斜导致车架俯仰/偏航微变或地面倾斜，通过 CH040 非平行安装耦合进 `eul[1]` 与 `gyr[0]`。
   - **假说 H3（CH040 死区迟滞 + `HELD_CORRECTION`）**：缓慢转龙头时若倾角变化落入 CH040 欧拉死区，`eul[1]` 长时间冻结而陀螺积分漂移，`observer` 误触发弱拉回导致参考点粘滞。
   - **区分证据**：只需在静止平衡状态下记录包含原始 `acc[0..2]`、`gyr[0..2]` 与已知分段舵角 $\delta \in \{0, \pm 15^\circ, \pm 30^\circ\}$ 的 60 s 测试，检查 $\phi_{\text{eq}}$ 偏移与 $\delta$ 是否呈确定性奇函数关系，以及 `acc_y / acc_z` 与 `eul[1]` 是否一致。

---

## 4. 主要瓶颈排序与依据

| 优先级 | 瓶颈环节 | 核心依据 |
| :--- | :--- | :--- |
| **P0-1** | **门控锁死、带宽/量程严重不足、且缺少撤力安全边界的慢参考链路** | `slow_ref` 被 `0.2° / 0.006°/s` 与 `APP_SLOW_MOTION` 门控完全卡死；即便是未提交的 `equilibrium v12` 也仍挂在该门控下且限幅 `0.5°`、释放仅 `0.08°/s`、无动态安全边界，导致持续推力必积速、撤力易滞后倾倒。 |
| **P0-2** | **行进/转向工况未利用舵机（$\delta$）卸载飞轮动量与静止前馈** | 行进中转向离心力矩是唯一不饱和的横向力矩源；静止转向又直接改写 $\phi_{\text{eq},0}(\delta)$。只靠单一动量轮应对全工况，物理上注定受限（尤其 $v>0$ 时飞轮积速无处可泄）。 |
| **P1** | **过度依赖 CH040 黑箱冻结欧拉角 `eul[1]` 且 `bias_ki=0`** | `driver_imu.c` 已有 500 Hz 原始 6 轴输出却主动丢弃 4 轴，导致 69%–96% 帧欧拉冻结、micro-motion 衰减 >96%，并在未来转弯中引入未补偿视垂线误差。 |
| **P2** | **缺少大倾角有效刚度 $G_{\text{eff}}$ 与转向角 $\delta$ 的标定/回传** | 现有 $\pm 0.015^\circ$ 微扰辨识受轮胎微刚度干扰与两频病态矩阵影响，$G_{\text{eff}}$ 存在 $41\text{--}76\,\text{N}\cdot\text{m/rad}$ 的不确定性；缺少真实 $\delta$ 反馈与可控推力/撤力基准。 |

---

## 5. 下一步最值得先做什么，以及可检验预测

1. **无需新数据的立即可做工作**：
   - 将当前问题重定义为“**无门控扰动/平衡角估计（MDOB）+ 基于角动量安全余量的动态倾角限幅与非对称快释放 + 转向几何前馈/行进退饱和**”；
   - 在仿真中显式覆盖 $G_{\text{eff}} \in [41, 75]\,\text{N}\cdot\text{m/rad}$、$J_b \in [1.25, 3.74]\,\text{kg}\cdot\text{m}^2$ 与 50 A 磁饱和的不确定性包络，对比“单纯放宽旧慢参考阈值”与“无门控 MDOB + 安全边界 + 非对称快释放”。
2. **可检验预测（可用于后续交叉核验与最小补测）**：
   - **预测 1**：在持续侧推仿真中，未改门控的 `equilibrium v12` 一旦推力使误差瞬时大于 `0.25°` 就会冻结更新，依然积累飞轮转速；而去除运动门控的 MDOB 能在 $1\text{--}2\,\text{s}$ 内自动倾靠到平衡角并使 $\dot{\omega}_w \to 0$。
   - **预测 2**：单纯把旧 `slow_ref` 限幅放大到 $1.2^\circ$ 虽能扛住持续推力，但在突然撤力时由于纯积分归零过慢，车体将因滞留偏置与超调而触及 $50\,\text{A}$ 饱和或倾倒；加入与 $(\omega_w, q)$ 挂钩的动态安全钳位及非对称快释放（向中位快速回撤）可使撤力恢复包络最大化。
   - **预测 3**：车停状态下转向 $\delta$ 引发的单向积速将伴随 $\phi_{\text{eq}}$ 的确定性偏移；在开启 6 轴原始遥测的 60 s 静止转把补测中即可直接区分 H1/H2/H3。
