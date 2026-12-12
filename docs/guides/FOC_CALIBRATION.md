# FOC 独立台架测试与力矩标定

本文整合独立 FOC 台架测试操作（`APP_FOC_CURRENT_TEST=1`）以及基于已知惯量的电磁力矩常数 $K_t$ 标定方法。正常应用联调与 CAN v5 协议总表见 [FOC 接入与联调](FOC_INTEGRATION.md)。

---

## 第一部分：独立台架模式（`APP_FOC_CURRENT_TEST=1`）

独立台架模式与正常平衡应用互斥，不启动平衡控制、IMU 或屏幕。

### 模式切换与接线
1. 在 [`User/config.h`](../../User/config.h) 中设置 `APP_FOC_CURRENT_TEST` 为 `1`，重新执行 `cmake --preset Debug` / `cmake --build --preset Debug` 并烧录（台架结束后务必恢复为 `0` 并重新烧录）。
2. 台架限流固定为 `FOC_TEST_ILIMIT_MA = 4000`（4 A），不跟随正常应用的 50 A 设置；FOC 端须运行协议 v5。注意 INIT 使用 FOC 自身校准流程，4 A 运行限流不约束校准阶段电流。
3. 断电连接单块 FOC 的经典 CAN 总线（FDCAN1 1 Mbps 经典标准帧、**开启自动重发** `AutoRetransmission=ENABLE`，由 CubeMX 管理）。调试串口默认 `APP_DEBUG_UART=1` 选择 `USART1`（**921600、8N1**），切为 `3` 时选择 `USART3`（**921600、8N1**）；关闭串口工具自动重复发送，且不要发送正常应用行命令。

### 标准台架测试步骤
1. 固定车架/电机机壳，给转轴留出安全运动空间。先上电准备 FOC，再复位主控。主控上电自动执行 `QUERY → INIT`，成功输出 `state=idle reason=init_ok sent=0`、`phase=0`、`limit=4000`、`fault=0`，并提示 `CAN 1M STD v5`。
2. 待机械接近静止，发送 `1..6` 选档，确认档位回显后再单独发送 `g` 启动（默认档位 1）。新 ARM 确认要求速度有效且绝对值 ≤5 rpm。
3. 自动执行：300 ms 零电流基线 → 激励段 → 2000 ms 带电零电流观察 → STOP。正常结束输出 `state=done reason=completed stop_tx=1 stop_ok=1`（`stop_ok=1` 仅表示输出关闭确认，不代表机械已停转）。
4. 等待 CSV 自动完整输出至 `# foc_cal_end samples=...`，保存原始文件。待机械静止后再进行下一轮；正常 STOP 保留校准对齐，无需重复 INIT。

### 单字节指令与六档激励

| 单字节 | 动作 |
| --- | --- |
| `i` | 单独执行 `QUERY → INIT`，成功后保持 `idle` |
| `1..6` | 仅选择档位，不启动 |
| `g` | `QUERY` →（必要时 `INIT`）→ `ARM` → 分段激励 → `STOP` → 导出 CSV |
| `s` / `!` | 普通 `STOP` / 锁存 `ESTOP`（保留更早故障） |
| `c` | `QUERY` 新序号后发送 `CLEAR`，成功后保持 `idle` |
| `?` | 查询当前状态与选定档位 |
| `d` | 空闲时重导上一轮冻结 CSV，不运行电机 |

| 档位 | 激励电流 | 激励时长 | 基线 / 观察时长 |
| --- | ---: | ---: | --- |
| 1（默认） | +3 A | 500 ms | 300 ms / 2000 ms |
| 2 | +4 A | 500 ms | 300 ms / 2000 ms |
| 3 | +4 A | 1000 ms | 300 ms / 2000 ms |
| 4 | −3 A | 500 ms | 300 ms / 2000 ms |
| 5 | −4 A | 500 ms | 300 ms / 2000 ms |
| 6 | −4 A | 1000 ms | 300 ms / 2000 ms |

目标每 2 ms 更新，斜坡为 0；0 A 观察段仍保持使能，不要在尚有明显正转时直接切负档。忙碌/导出期间不排队选档与启动；同批接收优先级为 `STOP/ESTOP > c > i > 选档 > g`。

### 保护截止与排障

| 检查项 / 原因 | 当前实现 |
| --- | --- |
| INIT / 普通设置超时 | 32 s / 1 s（区别于正常应用 40 s INIT） |
| 设置心跳 / 运行反馈超时 | 100 ms / 50 ms（单次 CAN TX ≤4 ms，控制周期抖动 ≤10 ms） |
| `start_speed_invalid_or_moving` | ARM 后速度无效或绝对值 >5 rpm |
| `baseline_moving` / `speed_invalid` / `overspeed` | 基线运动、速度无效或转速达 ±300 rpm |
| `capture_full` | 2048 样本缓存满即冻结并急停，不覆盖旧数据 |
| `stop_feedback_timeout` | 未取得输出关闭确认，`stop_ok=0` 的记录不可作为合格标定 |

异常在完整反馈中断时锁存且不被后续正常反馈覆盖；`setup` 字段为操作/结果/序号（INIT=1、ARM=2、CLEAR=3，成功结果=3）；FOC 状态 bit6 为速度有效、bit7 为带电。

---

## 第二部分：已知惯量力矩标定方法

### 历史标定与惯量边界
- **2026-10-26 历史标定**：使用 X6215 KV330（24 槽 28 极）+ 旧飞轮 CAD 惯量 `0.006632096 kg·m²`（未计转子及连接件）、24 V / 5 A 电源，六档及 ±4 A 重复性实验得到初始 $K_t \approx 0.032\text{ N}\cdot\text{m/A}$，对应源码默认换算 `MOTOR_IQ_MA_PER_NM = 31250`。分析报告见 [2026-10-26 力矩标定归档](../studies/01_calibration_and_id/2026-10-26_torque/notes.md)。
- **新飞轮惯量**：2026-10-31 后续实验换装的新飞轮 CAD 惯量为 `0.008352841 kg·m²`（仍不含转子及连接件），见 [控制理论与辨识报告](../studies/01_calibration_and_id/balance_theory_20261031/report.md)。换飞轮复算时必须传入对应惯量，不可沿用旧默认值。
- **适用边界**：低速 ±4 A 台架标定不代表大电流磁饱和、温升或整车稳定性；电源母线电流也不等于 $I_q$。

### 导出格式（`foc_cal_v2`）

当前导出格式为 `foc_cal_v2`（分析器同时兼容历史 `foc_cal_v1`）：

```text
# foc_cal_v2 samples=... profile=... current_ma=... drive_ms=... baseline_ms=300 coast_ms=2000 slew_ma_s=0
# result reason=completed stop_ok=1 limit_ma=4000 trip_rpm_x10=3000 time=host_complete_rx_ms
ms,rx_count,stage,target_ma,iq_ma,vq_mv,vbus_mv,rpm_x10,sequence,flags
...
# foc_cal_end samples=...
```

| 字段 | 含义 |
| --- | --- |
| `ms` | 相对首帧目标的主控完整反馈接收时间（非 FOC ADC 采样时刻） |
| `rx_count` | 完整反馈快照计数（`uint32` 可回绕） |
| `stage` | `0` 基线、`1` 激励、`2` 带电零电流观察、`255` 无法映射 |
| `target_ma` | 该回执序号对应的目标电流（mA） |
| `iq_ma` | 实测 $I_q$ 反馈（mA，线上 2 mA/LSB 已还原） |
| `vq_mv` / `vbus_mv` | 限幅后电压指令 / ADC 母线电压（mV，非带电时可能为缓存） |
| `rpm_x10` | 带符号转速 ×10（如 `1649` 表示 `164.9 rpm`） |
| `sequence` | FOC 已接受控制序号 |
| `flags` | FOC 状态字十进制值（bit6 速度有效、bit7 带电） |

### 离线计算命令与阻力修正公式

使用 [`tools/analyze_foc_torque.py`](../../tools/analyze_foc_torque.py) 进行单文件分析（仅需 Python 标准库，加 `--plot` 需要 Matplotlib）：

```powershell
python tools/analyze_foc_torque.py <标定原始CSV> --inertia <实际总惯量kg·m²> --json <结果.json> --plot <图表.png>
```

算法要点：
1. 默认剔除各阶段首尾 100 ms、低速（|rpm| < 10）和过零区间，采用 200 ms 滑窗线性拟合角加速度 $\alpha$，不对相邻点直接差分；仅使用状态合法、序号推进且窗口内最大间隔 ≤10 ms 的带电数据。
2. 直接计算 $J \cdot \alpha / I_q$ 包含机械与电磁阻力，须用同方向、平均转速接近（默认容差 `--match-rpm 5`）且零电流窗口 $|I_q| < 0.2\text{ A}$ 的观测段进行阻力相减修正：

$$
K_t = \frac{J \cdot (\alpha_{\text{drive}} - \alpha_{\text{zero}})}{I_{q,\text{drive}} - I_{q,\text{zero}}}, \qquad
\text{MOTOR\_IQ\_MA\_PER\_NM} = \frac{1000}{K_t}
$$

更新固件换算系数前，应先核验 `reason=completed`、`stop_ok=1`、正负方向重复性、总惯量构成及电流跟随质量；主机测试见 [`tests/README.md`](../../tests/README.md)。
