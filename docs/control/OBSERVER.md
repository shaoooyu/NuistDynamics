# 角度观测器 gyro_hold_v4

2026-11-09 引入（当时配置 v7 / schema 7；现行固件已扩展至配置 **v17 / Flash v18**，LQR 非 OFF 时随 schema 8 一并记录），算法头为 `observer=gyro_hold_v4`。保留短时陀螺预测及新角度的限速校正，增加长期角度保持时的弱回靠。

## 校正策略

预测始终为 `predicted = estimate + (gyro - bias) * dt`。校正经过innovation限幅、低通系数和斜率限制后相加，没有末级raw投影、角度硬夹紧或角速度死区。

| 输入状态 | 行为 |
|---|---|
| 新IMU包且原始角度数值变化 | 沿用配置cutoff和slew正常校正；重新开始8 s保持计时 |
| 原始角度保持不足8 s | 仅陀螺预测，避免拉回集中更新前的真实运动 |
| 原始角度保持至少8 s，且安静等待完成 | 允许弱回靠；截止频率最多0.02 Hz，校正斜率最多0.003°/s |
| 本周期没有新IMU包 | 不执行角度校正；保持预测，由控制层独立检测IMU断流 |
| 角速度超过配置运动门限、辨识激励活动、上一周期基础或最终力矩饱和 | 暂停弱回靠，清空其安静等待计时 |
| 上述条件消失 | 等待observer.quiet_ms（当前2 s），保持龄仍须达到8 s，才允许弱回靠 |

正常校正当前为0.6 Hz、0.35°/s；弱回靠0.02 Hz、0.003°/s，2 ms周期最多校正0.000006°。两条路径都尊重用户配置中更小的cutoff/slew，不改变陀螺预测自身的运动速度。

常数集中在 `User/config.h`：

```c
#define APP_OBSERVER_HELD_GRACE_MS 8000U
#define APP_OBSERVER_HELD_CUTOFF_HZ 0.02f
#define APP_OBSERVER_HELD_SLEW_RAD_S 0.0000523598776f /* 0.003 deg/s */
```

8 s覆盖已见短保持；0.02 Hz对应约7.96 s的一阶时间常数；0.003°/s大于最近长窗约0.001～0.002°/s的积分变化率，同时显著低于正常校正斜率。这些是首版工程取值，尚非闭环优化结果。

弱回靠将长期保持的角度用作低频先验，不把重复包当作独立高置信测量，也不据此学习bias。现有bias学习条件不变，当前bias_ki=0。没有新增重力方向观测；真实、长期、极慢倾斜与积分漂移仍不能从这两个输入完全区分。因此不把“更贴近raw”称为真实倾角精度提升。

## 模式与保护

- OFF：raw直接控制，清空观测器状态。
- SHADOW：运行候选观测器，控制仍用 raw。SHADOW 不是“保持 v3 控制、旁路 v4”；切到 SHADOW 会改变当前控制角度来源。注意当 `lqr=on/shadow` 时，配置校验要求 `observer=on`，不允许将其切为 `shadow` 或 `off`。
- ON：观测角用于控制，陀螺和轮速反馈沿用现有配置。
- 差值超过0.02°且8 s无一致新角度证据时仍锁存UNCERTAIN与PREDICTION_TIMEOUT；超时本身不停车，bias学习冻结到reset/configure。
- 新角度更新符合创新限值，或差值回到0.02°内，按既有规则重置超时计时；已锁存警告不清除。
- 估计与raw分歧超过1°或估计非有限仍触发硬拒绝。ON返回NaN，主控进入CONTROL故障；SHADOW保留诊断。
- IMU断流、超速、跌倒等独立保护继续生效。弱回靠限速不是实际倾角误差保证。

## 日志与兼容

原位值保留：1 VALID、2 ON、4新IMU包、8本周期无新角度、16运动、32学习bias、64创新限幅、128校正限速、256硬拒绝、512初始化、1024新角度、2048 UNCERTAIN、4096 PREDICTION_TIMEOUT。

新增 **8192 HELD_CORRECTION**：本周期选择了弱回靠路径。校正恰好为0时也可置位，不表示获得新角度；1024不会因此置位。校正量仍在 `observer_correction_rad` 中。

`tools/debug_binary.py` 已接受新位并兼容旧记录。旧电脑脚本会将8192当作未知位，烧录新版时必须使用更新后的脚本。schema7帧长与配置存储布局不变。

## 验证

- 20组C测试/编译变体通过；Python共120项，119通过、1项原有历史数据缺失跳过。
- 覆盖正负5.3 s真实运动保持、180 s小恒定偏置、SHADOW/ON一致性、无新包不校正、运动/激励/饱和暂停及恢复、新角度重置计时、用户更小限速、bias不从弱先验学习、超时和硬故障。
- 0.0016°/s恒定偏置的180 s合成输入，纯积分应累积0.288°；v4相对保持角度偏差低于0.015°。这只是已知输入用例。
- 四条真实记录用生产C做v3/v4同输入回放，无硬拒绝，校正没有绕过斜率限制；缺口前/后角速度补齐的v4最大差约0.00079～0.00243°。
- 历史短时集中更新记录v3/v4逐样本输出完全一致。600 s平衡记录，10 s后相对raw最大偏差0.27475°→0.05568°；STOP记录虚拟估计器回放0.10250°→0.02629°。
- Debug编译通过：RAM 120648 B / 128 KiB，Flash 213328 B / 504 KiB。已生成ELF/HEX，未烧录。

回放是固定输入分析，不包含车身/电机随新控制输出改变的反馈，不能据此给出轮速降低比例或抗扰收益。详细结果在 `experiments/2026-11-9_slow_opt/analysis/observer_v4/`。

## 上机操作

1. 烧录 `build/Debug/NuistDynamics.elf` 或同目录HEX。停车后运行：

```powershell
python tools/bike.py --port COM11 show
```

确认 `Observer algorithm: gyro_hold_v4`。本节记录的是当时验证配置：K112、Rhigh8、Rlow18、W0.0036414、fc2.5、LP8、trim−0.45°、Ki1.1e-6，不应覆盖后续LQR配置。

2026-12-01时间审计确认：`observer.cutoff_hz`决定每次新角度事件的2ms校正系数，不等于全工况固定带宽。运动/静止更新率、弱保持校正和限速会改变有效校正速度。算法暂未更换，量化结果及当前有效路径见[时间特性与联合滤波报告](../studies/05_joint_redesign/2026-12-01_filter_observer/analysis/REPORT.md)。

2. 首条做ON无手推基线，记录240 s：

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-9_observer_v4 record --name observer_v4_on_baseline --seconds 240 --observer on
```

等Recording ready后按原方式启动自主平衡，松手稳定后保持不触碰，不按Enter注入。此次是自主平衡验证，与上一条STOP固定标定不同。总时限含启动等待；采集结束不会替你停止平衡。

本条重点检查8192出现时的校正速度、角度差、慢参考是否持续到限、末60 s轮速，以及异常摆动或饱和。不要用手推帮助轮速归零。长时基线通过后再复核同一点左右短推，不同时增加Ki。

复现：`python tests/run_refactor_tests.py`、`cmake --build --preset Debug`、`python experiments/2026-11-9_slow_opt/analysis/observer_v4/verify_v4.py`。
