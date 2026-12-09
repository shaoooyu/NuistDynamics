# 增量 LQR 候选 172：shadow / on

2026-11-27。当前工程已实现两种模式，一次烧录即可分别测试。出厂和从 Flash v5～v11 迁移时为 `lqr=off`；显式应用模式会随整组配置保存，重新上电保留，但不自动启动电机。

## 2026-12-02 当前入口

最新D50同物品重复记录支持将profile3作为静止持载方向的工作配置继续推进；保持response1、wheel1、LP8、equilibrium0.5Hz、fast2 ON。撤载峰后衰减可重复地更快，加载峰值仍有试次差异。见[重复组结果](../experiments/2026-12-02_feedback_pair/analysis/repeat/REPORT.md)。

晚间已收到RF2/D50同一较重物品实测：D50两次撤载衰减更快，后段无持续回摆；第一侧加载峰值明显更大。保留D50作持续受力优先的探索配置，RF2为对照；[结果与取舍](../experiments/2026-12-02_feedback_pair/analysis/REPORT.md)。下方原始设计描述中的“尚未实测”现由本次报告补充。

补充：已接入 `lqr.feedback_profile=3`（D116收缩50%，D50），与profile2/RF2均使用response1、wheel1、LP8、equilibrium0.5Hz、fast2 ON。两组同固件顺序测试，见[配对操作命令](../experiments/2026-12-02_lqr_redesign/analysis/PAIR_TEST.md)。profile3是主反馈档，不是fast3。

当前配置 v17（66字段）、Flash v18。`lqr.feedback_profile=0` 保留原172反馈；`1` 为联合候选 J1 的角度／角速度反馈；`2` 为四系数独立设计RF2。旧 Flash 迁移补入0，不自动切换。
RF2已经实现，尚未实测；推荐profile2、response1、wheel1、LP8、equilibrium0.5Hz、fast ON/profile2，不沿用J1的wheel1.75。新一轮求解400组DARE并独立搜索反馈，最终RF2属于后者，不声称Riccati最优性。见[本轮报告](../experiments/2026-12-02_lqr_redesign/analysis/REPORT.md)与[测试/回退命令](../experiments/2026-12-02_lqr_redesign/analysis/NEXT_TEST.md)。J1仍是实机基准；当前优先测试RF2，不要求先测T2。
完整候选还需显式设置 wheel=1.75、response=1、equilibrium cutoff=0.5Hz，保持 fast ON/profile2。详见 [联合设计与操作](JOINT_FEEDBACK.md)。下方11月27日命令为历史首测流程，不作为当前推荐基线。

## 控制结构

下面是 feedback_profile=0、两个倍率均为 1、快补偿关闭时的递推。角度用 rad，角速度用 rad/s，每 2 ms 输出一次名义力矩（N·m）。

```text
reference = clamp(upright_trim + applied_slow_reference, ±roll_reference_limit)
Omega = relative_wheel_speed + raw_body_rate
raw = 0.9624025051 * previous_candidate
    + 4.8143323776 * (observer_angle - reference)
    + 1.1485699848 * rate_lp8
    + 0.000142530524 * Omega
candidate = clamp(raw, ±torque_limit)
previous_candidate = candidate
```

这是带控制增量惩罚的离散 LQR，基础系数由离线筛选，实际系数由轮速反馈与响应倍率决定。不是将低频等效 K=128.05、R=30.55、W=0.003791 填入旧 dynamic。

- `lqr=off`：原控制器。
- `lqr=shadow`：原 dynamic ON 驱动，LQR 独立计算并维护自己的限幅后命令记忆。shadow 不影响慢参考的门控、积分或实际输出。
- `lqr=on`：LQR 候选输出驱动；原控制器继续计算供对照。旧 dynamic 的 K/W/R 不再参与实际 LQR 力矩。

原始倾倒/超速/通信故障、observer 拒绝、力矩上限和辨识中止保护仍执行。LQR 没有串级的速度修正/角速度参考，因而不使用那两个内部级限幅；总参考和力矩限制保留，`rate_ref_rad_s=0` 表示没有该串级目标。发生故障停机，不自动切回旧控制器。

慢参考只有一份状态。更新依据实际选中的控制器参考、限幅和运动门控，沿用原 quiet/ident/motion/slew/range 和 momentum 协调。LQR 的参考不加旧 `-W/K*Omega`，避免轮速反馈重复。平衡位置参考 ON 时由观测器管理实际参考，行进交接可以继续更新同一状态。 [平衡位置参考](EQUILIBRIUM_REFERENCE.md) · [行进交接](FAST_BALANCE.md)

辨识注入加在控制器限幅之后，不进入 LQR 命令记忆。现有辨识器在 `abs(base+injection)>=limit` 时先中止并把注入归零；owner 仍执行最终总力矩限幅。shadow 不使用真实 legacy 输出或注入作下一拍记忆。停止、错误输入及配置变化清空记忆，从零重新启动。

`lqr` 模式依赖 observer ON、filter ON 且截止频率在 4～12 Hz；本轮J1/RF2均使用8Hz。shadow还要求dynamic ON，且不是“J1继续输出、RF2同时旁观”。所有参数改变仍走 STOP 且电机停止确认后的事务；不支持平衡中热切换。切换命令不会暗改 trim 或 K/W/R。

编译总开关：`User/config.h` 的 `APP_LQR_ENABLE=1`。无需分别编译 shadow/on。当前配置协议为 v17，Flash 为 v18。`lqr.wheel_scale` 调整轮速反馈权重，`lqr.response_scale` 调整输出记忆和输入系数。两者出厂值均为 1。 [LQR 响应倍率](LQR_RESPONSE.md)

## 2026-11-27 首轮试验操作

烧录本次构建的 `build/Debug/NuistDynamics.hex`（尚未代你烧录）。使用本工程更新后的电脑脚本；旧解码器不认识 schema 8。

工程根目录 PowerShell：

```powershell
$out = 'experiments/2026-11-27_lqr_trial'
python tools/bike.py show
```

沿用新基线的 K112/W0.0036414/Rlow18/Rhigh8/fc2.5、trim=-0.45°、slow ON、momentum ON 及已验证 observer 配置。若 `show` 与此不同先查明，不加载早期 trim=-0.55° 的旧备份。下面只切换控制模式及明确要求的 observer/LP8，保留其余参数。

每条 record 前先停止平衡并等待电机停稳；脚本准备好后按原有操作启动平衡。采集 `q` / 超时只结束记录，不停止平衡。两组之间需手动停止平衡，不能开两个串口采集窗口。

1. shadow 静止：进入稳定平衡后保持至少 90 s，不推车。没有 `--profile`，无需按 Enter 注入。

```powershell
python tools/bike.py record --out $out --name LQR172_shadow_baseline --seconds 180 --set lqr=shadow mode=on filter=on lp=8 observer=on
```

2. on 静止：先观察约 20～30 s，再继续保持至少 90 s；本组不主动推车。

```powershell
python tools/bike.py record --out $out --name LQR172_on_baseline --seconds 180 --set lqr=on
```

3. on 短推：稳定平衡约 90 s 后，在同一车身上部位置做六次短推，左/右交替，相隔约 20 s，立即离手，最后静置约 30 s。使用此前正常短推的量级，不做第七次持续推。时限 300 s 包含启动等待。

```powershell
python tools/bike.py record --out $out --name LQR172_on_impact --seconds 300 --set lqr=on
```

4. 原控制器短推对照（可选，首轮分析已使用同日旧基线，无需补做）：相同流程、地点与推车位置。记录力度可能不同，分析时按各事件初始状态匹配，不直接把倾角峰值差当成控制器提升。

```powershell
python tools/bike.py record --out $out --name legacy_after_impact --seconds 300 --set lqr=off
```

若 ON 出现不断放大的摆动、持续同向升速或持续限幅，结束本组、停止平衡，停稳后恢复：

```powershell
python tools/bike.py set lqr=off --out $out
```

此后需要 LQR 的频响时，再用同一固件采集 profile 21；无需现在重复 22 或增大激励：

```powershell
python tools/bike.py record --out $out --name LQR172_on_p21 --profile 21 --seconds 600 --set lqr=on
```

这条才需要进入稳定平衡后按 Enter 启动辨识。

## 采集和离线审计

LQR 非 OFF 的 `ident record`/`bike record` 使用 NDB3/schema 8，仍是 164 字节/帧、500 Hz，未扩大样本缓存。旧动态诊断槽改为明确命名的 LQR 字段，不把新内容伪装成旧 dynamic 字段。OFF 继续输出原 schema 5/6/7。

schema 8 保存：上一拍候选命令、raw、limited、公共参考、绝对轮速、legacy 对照输出、LQR flags、slow applied/next/flags、六个 observer 诊断，以及原有实际 base/injection/final/CAN 电流。`# lqr` 保存实际浮点系数与算法版本。配置与 BIN/CSV/quality/run 文件一并保存。

LQR flags：valid=1、shadow=2、on=4、torque clipped=8、reference clipped=16、seeded=32、legacy unavailable=64；后者表示旧支路比较值无效，不应计入差值统计。

对新 CSV 执行（替换实际文件名）：

```powershell
python tools/analyze_lqr.py experiments/2026-11-27_lqr_trial/实际文件名.csv
```

结果自动放到 `analysis/<文件名>/lqr_audit.json`，核验公式、独立记忆、轮速单位、参考、控制器选择和总力矩，输出限幅比例、候选峰值及与 legacy 的差值。公式审计 PASS 不等于闭环更优；收益仍需 ON 实测比较。缺样处不伪造相邻状态检查，连续限幅时长仅统计观测到的连续样本。

轮速审计采用上一行连续采样的 `wheel_rpm` 加本行原始车身角速度：控制计算发生在 `driver_motor_tick` 发布新轮速之前，而采样在发布之后。同一行 `wheel_rpm` 不代表该拍控制器读到的值，缺样处跳过这项相邻检查。

`tools/analyze_phase_blocks.py` 也已接通 schema 8：profile 17～22 的 BIN/CSV 校验包含 LQR 与完整配置元数据，再调用 LQR 公式审计后提取分段频响。

## 验证记录

见 `experiments/2026-11-27_lqr_bridge/analysis/IMPLEMENTATION_LQR.md`。离线设计依据为同目录 `REPORT_IDENTIFICATION.md`；本次不将假设模型的预测收益称为实测结果。

首轮实机结果见 `experiments/2026-11-27_lqr_trial/analysis/REPORT.md`：八次短推全部恢复，匹配旧基线后恢复时间中位数缩短约 23%，归一化峰值力矩增加约 17%，三次短暂限幅。随后沿用 LQR172 和原力矩上限，采集 ON profile 21。

后续两组 p21 联合结果见 `experiments/2026-11-27_lqr_trial/analysis/REPORT_P21.md`：第一组因 800 rpm 辨识保护中止，第二组完成 348 s；0.55 Hz、18 mN·m 角速度响应相对旧记录分别降低约 17%、21%。之后用原配置采集 ON profile 22。辨识 DONE/ABORT 后采集器约 0.5 s 自动收尾，结束记录不会停止平衡；不要把 quality 的正常采集 END 当成辨识完成。

最新 p22 及两频模型见 `experiments/2026-11-27_lqr_trial/analysis/REPORT_P22.md`：p22 已正常完成，0.70 Hz 角速度响应相对旧记录降低约 24%。离线扫描 216 组权重后，当时保留 LQR172，后续试验转入慢参考 ON 的无激励静止基线。
