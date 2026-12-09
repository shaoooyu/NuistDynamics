# LQR响应倍率：首测与回退

2026-12-01 更新：配置 v17（66字段）、Flash v18。已解除 fast 与非单位 response 的旧实现限制：补偿注入及参考约束均使用 `(1-a_actual)`，保持补偿目标的 Nm 含义。response=1 的行为不变。

当前首先测试的联合候选 J1 仍取 response=1，见 [当前候选](JOINT_FEEDBACK.md)。以下1.5倍响应是11月29日的历史试验，不是当前推荐步骤；支持组合不代表所有组合均已上机验证。

2026-11-29。仅动量轮控制。本轮增加 `lqr.response_scale`，默认1，范围1～1.5；首测候选1.5。
当前已验证的 `lqr.wheel_scale=1.5` 保持。两个倍率作用不同：wheel改变轮速反馈权重；response同时调整输出记忆与三项输入系数，保持低频/DC状态反馈增益。

## 实现

令原LQR递推为 `u[k]=a*u[k-1]+kθ*(θ-r)+kq*q+kw*ω`，新响应倍率为s：

```text
a_new = 1 - s*(1-a)
kθ_new = s*kθ
kq_new = s*kq
kw_new = s*kw*wheel_scale
u[k] = clip(a_new*u[k-1] + kθ_new*(θ-r) + kq_new*q + kw_new*ω)
```

限幅输出继续作为下一拍记忆；实际角度系数同步用于平衡参考的力矩约束。
`s/(1-a_new)=1/(1-a)`，因此在无限幅、固定输入的条件下DC增益不变。
输出记忆时间常数由52.19ms缩短到34.45ms。原始172系数保留，这是一组经模型筛选的反馈变体，没有重新宣称LQR代价函数最优。

`s=1`完整恢复此前响应，`s=1.5`启用候选。参数只允许STOP且采集排空时修改；不会自动启动平衡。
编译开关 `APP_LQR_RESPONSE_ENABLE=0` 会拒绝大于1的响应设置，默认编译启用。
屏幕位置：`DYNAMIC → LQR response x`。

本次没有增加“相对于旧LQR的独立响应shadow模式”。原`lqr=shadow`仍以旧级联控制器实际输出为对照；测试本候选保持`lqr=on`，通过响应倍率1/1.5切换。

## 参数保存与采集

- 响应倍率首次加入配置 v14 和 Flash v15。从 Flash v14 迁移时保留已有平衡参考和轮速倍率，补入 `lqr.response_scale=1`。
- 迁移不自动写Flash，也不自动启用1.5倍响应。更老Flash沿用原迁移规则。
- schema8主帧、type13平衡参考旁路格式不变，`# lqr`输出实际四个系数。
- 使用支持配置 v17 的本地上位机工具核对实际系数。历史配置 v5～v16 仍可解码。
- 使用 Debug 或 Release 构建主控。

## 先空载，再同物品20秒持载

这轮验证新响应下的瞬态与噪声，不要求重做旧方案60秒持载。先烧录你当前预设的新主控固件，再停止平衡并结束、排空上一轮采集。

工程根目录PowerShell：

```powershell
$responseOut = 'experiments/2026-11-29_lqr_response'
python tools/bike.py record --out $responseOut --name EQ2_R15_W15_baseline --moving --seconds 90 --progress 5 --observer on --set fast=off equilibrium.moving_mode=off lqr=on lqr.wheel_scale=1.5 lqr.response_scale=1.5 filter=on lp=8 slow=on momentum=shadow equilibrium=on equilibrium.cutoff_hz=0.4 equilibrium.ki=0.0000044 equilibrium.limit_deg=1 equilibrium.slew_deg_s=1.5 equilibrium.residual_limit_deg=0.04
```

保持空载，不启动后轮、不施加profile激励。检查是否出现新增连续高频振动或明显摆动；有则停止平衡后回退到1，不继续加载。

空载正常后，停止平衡、排空采集，保持参数：

```powershell
python tools/bike.py record --out $responseOut --name EQ2_R15_W15_hold20 --moving --seconds 240 --progress 5
```

静止约45秒；同一物品第一侧持载20秒、取下恢复40秒；另一侧同样操作，再恢复至少40秒。重量、位置保持，放上/取下时平顺转移重量；不加重，也不额外短推。

沿用1200rpm提前撤载观察点；它是本轮操作阈值，主控原轮速保护没有改成1200。不要为了复现此前1360rpm峰值故意加大冲击。
方便时用`m L1_load`、`m L1_release`、`m R1_load`、`m R1_release`标记。
`--moving`只开启遥测，采集结束不自动停止平衡。

## 回退

停止平衡并排空采集后：

```powershell
python tools/bike.py set --out $responseOut lqr.response_scale=1
```

保留`lqr.wheel_scale=1.5`与平衡参考ON，即回到本轮改动前已经测试过的控制组合。

## 预期与验收

255个确定性模型的共同成功成员中，1.5倍响应的轮速峰值中位改善：普通短推8.6%、强短推10.9%、带接触冲击的持载16.0%。普通持续加载的轮速峰值变化小于约1%，因此本轮主要针对加载瞬态，不以继续降低静态轮速为目标。

代价：20Hz相对增益约+3.48dB；固定实测轨迹回放中8Hz以上力矩RMS约增46%，总力矩RMS约增1%。这不是新闭环实测结果，先做空载是为了检验真实噪声与机械响应。

本轮比较同时看轮速/角度峰值、限幅时间和恢复。继续使用20秒末段筛选：绝对轮速95分位≤150rpm、趋势绝对值≤10rpm/s，撤载8秒内进入原联合恢复条件并保持5秒。
峰值比较保留加载时刻、原始状态与接触差异，不因为某一次峰值更低就宣称确定改善。

完整分析：`experiments/2026-11-29_transient_design/analysis/REPORT.md`。
