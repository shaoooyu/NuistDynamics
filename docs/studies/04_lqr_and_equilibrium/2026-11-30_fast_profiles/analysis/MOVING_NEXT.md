# 下一阶段：20rpm行进参考交接

静止2档已完成当前新物品双侧近一分钟持载；接下来验证独立行进分支，当前固件已具备，不必再烧录。暂不放置物品，不改变前叉控制。每次改参前停止平衡、结束并排空采集。

工程根目录PowerShell初始化：

```powershell
$movingOut = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_moving_handover'
$movingCommon = @('lqr=on', 'equilibrium=on', 'lqr.wheel_scale=1.5', 'lqr.response_scale=1', 'equilibrium.cutoff_hz=0.4', 'fast=off', 'fast.profile=2')
python tools/bike.py record --out $movingOut --name MOVE_shadow_20 --moving --seconds 180 --progress 5 --observer on --set @movingCommon equilibrium.moving_mode=shadow
```

其余参数沿用本轮。按既有后轮INIT流程准备，Recording ready且自主平衡后空载静止30秒。在采集终端输入：

```text
m move_start
rear speed 20
```

行进约30秒后：

```text
m move_stop
rear stop
```

后轮关闭后继续平衡至少40秒，再按原流程停止平衡、结束排空采集。q/采集时限不自动停平衡或后轮。首次出现明显持续漂移时用rear stop结束行进，不为凑30秒拖延。

随后相同流程测试ON：

```powershell
python tools/bike.py record --out $movingOut --name MOVE_on_20 --moving --seconds 180 --progress 5 --observer on --set @movingCommon equilibrium.moving_mode=on
```

两条均保持fast=off。比较行进轮速漂移、参考门控、停车参考连续性及停车后恢复，不把不同地面轨迹看成完全相同外扰。先完成这一速度，再决定更长/更快行进；不同时挂重。

返回已测静止2档（停止平衡、后轮并结束排空采集后）：

```powershell
python tools/bike.py set --out $movingOut fast=on fast.profile=2 equilibrium.moving_mode=off lqr.response_scale=1
```
