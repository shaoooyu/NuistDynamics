# 保持本次新物品，继续2档

本次1档已记录近一分钟双侧持载。2档是候选比较，不是必须升级。使用当前已支持fast.profile的主控即可，不必重新烧录；只在停止平衡、结束并排空采集后切换。

工程根目录PowerShell：

```powershell
$profileOut = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_fast_profiles'
$nextCommon = @('lqr=on', 'equilibrium=on', 'fast=on', 'fast.profile=2', 'lqr.response_scale=1', 'lqr.wheel_scale=1.5', 'equilibrium.cutoff_hz=0.4', 'equilibrium.moving_mode=off')
python tools/bike.py record --out $profileOut --name FAST_P2_on_baseline --moving --seconds 90 --progress 5 --observer on --set @nextCommon
```

除上面指定参数外沿用本次配置。进入自主平衡后空载、不启动后轮。若无新增连续振动或明显摆动，停止平衡并结束、排空采集，再执行：

```powershell
python tools/bike.py record --out $profileOut --name FAST_P2_on_hold60_same_object --moving --seconds 320 --progress 5 --observer on --set @nextCommon
```

自主平衡空载45秒→左侧60秒→撤载40秒→右侧60秒→撤载至少40秒。保持这次同一个新物品、相同位置、相同左右顺序，放稳后松手。采集终端依次用 `m L_load`、`m L_release`、`m R_load`、`m R_release` 标记。本次1档没有标记，时刻只能从曲线估算；新记录加标可减少这种不确定性。标记是主控收到请求的时刻，仍不是测力传感器。

沿用1200rpm提前撤载观察点；q/时限只结束采集，不停止平衡。保留物品便于后续同负载对照，不要刻意加重寻找极限。

恢复本次已测1档（停止平衡并排空采集后）：

```powershell
python tools/bike.py set --out $profileOut fast=on fast.profile=1 lqr.response_scale=1 equilibrium.moving_mode=off
```
