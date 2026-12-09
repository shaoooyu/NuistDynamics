# 新参数档实机步骤

本轮只推进静止快补偿；行进交接后续独立测试。保持同一物品与位置，不靠增加载荷制造差异。主控重新编译烧录，FOC不用更新；电脑使用当前工程tools。新旧档切换不必再次烧录。

先烧录你一直使用的预设产物，不能因为本轮同时构建了四种预设就随意改变CAN时序。每组前先停止平衡，结束并排空上一组采集。程序不会自动启动平衡。

在工程根目录PowerShell：

```powershell
$profileOut = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_fast_profiles'
$profileCommon = @(
    'lqr=on', 'lqr.wheel_scale=1.5', 'lqr.response_scale=1',
    'filter=on', 'lp=8', 'slow=on', 'momentum=shadow',
    'slow.cutoff_hz=0.1', 'slow.rate_gate_deg_s=0.3',
    'slow.angle_gate_deg=0.25', 'slow.quiet_ms=2000',
    'equilibrium=on', 'equilibrium.cutoff_hz=0.4',
    'equilibrium.ki=0.0000044', 'equilibrium.limit_deg=1',
    'equilibrium.slew_deg_s=1.5', 'equilibrium.residual_limit_deg=0.04',
    'equilibrium.moving_mode=off'
)
```

优先1档，先空载90秒：

```powershell
python tools/bike.py record --out $profileOut --name FAST_P1_on_baseline --moving --seconds 90 --progress 5 --observer on --set @profileCommon fast=on fast.profile=1
```

没有新增持续振动或明显摆动，停止平衡并结束、排空采集后，再同物品两侧各持载60秒：

```powershell
python tools/bike.py record --out $profileOut --name FAST_P1_on_hold60 --moving --seconds 320 --progress 5 --observer on --set @profileCommon fast=on fast.profile=1
```

自主平衡后空载45秒→左持载60秒→撤载40秒→右持载60秒→撤载40秒。加载和撤载时在终端输入 `m L_load`、`m L_release`、`m R_load`、`m R_release`。末段重点看转速是否持续向同一方向增加；仍沿用1200rpm提前撤载观察点。`q`/采集时限不会停止平衡，后轮不启动。

这些数据先回答新档位的空载噪声、长持载和撤载是否可接受；跨日期旧0档比较不能隔离手部冲击。后续需要确认改善幅度时再同日配对，不把这次单组数据解释成精确百分比。

2档已实现，暂不同时改其余参数。1档确认后可把上述命令的 `fast.profile=1` 改为 `fast.profile=2`，名称同步改P2；先90秒空载再持载。需要先看2档候选输出时，用 `fast=shadow fast.profile=2`，它不施加快补偿，也不等价于2档闭环。

恢复本轮已实测的原快补偿档：

```powershell
python tools/bike.py set --out $profileOut fast=on fast.profile=0 equilibrium.moving_mode=off lqr.response_scale=1
```

完全关闭快补偿：

```powershell
python tools/bike.py set --out $profileOut fast=off equilibrium.moving_mode=off lqr.response_scale=1
```
