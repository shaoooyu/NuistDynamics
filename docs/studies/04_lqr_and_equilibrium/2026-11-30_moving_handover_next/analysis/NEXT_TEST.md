# 下一条：30rpm延长行进与重复启停

保持当前固件和P2＋行进ON，不改机械、FOC或其它增益，空载。先停止平衡、后轮并结束排空上一条采集，在工程根目录PowerShell执行：

```powershell
$moving30Out = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_moving_30_extended'
$moving30Set = @('lqr=on', 'equilibrium=on', 'lqr.wheel_scale=1.5', 'lqr.response_scale=1', 'equilibrium.cutoff_hz=0.4', 'fast=on', 'fast.profile=2', 'equilibrium.moving_mode=on')
python tools/bike.py record --out $moving30Out --name P2_MOVE_on_30_extended --moving --seconds 300 --progress 5 --observer on --set @moving30Set
```

沿用既有INIT流程。Recording ready并进入自主平衡后，静止约30秒；确认轮速已回到低值，再在采集终端输入：

```text
m move1_start
rear speed -30
```

本次优先让这段行进达到40～60秒，随后：

```text
m move1_stop
rear stop
```

继续平衡约40秒。若场地允许在不碰车、不调整龙头的条件下再次启动，按既有后轮重新使能/INIT要求准备后，保持同一条采集与平衡继续：

```text
m move2_start
rear speed -30
```

20～30秒后：

```text
m move2_stop
rear stop
```

再保持静止平衡至少40秒，随后按原流程停止平衡、结束并排空采集。`q`或采集时间结束不会自动停平衡或后轮。

场地若不允许连续两次启动，只完成第一段延长行进即可，记录实际时长；不要为了满足时间而用手改变轨迹。相对本轮30rpm仅16.5秒，延长第一段更有价值：检查飞轮均值是否最终回到低值，获取更多周期分析相位结构。无需再强制补20rpm或shadow。
