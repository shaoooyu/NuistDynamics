# 下一条：静止P2与行进ON联合启停

本条是新组合的验证，不代表已完成测试。无需更换固件；不改FOC、机械或前叉。空载，不放物品。保持本轮实际方向：后轮命令为 **−20rpm**。

先停止平衡和后轮，结束并排空上一条采集。在工程根目录PowerShell执行：

```powershell
$handoverOut = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_moving_handover_next'
$handoverCommon = @('lqr=on', 'equilibrium=on', 'lqr.wheel_scale=1.5', 'lqr.response_scale=1', 'equilibrium.cutoff_hz=0.4', 'fast=on', 'fast.profile=2', 'equilibrium.moving_mode=on')
python tools/bike.py record --out $handoverOut --name P2_MOVE_on_20_twice --moving --seconds 300 --progress 5 --observer on --set @handoverCommon
```

其余参数沿用本轮。按既有INIT流程准备后轮，Recording ready并进入自主平衡后：

1. 空载静止平衡约30秒。
2. 在采集终端输入下面两行，行进约60秒：

```text
m move1_start
rear speed -20
```

3. 输入下面两行，停车后继续平衡约40秒：

```text
m move1_stop
rear stop
```

4. 按既有后轮重新使能/INIT要求准备第二次启动，保持采集继续；不要为了重新启动调整龙头。在采集终端输入：

```text
m move2_start
rear speed -20
```

5. 第二次行进约30秒后：

```text
m move2_stop
rear stop
```

6. 再静止平衡至少40秒，然后按既有流程停止平衡、结束并排空采集。300秒只是采集时间上限，`q`及采集结束不会自动停止后轮或平衡。

这条重点检查：静止P2→行进时快补偿是否约0.5秒内淡出、行进平均轮速能否持续保持低值、停车确认后P2淡入是否平顺、第二次启停是否残留参考或补偿状态。若场地不够行进60秒，主动rear stop并保留实际时长即可，不为凑时长用手改变轨迹。

本轮先不提高速度，不做挂物行进。若联合交接正常，随后再单独选择30rpm检查剩余周期波动的速度相关性。

若新组合出现明显新增摆动，停止平衡并结束排空采集后，可回到本轮已测行进组合：

```powershell
python tools/bike.py set --out $handoverOut fast=off equilibrium.moving_mode=on lqr.response_scale=1
```
