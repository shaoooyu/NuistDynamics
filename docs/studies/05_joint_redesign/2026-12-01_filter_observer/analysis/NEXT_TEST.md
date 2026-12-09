# J2 简单验收

> 2026-12-02：本页首测建议已被后续实测替代，请勿据此再次优先切换 J2。当前基准为 J1（LP8、response1），见[最新报告与操作](../../2026-12-02_model_constraints/analysis/REPORT.md)。下文保留历史实验步骤。

J2是完整参数组合的名称，`lqr.feedback_profile`仍为1。本次首测建议由上一轮J1更新为J2；无需先完成J1测试。可以先不采集。

在工程根目录执行，COM11按实际端口替换。先STOP，烧录前保存原参数：

```powershell
python tools/bike.py save experiments/2026-12-01_filter_observer/config_before.json --port COM11
```

烧录当前Release，保留参数区，然后检查原参数和原档正常：

```powershell
python tools/bike.py show --port COM11
```

候选以已测的LQR ON、observer ON、filter ON、slow ON、equilibrium ON、fast ON/profile2、momentum SHADOW为基础。下面只改五个字段，不隐式开启上述功能；不改trim。

## STOP下选择J2

```powershell
python tools/bike.py set lqr.feedback_profile=1 filter.rate.cutoff_hz=6 lqr.response_scale=1.2 lqr.wheel_scale=1.75 equilibrium.cutoff_hz=0.5 --port COM11 --out experiments/2026-12-01_filter_observer
```

空载1～2分钟→同一旧物品、同一位置一侧20～30秒→撤载等待恢复→另一侧20～30秒→撤载。关注持续振动、加载/撤载时飞轮冲高及恢复。新组合在8Hz噪声传递上代价较大，不能只看20Hz改善；不增加负载重量。

## STOP下回退原P2

```powershell
python tools/bike.py set lqr.feedback_profile=0 filter.rate.cutoff_hz=8 lqr.response_scale=1 lqr.wheel_scale=1.5 equilibrium.cutoff_hz=0.4 --port COM11 --out experiments/2026-12-01_filter_observer
```

若烧录前不是这组原实测参数，以完整备份为准。仅回到上一轮J1则保留profile1、wheel1.75、equilibrium0.5，将filter改8、response改1。

## 可选采集

空载和持载分别执行：

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_filter_observer --name J2_baseline --seconds 180 --progress 5
python tools/bike.py record --port COM11 --out experiments/2026-12-01_filter_observer --name J2_hold60 --moving --seconds 320 --progress 5
```

持载：空载45秒→一侧60秒→撤载45秒→另一侧60秒→撤载至少45秒。`--moving`是联合遥测，不需后轮行驶。可输入`m L_load`、`m L_release`标记。采集不会启动电机，结束采集不会停止平衡。

此次没有更换observer算法，没有改FOC、行进控制或前叉。仿真结果与限制见[REPORT.md](REPORT.md)。
