# 下一轮：同固件快补偿对照

优先保持当前固件和其余参数，不增加增益。每次切换前停止平衡并结束、排空采集；软件不会自动启动平衡。

工程根目录 PowerShell 初始化：

```powershell
$compareOut = 'D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-30_fast_compare'
$compareCommon = @('lqr=on', 'equilibrium=on', 'lqr.response_scale=1', 'lqr.wheel_scale=1.5', 'equilibrium.moving_mode=off')
```

三组分别执行，完成一组再运行下一条，其余设置沿用本次成功配置：

```powershell
python tools/bike.py record --out $compareOut --name FAST_OFF_hold20_R1 --moving --seconds 240 --progress 5 --observer on --set @compareCommon fast=off
```

```powershell
python tools/bike.py record --out $compareOut --name FAST_ON_hold20_R1 --moving --seconds 240 --progress 5 --observer on --set @compareCommon fast=on
```

```powershell
python tools/bike.py record --out $compareOut --name FAST_OFF_hold20_R2 --moving --seconds 240 --progress 5 --observer on --set @compareCommon fast=off
```

每组：空载45秒→左持载20秒→取下40秒→右持载20秒→取下40秒。同物品、同位置、尽量一致放置速度。采集终端输入 `m L_load`、`m L_release`、`m R_load`、`m R_release`；标记不是接触力测量。可请旁人打标，避免同时放置和操作电脑。称一次物品质量，记录左右横向力臂，有助于区分长期负载与手部瞬态。

这三组是小规模对照，不保证足够构造可靠95%因果置信区间。目的首先是判断ON的轮速峰值改善能否超过两组OFF自身的差异，以及是否存在空载振动或撤载尾段代价。若时间有限，先OFF和ON两组即可，第三组用于检查漂移。沿用此前1200rpm提前撤载观察点，不用加重测极限；采集结束不自动停止平衡。

随后同物品做ON双侧各60秒，检查持载末段轮速斜率、参考是否顶限、卸载后是否复位。行进参考交接为独立下一阶段，操作见 User/FAST_BALANCE.md，先 fast=off，再分别 moving shadow/on、20rpm无偏载。
