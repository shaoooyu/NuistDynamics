# 重构版实机核对

这轮核对配置恢复和正常控制等价性，不做新增益扫描。电脑工具使用当前工程版本；默认串口 COM11，若实际不同替换命令中的端口。

## 1. 烧录前保存配置

车辆 STOP 后执行：

```powershell
python tools/bike.py save experiments/2026-12-01_control_cleanup/config_before.json --port COM11
```

保存命令不会覆盖同名文件；若之前保存过，换一个文件名。烧录 `build/Release/NuistDynamics.elf` 时保留末尾参数区，不使用全片擦除。本版能够直接读取原 v17 记录，不需要恢复默认值或清空 Flash。

## 2. 烧录后核对

```powershell
python tools/bike.py show --port COM11
```

应保留你烧录前的全部参数。当前验证基线为 LQR ON、response_scale=1、wheel_scale=1.5、observer ON、LP8 ON、slow ON、equilibrium ON、fast ON/profile2、equilibrium.moving_mode ON、momentum shadow。旧 dynamic 是否 ON 不决定 LQR 输出，不必为了本轮修改它。

`show` 会标明实际输出控制器、旧增益的比较用途和共用保护参数。如果需要恢复导出的完整配置，在 STOP 下执行：

```powershell
python tools/bike.py load experiments/2026-12-01_control_cleanup/config_before.json --port COM11
```

本轮不要顺带更改 FOC 或其它控制参数，否则无法验证这次重构的等价性。

## 3. 一条空载基线

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_control_cleanup --name CLEANUP_P2_baseline --seconds 180 --progress 5
```

按原方式启动平衡，稳定后不碰车，记录约180秒。命令本身不会启动平衡；采集结束也不会自动停止平衡。无 profile，不注入辨识激励。

重点检查：参数与烧录前一致、没有重启/故障、LQR 诊断完整，静态轮速及力矩统计与已有基线同量级。软件回归中的3176字节 RAM收益不需要实机测量来确认。

## 4. 若同步采持载，只做这一条

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_control_cleanup --name CLEANUP_P2_hold60 --seconds 320 --progress 5 --note "同一物品同一位置左右各60s；记录实际放置和撤载时间"
```

开始平衡后先空载45秒；一侧放同一物品60秒，取下后空载45秒；另一侧60秒，取下后继续至少45秒。时限含准备等待，按实际稳定时刻安排。记录放上/取下的实际时刻。若方便称量重量和横向距离，一并记录；不知道仍可分析。

无需这轮重做 profile21/22、短推对照、整个行进矩阵。30rpm长稳态行进属于后续行进性能验证，不是本轮重构验收的前置条件。

## 5. 后续分析目标

用现有数据继续联合估计共同动力学和每段平衡点漂移，整份记录留出检验。当前交叉验证尚未显示新动力学中心对原模型有足够一致的优势，因此本版没有替换反馈/观测器模型系数。目标是改善持续受力与撤载过程，而非追求某一段数据的更高拟合分数。
