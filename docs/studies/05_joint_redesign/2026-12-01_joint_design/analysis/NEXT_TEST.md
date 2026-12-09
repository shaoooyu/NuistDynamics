# J1 下一步实机测试

可以先简单测试、不采集。目的先确认新反馈在实机上正常，再决定是否记录对比；无记录测试不能给出提升百分比。

完整实现说明见 [JOINT_FEEDBACK.md](../../../User/JOINT_FEEDBACK.md)，模型筛选结果见 [REPORT.md](REPORT.md)。以下在工程根目录执行，COM11按实际串口替换。

## 1. 备份、烧录与核对

停止平衡，在烧录前导出原参数：

```powershell
python tools/bike.py save experiments/2026-12-01_joint_design/config_before.json --port COM11
```

烧录当前Release，保留参数区，不做整片擦除。然后检查参数：

```powershell
python tools/bike.py show --port COM11
```

旧配置迁移后新增的 `lqr.feedback_profile` 应为0。先以原档确认正常。候选以已测试的 LQR ON、observer ON、LP8、slow ON、equilibrium ON、fast ON/profile2、momentum SHADOW 为基础。下方命令只改四个字段，不会自动打开这些功能。

## 2. STOP下切换完整J1组合

```powershell
python tools/bike.py set lqr.feedback_profile=1 lqr.wheel_scale=1.75 lqr.response_scale=1 equilibrium.cutoff_hz=0.5 --port COM11 --out experiments/2026-12-01_joint_design
```

先空载平衡1～2分钟，再用此前同一物品、同一位置，左右各放20～30秒，取下后等待恢复。比较新增持续振动、加载/卸载飞轮峰值及恢复情况。先验证静止持载，不同时调整FOC、observer或行进门控。

## 3. 回退到原实测组合

在STOP下执行：

```powershell
python tools/bike.py set lqr.feedback_profile=0 lqr.wheel_scale=1.5 lqr.response_scale=1 equilibrium.cutoff_hz=0.4 --port COM11 --out experiments/2026-12-01_joint_design
```

若烧录前的参数不同于这里的原实测组合，以完整备份为准。

## 4. 可选记录

两条命令分开运行：

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_joint_design --name J1_baseline --seconds 180 --progress 5
python tools/bike.py record --port COM11 --out experiments/2026-12-01_joint_design --name J1_hold60 --moving --seconds 320 --progress 5
```

持载流程：空载45秒→一侧60秒→撤载45秒→另一侧60秒→撤载至少45秒。`--moving`选择联合遥测，无需后轮行驶；可输入 `m L_load`、`m L_release` 等事件标记。采集命令不会启动电机，结束采集也不会停止平衡。
