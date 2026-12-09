# 本轮之后的操作

本轮实测后当前建议回到J1，J2保留作候选。无需立刻加重物品或重新做21/22。

在STOP下、工程根目录执行：

```powershell
python tools/bike.py set lqr.feedback_profile=1 filter.rate.cutoff_hz=8 lqr.response_scale=1 lqr.wheel_scale=1.75 equilibrium.cutoff_hz=0.5 --port COM11 --out experiments/2026-12-01_J1_J2_compare
```

保留本次已经确认的fast ON/profile2、observer ON、equilibrium ON等其余参数。该命令不会开始平衡，不改trim。

已有数据足以继续做observer时间处理与饱和协调的离线分析。不需要为了当前推荐先补测。

如希望做最小反顺序确认，可另选一次J2→J1，两组保持同一物品、同一位置，每侧60秒。放稳后松手，不做额外短推；输入事件标记区分接触、松手、取下。分别使用新名称，避免覆盖：

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-01_J1_J2_compare --name J2_reverse_hold60 --moving --seconds 420 --progress 5
python tools/bike.py record --port COM11 --out experiments/2026-12-01_J1_J2_compare --name J1_reverse_hold60 --moving --seconds 420 --progress 5
```

两条分开运行，采集命令本身不会切换参数。第一条前若选择J2，需STOP下把filter改6、response改1.2；第二条前执行上面的J1完整设置。`--moving`表示联合遥测，不要求行驶。可用`m L_contact`、`m L_hands_off`、`m L_release`及R对应标记。退出采集不会停止平衡。
