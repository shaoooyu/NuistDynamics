# T2联合瞬态候选：一次有明确对照的验收

后续更新：现优先测试[RF2主反馈候选](../../2026-12-02_lqr_redesign/analysis/NEXT_TEST.md)，保持fast2，先不叠加本页T2。本页保留作独立候选的历史操作记录，不需要先完成它才能继续。

当前实机基准仍是J1。新T2是本轮离线筛选候选，尚无实机收益数据。已在当前工程实现`fast.profile=3`，Release已构建，未烧录。

## 参数与开关

| 参数 | J1回退 | T2候选 |
|---|---:|---:|
| lqr.feedback_profile | 1 | 1 |
| filter.rate.cutoff_hz | 8 | 8 |
| lqr.response_scale | 1 | 1.1 |
| lqr.wheel_scale | 1.75 | 1.85 |
| equilibrium.cutoff_hz | 0.5 | 0.55 |
| fast.profile | 2 | 3 |
| fast.mode | 2（on） | 2（on） |

新3档保留2档的2Hz估计器和0.85补偿增益，在其平衡点估计后增加4Hz、系数0.5的有界超前环节。补偿上限仍为0.60Nm，总力矩上限仍为1.6Nm。不需要改宏。

命令以你此前J1已启用LQR、observer、角速度滤波、平衡参考和fast为前提；不改变后轮、转向、FOC或observer参数。均在工程根目录执行，COM11按实际端口修改。所有改参须STOP并结束采集。

## 推荐操作

1. 烧录前备份；烧录当前`build/Release/NuistDynamics.elf`并保留参数区，随后读回。以下两条分别在烧录前、烧录后运行：

```powershell
python tools/bike.py save experiments/2026-12-02_joint_transient/config_before.json --port COM11
python tools/bike.py show --port COM11
```

2. 先设T2 ON；确认工具读回一致再按原方式启动平衡。程序不会自动启动平衡或后轮：

```powershell
python tools/bike.py set lqr.feedback_profile=1 filter.rate.cutoff_hz=8 lqr.response_scale=1.1 lqr.wheel_scale=1.85 equilibrium.cutoff_hz=0.55 fast.profile=3 fast=on --port COM11 --out experiments/2026-12-02_joint_transient
```

3. 先空载60～90秒，关注是否新增持续振动或飞轮持续漂移；正常后，同一较重物品、同一位置左右各持载20～30秒，放稳后完全离手，取下后等恢复。可以不采集，先做简单验收，不增加重量。

4. 愿意记录时，建议只有一条T2持载记录即可继续分析。先完成空载验收，再STOP并结束已有采集，运行以下命令，然后按原方式启动平衡：

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-02_joint_transient --name T2_on_hold60 --moving --seconds 320 --progress 5
```

平衡稳定后空载约45秒→第一侧60秒→撤载恢复45秒→第二侧60秒→撤载恢复至少45秒。若启动等待较长，可先做20～30秒持载，不为凑时长赶操作。记录中可输入`m L_load`、`m L_release`、`m R_load`、`m R_release`标记操作。`--moving`只是联合遥测，不需要后轮行进。采集结束不停止平衡。

现有J1较重物品记录可作初步对照，不强制再做一组。需要确认差异确实来自参数时，再补J1同物品记录；新旧手动放置波形不能视为完全相同输入。

## Shadow如何使用

已有`fast=shadow`可用于新3档，但含义是**计算快补偿而不施加任何fast输出**，不是“保留旧2档fast ON，同时旁观新3档”。因此它不能作为当前J1输出不变的直接对照。此次不强制做shadow；只希望检查候选遥测时，可在空载下进行：

```powershell
python tools/bike.py set lqr.feedback_profile=1 filter.rate.cutoff_hz=8 lqr.response_scale=1 lqr.wheel_scale=1.75 equilibrium.cutoff_hz=0.5 fast.profile=3 fast=shadow --port COM11 --out experiments/2026-12-02_joint_transient
python tools/bike.py record --port COM11 --out experiments/2026-12-02_joint_transient --name LEAD3_shadow_empty --moving --seconds 90 --progress 5
```

上述两条依次运行，期间仍自行启动/停止平衡。Shadow之后若测试T2，重新STOP、结束采集，执行前面的完整T2命令。

## 一条命令回退J1

```powershell
python tools/bike.py set lqr.feedback_profile=1 filter.rate.cutoff_hz=8 lqr.response_scale=1 lqr.wheel_scale=1.75 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_joint_transient
```

如需刷回不支持3档的旧固件，先在当前固件STOP状态将`fast.profile`恢复2并读回确认。配置仍为v17、Flash仍为v18，未新增字段；旧固件不认识数值3，不能把“结构兼容”误解成“所有新值都能回退”。

## 这次验证什么

主要看撤载轮速峰值、撤载后恢复时间、放置期间的反向预摆与限幅，以及持载末段轮速。离线结果约为峰值中位数下降4.9%、恢复缩短7.1%，不是保证实机提升，也没有达到此前10%～20%的筛选目标。

完整模型族中T2有一个新增失效组合，且某些加载峰值更高；固定实测输入回放的8～20Hz指令RMS约增加0.4mN·m。故先验收、保留回退，不以更重物品找极限。具体模型与分布见[报告](REPORT.md)。
