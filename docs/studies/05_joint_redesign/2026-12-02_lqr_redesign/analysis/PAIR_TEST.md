# RF2与D116收缩50%：同一固件顺序测试

2026-12-02。已新增 `lqr.feedback_profile=3`，代号D50，对应离线 `D116_b50`；profile2仍为RF2。两组一次烧录即可测试，切换必须STOP并结束采集。它们是主反馈档；`fast.profile` 两组都为2。无需改宏。

| 参数 | RF2 | D50 |
|---|---:|---:|
| lqr.feedback_profile | 2 | 3 |
| lqr.response_scale | 1 | 1 |
| lqr.wheel_scale | 1 | 1 |
| filter.rate.cutoff_hz | 8 | 8 |
| equilibrium.cutoff_hz | 0.5 | 0.5 |
| fast.profile | 2 | 2 |

本轮只比较主反馈。保持之前验证的LQR、observer、filter、slow、equilibrium、fast ON及momentum shadow；保留trim、后轮/转向/FOC配置。后轮停止，不加新物品重量，不叠加fast3或其它参数变化。首次空载若出现明显持续振荡，停止该组并保留记录即可。

## 1. 备份并烧录

工程根目录PowerShell执行，COM11按实际端口改。先STOP并结束采集：

```powershell
python tools/bike.py save experiments/2026-12-02_feedback_pair/config_before.json --port COM11
```

按原流程烧录当前 `build/Release/NuistDynamics.hex` 或 `.elf`，保留参数区。使用本工程更新后的tools。然后：

```powershell
python tools/bike.py show --port COM11
```

旧固件不支持profile3。本版不改变默认配置，也不自动启动平衡。

## 2. 第一组RF2

STOP且结束采集时：

```powershell
python tools/bike.py set lqr.feedback_profile=2 lqr.response_scale=1 lqr.wheel_scale=1 filter.rate.cutoff_hz=8 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_feedback_pair
python tools/bike.py record --port COM11 --out experiments/2026-12-02_feedback_pair --name RF2_hold60 --moving --seconds 360 --progress 5
```

等参数成功读回、采集准备好，再按原方式启动平衡。命令不会启动电机。

**平衡稳定后的统一流程：空载60秒→左侧持载60秒→取下恢复60秒→右侧持载60秒→取下恢复至少60秒。** 总300秒，另外60秒留给启动。若启动等待超过一分钟，不要压缩持载/恢复时间；可延长记录时长。放稳完全松手，除放上/取下外不碰车。同一物品、同一横向位置；两组都左侧先、右侧后。

操作时在采集终端输入相应标记并回车：

```text
m L_load
m L_release
m R_load
m R_release
```

标记紧邻真实操作，勿为打标延长接触。`--moving`用于联合遥测，本轮无需后轮行进。`q`或采集超时只结束记录，不停止平衡；按原方式另行STOP。

## 3. 第二组D50

第一组结束后STOP、结束采集、等电机停稳，然后：

```powershell
python tools/bike.py set lqr.feedback_profile=3 lqr.response_scale=1 lqr.wheel_scale=1 filter.rate.cutoff_hz=8 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_feedback_pair
python tools/bike.py record --port COM11 --out experiments/2026-12-02_feedback_pair --name D50_hold60 --moving --seconds 360 --progress 5
```

启动平衡后完全重复第一组流程。两组初始飞轮转速尽量接近，勿在平衡中手动阻挡飞轮来调整初始状态。两组放置手法不必追求完全相同，保持同物品、位置和持载时间即可，分析时连同接触段和初始状态一起比较。

两条完整持载记录足够开始下一轮分析，不要求新增激励、行进或短推，也不强制补J1。若之前RF2已经有相同配置、同物品的完整记录，可只补D50并注明记录名。

## 4. 回退J1

STOP并结束采集后：

```powershell
python tools/bike.py set lqr.feedback_profile=1 lqr.response_scale=1 lqr.wheel_scale=1.75 filter.rate.cutoff_hz=8 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_feedback_pair
```

刷回不支持新档的旧固件前，先在本版恢复profile1并读回。Flash仍v18、配置仍v17/66字段，布局兼容不等于旧程序接受新档位。

## 5. 测什么、如何取舍

RF2模型恢复中位数缩短8.8%，D50缩短16.1%；60秒持载后分别约缩短0.38秒、0.71秒。这是条件模型结果，未成为实机收益。D50有1个新增未恢复工况、少数恢复尾部明显变长；本轮卸载后留60秒，就是为了同时看早期恢复和后段是否回摆/漂移。

主指标：加载/卸载轮速峰值、卸载恢复时间、限幅占用、持载末段漂移与振动。接受少数指标小幅退化，但不把持续未恢复隐藏在总体平均里。实测手动放置不同，因此首轮给出分事件证据和方向，不把两条记录当作统计上充分的随机重复试验。

## 6. 实现

D50系数为 `m=0.9654175046545351, a=4.8363523031844124, b=1.4795050718450469, c=0.0003342611605364439`，直接取自 `synthesis.json` 的D116_b50。它与RF2共用现有参考、fast注入及限幅后命令记忆路径。未改默认档、FOC和保护阈值。参数描述、电脑CLI、界面、采集系数审计同步支持profile3。

详细模型结果见 [REPORT.md](REPORT.md)，逐工况数据见 `full_selected.json`，部署核对见 `d50_implementation_verification.json`。

当前验证：18个C测试套件/变体和95个Python测试通过；覆盖D50配置持久化、联合采集、实际系数审计、限幅和参考约束。D50部署路径与离线研究内核在900个代表工况的16项输出指标完全一致。原反馈/J1/RF2各80000周期输出及debug字节一致（`preserved_profiles.json`）。Release构建通过，RAM124712B，FLASH197972B；未烧录。
