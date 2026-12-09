# RF2主反馈：下一次实机操作

更新：现已支持RF2与D116收缩50%同固件测试，优先使用[PAIR_TEST.md](PAIR_TEST.md)的共同目录、360秒记录和统一流程。下文保留RF2单组操作。

本轮优先RF2，暂不叠加T2/fast3。J1仍是已实测基准；RF2的3.6%峰值、8.8%恢复改善来自模型中位数，尚未实测。工程已构建Release，未烧录。

所有命令在工程根目录执行，COM11按实际串口修改。改参前STOP、后轮停稳、结束采集。命令不会启动平衡或后轮。以你已验证J1的LQR/observer/filter/slow/equilibrium/fast ON、momentum shadow为前提；保留trim及其它已有配置。

## 1. 备份、烧录、读回

烧录前：

```powershell
python tools/bike.py save experiments/2026-12-02_lqr_redesign/config_before.json --port COM11
```

按原流程烧录 `build/Release/NuistDynamics.elf`，保留参数区。烧录后：

```powershell
python tools/bike.py show --port COM11
```

## 2. 选择RF2

```powershell
python tools/bike.py set lqr.feedback_profile=2 lqr.response_scale=1 lqr.wheel_scale=1 filter.rate.cutoff_hz=8 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_lqr_redesign
```

**wheel必须设为1。** RF2四系数已包含这次设计的轮速反馈，不要沿用J1的1.75。`fast.profile=2`和`lqr.feedback_profile=2`属于两个不同模块；这次并未改用fast3。

等待工具读回确认，然后按原方式启动平衡。先空载60～90秒，无新增持续振动/异常漂移后，再用原来那件较重物品、原位置，左右各放20～30秒，放稳离手，取下后等恢复。允许先不采集；这只做操作验收，不能估算提升百分比。

## 3. 可选一条完整持载记录

完成简单验收后，STOP并结束原采集，再执行：

```powershell
python tools/bike.py record --port COM11 --out experiments/2026-12-02_lqr_redesign --name RF2_on_hold60 --moving --seconds 320 --progress 5
```

准备好后按原方式启动平衡。稳定后空载约45秒→左侧60秒→撤载恢复45秒→右侧60秒→撤载恢复至少45秒。`--moving`只是联合遥测，本轮后轮保持停止。可在记录中输入：

```text
m L_load
m L_release
m R_load
m R_release
```

各标记在对应操作时输入。320秒包括启动等待；等待较长时优先留足恢复，不为时长赶操作。采集结束不停止平衡。无需新增profile21/22，也不强制先补J1。既有J1可作初步对照，只有结果差异需要消除放置手法混杂时再加同物品重复组。

## 4. 回退J1

STOP、结束采集后：

```powershell
python tools/bike.py set lqr.feedback_profile=1 lqr.response_scale=1 lqr.wheel_scale=1.75 filter.rate.cutoff_hz=8 equilibrium.cutoff_hz=0.5 fast.profile=2 fast=on --port COM11 --out experiments/2026-12-02_lqr_redesign
```

如需刷回不支持RF2的旧固件，先在当前固件恢复profile1并读回。Flash字段布局相同不代表旧固件接受profile2新值。

本次未实现“J1继续驱动，同时完整RF2旁观”的双控制器模式；已有 `lqr=shadow` 是相对旧dynamic的shadow，不能把它用作J1/RF2输出不变对照。直接按上述可回退的ON候选测试即可。
