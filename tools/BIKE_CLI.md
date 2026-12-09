# 命令行调试助手

在工程根目录执行，默认 **COM11 / 921600**。需要 Python 和 `pyserial`；首次缺依赖时执行 `python -m pip install pyserial`。
支持配置 v5–v8 固件，复用现有二进制采集器，不分析、不评分、不自动选参。以后每轮直接复制给出的命令即可。

## 命令行易用性更新（2026-11-20）

直接运行 `python tools/bike.py` 显示入口和示例，不连接设备。
`--port`、`--baud`、`--out` 可以放在动作之前或之后，原有命令继续兼容。

```powershell
# 离线列出串口（不打开串口）与参数字典
python tools/bike.py ports
python tools/bike.py fields
python tools/bike.py fields --group dynamic

# 查看板端实际参数；中文分组、名称、单位和短名
python tools/bike.py show --port COM11
python tools/bike.py show --group slow

# 先只读预览：包含自动联动的 mode / filter，不写参数、不创建文件
python tools/bike.py set Rlow=12.5 mode=shadow --dry-run
python tools/bike.py load experiments/my_baseline.json --dry-run
python tools/bike.py record --moving --set slow=shadow --dry-run

# 实际改参：去掉 --dry-run，仍使用原有备份、事务和读回核对
python tools/bike.py set Rlow=12.5 mode=shadow

# 带实验备注采集，每5秒显示进度
python tools/bike.py record --moving --name baseline --seconds 300 --note "平地，后轮20rpm" --progress 5
```

参数组：`speed` 轮速环、`angle` 倾角环、`rate` 角速度环、`reference` 直立点与保护、
`dynamic` 动态反馈、`filter` 滤波、`slow` 慢参考、`observer` 观测器、`momentum` 飞轮余量与慢参考协调。
配置 v10 新增 `momentum=off/shadow/on`，默认 shadow；ON 要求已有 slow=on。
`--moving` 在静止与行进时都会记录 `.momentum.csv`，`status` 可查看余量与协调状态。
完整操作和算法见 [MOMENTUM_REFERENCE.md](../docs/control/MOMENTUM_REFERENCE.md)。
字典覆盖所有支持版本，`show` 只显示当前板端支持的字段。显示和输入单位保持一致，
例如 `limit.roll_ref_rad` 仍为 rad，`trim` 仍为 deg。

`--dry-run` 需要连接板端读取当前配置；只预览变化，不能替代固件参数范围和运行状态校验。
不会发送 `param begin/set/validate/apply`，也不会开始采集。已有草稿会在预览中提示。

采集窗口新增 `status`（显示本地最新状态）和 `h` / `help` / `?`（操作帮助），均不发送串口命令。
默认不自动显示进度；加 `--progress 5` 后每5秒显示准备/记录/排空阶段、已用时间/总时限、车辆状态、样本数、缺失tick、CRC错误、
IMU倾角、原始角速度和飞轮转速。车辆状态与数值来自最近收到的样本，旁边显示其距今时间；
这是接收新鲜度，不代表传感器自身有效性。无新数据时不会把旧值标成新值。
`--progress 0`（默认）关闭自动进度输出，采集就绪/收尾提示与手动 `status` 仍保留。

`--note` 保存到同名 `.run.json` 的 `note` 字段。采集结束时输出质量摘要、数据、配置和实验信息路径。
`q` / Ctrl+C 仍只结束记录，不停止平衡或后轮；`rear stop` 才关闭后轮输出。
底层采集器新增可选结构化 `on_progress` 回调，控制逻辑与命令行展示分开，便于后续可视化复用。

## 常用命令

```powershell
# 只查看当前实际参数
python tools/bike.py show

# 备份当前完整参数到电脑，文件必须尚不存在
python tools/bike.py save experiments/my_baseline.json

# 停车后一次修改多个参数（这里只演示语法，数值按当轮方案）
python tools/bike.py set K=100 Rlow=12.5 fc=2.5 mode=shadow

# 无激励连续记录，完整 schema5，自动生成文件名
python tools/bike.py record --name baseline --seconds 300

# 修改参数并接着采集，省去单独 set；只有读回核对成功才进入采集
python tools/bike.py record --name candidate_shadow --set Rlow=12.5 fc=2.5 mode=shadow

# 使用当前实际参数执行已有 profile17
python tools/bike.py record --name candidate_p17 --profile 17

# 恢复此前导出的完整参数；仍自动备份恢复前的配置
python tools/bike.py load experiments/my_baseline.json

# 非默认串口；全局选项也可以放在 show/set/record 等动作之后
python tools/bike.py --port COM7 show
python tools/bike.py --out experiments/my_batch record --name baseline
```

短名：`K`、`W`、`Rhigh`、`Rlow`、`fc`（动态支路转折频率）、`lp`（角速度低通频率）、`mode`、`filter`、`speedp`、`anglep`、`ratep`、`trim`（度）。其余参数使用固件完整字段名，例如 `pid.rate.ki=0.01`。`K` 是动态控制参数，不是静态角度环 Kp。

`mode=shadow/on` 自动将反馈滤波设为 ON，保留其截止频率；不会改变其它动态系数或 PID。其它未指定参数保持当前值。若要恢复完整配置，用 `load`，无需手动逐项改回。

## 操作顺序与文件

1. 按原方式停车并确认停止；原采集若仍运行，先在原窗口按 `q`，等待排空完成。关闭占用串口的其它程序。
2. 执行当轮命令。修改前自动导出电脑备份，串口整组 `begin/set/validate/apply`，随后核对全部字段。`apply` 自动持久化到板端当前槽；电脑备份不占板端 1～5 槽。
3. 采集显示 `Recording ready` 后按原方式启动平衡。无 `--profile` 为无激励记录；有 `--profile` 时稳定后按 Enter 开始激励。
4. `q` 或 Ctrl+C 收尾采集；平衡仍继续，停车使用原来的操作。
5. 生成同名前缀的 `.csv`、`.bin`、`.quality.json`、`.config.json`、`.run.json`，一起交给助手分析。采集器原有质量信息保留，不做运动表现评分。

默认输出 `experiments/日期_debug/`，名称含时间戳和短随机串，不覆盖历史数据。备份在该目录的 `backups/`。普通基线默认总时限 300 秒；profile1～20 和 profile22 为 360 秒；profile21 为 600 秒；均从采集器启动计时，包含等待平衡/按 Enter 的时间。可用 `--seconds` 修改。

新增 profile22 为 0.70 Hz、18 mN·m、AB 双相位，总计 184 秒，需烧录支持该档的固件；本轮 C 参数命令见 [profile22 操作卡](../docs/archive/identification/PROFILE22_IDENTIFICATION.md)。

配置读回和采集冻结元数据会逐字段核对，不一致则不开始激励。已有未处理草稿会拒绝改参/采集，不替用户丢弃草稿。应用结果不明时保留备份，不自动重试或回滚；先 `show` 核对。修改被拒绝时可用原串口/UI入口处理草稿，脚本不会自动清故障、停车、初始化电机或开始平衡。

2026-11-06：配置文本完整回复后若出现损坏/缺字段/摘要不符，`param show` 最多只读查询3次，不重发begin/set/apply。命令拒绝或超时不自动重试。改参后仍无法核验时，将收到的损坏行保存到backups下readback_error文件。参数变化按板端float32位值判断，避免把0.00364140002与0.0036414误当作不同配置。这一更新只涉及电脑脚本，无需烧录。

这是一轮一个命令的工具，没有连续自动扫参，没有分析或推车事件标记。实车串口端到端验证仍需首次使用完成。
# 行进联合采集（2026-11-16）

2026-11-19实测后修正：当前默认`two_turn_control_v3`将历史有效性与积分准入分开，
兼容读取v1/v2旧数据，新增后轮fault/实际输出关闭/积分暂停/窗口超龄状态。
请使用[v3固件与采集操作](../docs/archive/engineering_notes/MOVING_REFERENCE_V3_20261119.md)。

2026-11-19：当前默认固件已把两轴转均值接入行进慢参考。`slow=on`会实际作用，
`slow=shadow`只计算整个慢参考候选。原S1回退使用`APP_MOVING_REFERENCE_ENABLE=0`固件。
ON固件、开关、完整输出目录及20→30→20操作见[接入说明](../docs/archive/engineering_notes/MOVING_REFERENCE_ON_20261119.md)。
新版脚本同时识别`two_turn_control_v2`及旧`two_turn_shadow_v1`；不要把v2字段解释成独立shadow。

2026-11-18历史版本：两轴转偏置估计shadow另存 `.bias.csv`，概览仍放在
`analysis/`。它独立于 `slow=on/shadow`，只记录候选值，不接入电机控制。
烧录文件、宏开关、字段及20→30操作见 [行进偏置shadow说明](../docs/archive/engineering_notes/MOVING_BIAS_SHADOW_20261118.md)。

`record --moving` 保留 500 Hz 主数据，加入 20 Hz 后轮/转向、10 Hz 慢参考及事件。IMU 字段不扩展，记录不会启动电机。详细字段、操作、质量检查与重放见 [行进联合采集说明](../docs/archive/engineering_notes/MOVING_CAPTURE_20261116.md)。

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-16_moving_balance_next record --moving --name R03_20rpm_stop_balance_on --seconds 240
```

等待 `Recording ready` 后使用车辆控制启动平衡。`m 标签` 添加人工标记，`q` 只结束记录。转向实测源当前未接入，会明确记录为缺失，不用指令冒充实测。

2026-11-18：`--moving`采集窗口现在可直接输入`rear speed 20`、`rear speed 30`更新后轮目标，`rear speed`查询目标，`rear status`查询实际状态，`rear stop`关闭后轮。逐行按Enter发送，复用采集串口，无需另开串口工具。省略时长持续运行；例如`rear speed 20 40000`表示运行40000 ms。`rear speed 0`保持速度环开启，`rear stop`关闭输出。

速度和查询命令等待`Recording ready`后受理；提前输入不排队。主控仍检查车辆状态和速度范围，不自动INIT。显式`rear stop`在准备和排空阶段也可发送。窗口显示主控回复，2 s无回复标为未确认，不自动重发；`accepted=1`不等于已到目标速度。新增同名前缀`.commands.jsonl`保存请求与回复，`.quality.json`附最终状态。`q`和Ctrl+C依旧只结束采集，不停电机。此功能只需更新电脑脚本，使用现有支持`rear speed`的固件。



## develop 配置 v9（2026-11-21）

周期附加阻尼已移至 `feature/periodic-damping-draft`。develop 不再接受 `periodic` / `periodic.*` 参数，也不生成实时 `.periodic.csv`。主反馈、observer、慢参考、行进参考与后轮控制保留。离线解码仍支持旧 v8 配置和周期遥测，便于读取历史实验。

Flash v5～v9 自动只读迁移到当前参数结构，保留六个槽位中的其余参数；下次显式保存写入 Flash v10。启动不会主动擦写。配置元数据版本 v9 与 Flash 存储版本 v10 是不同编号。
