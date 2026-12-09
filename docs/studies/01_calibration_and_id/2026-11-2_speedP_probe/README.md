# S1速度P试验：2026-11-03结果与下一轮操作

实际完成：S1-1速度P=0.000050，S1-2=0.000045，S1-3=0.000040；均为角速度P=10、角度P=10.404、I/D=0，实际指令核验支持三份均为8 Hz主动反馈滤波。[完整分析](analysis/report.md)。以下新操作取代文末的原A基础V1/V2计划。

优先验证**角速度P=10、角度P=10.404、速度P=0.000040、所有I/D=0、滤波on**。车上STOP状态设置并核对PID，退出TUNE根页确认保存；不要误填小数位。脚本不修改PID，`--rate-filter on`只明确配置滤波。当前源码默认off，滤波模式不随PID存入Flash。

先做180秒无推车基线。STOP、电机停止、其它串口工具关闭后运行：

```powershell
python tools/record_identification.py COM11 experiments/2026-11-3_S1_speed40_lp8/raw/baseline_001.csv --profile 11 --rate-filter on --baseline --seconds 180
```

看到`Recording ready: baseline only`后，用原有操作进入平衡，不推车、不拨车头对零。`--baseline`下Enter不会注入，profile仅作为采集配置。时间从脚本启动计算，尽量保留至少120秒自主平衡。结束记录后按原操作停车。

基线无持续恶化且满足原辨识启动条件时，做同参数profile 11：

```powershell
python tools/record_identification.py COM11 experiments/2026-11-3_S1_speed40_lp8/raw/profile_011.csv --profile 11 --rate-filter on --seconds 240
```

仍从STOP开始，配置完成后进入自主平衡，稳定后Enter开始，之后不碰车。启动轮速要求绝对值低于500 rpm；原保护均保留。完整注入流程自Enter起约152秒，240秒包括之前准备时间，需给完整过程留足时间。沿用0.55/0.7/3 Hz、每分量6 mN·m，不加大激励。先发回这两份CSV、BIN、quality.json即可。

前两份评估后，同参数补profile 13/14，每条分别从STOP开始，稳定后Enter：

```powershell
python tools/record_identification.py COM11 experiments/2026-11-3_S1_speed40_lp8/raw/profile_013.csv --profile 13 --rate-filter on --seconds 240
python tools/record_identification.py COM11 experiments/2026-11-3_S1_speed40_lp8/raw/profile_014.csv --profile 14 --rate-filter on --seconds 240
```

13为0.55+1.6 Hz，14为0.55+2.2 Hz，每分量6 mN·m；当前代码已有，暂不用15/16。使用schema 3明确记录模式及raw/filtered双路，无需仅为补元数据重做三份手推。

`q`、到时、辨识ABORT不能当作停止平衡，停车用原操作。已有文件不覆盖，重测加后缀。基线若轮速持续恶化或振动明显加重，先回馈基线，不自动注入。后段高频根因与新增动量管理继续按用户安排后置。

---

## 历史计划（已被上面的实测方案取代，不按此重复执行）

依据：[加入003后的分析](../2026-11-2_manual_disturbance/analysis/report_003.md)。后段高频根因处理、慢参考及新增动量管理按用户安排后置。本轮不改变固件，不运行辨识profile，先用手动短推检验模型预测。

|档位|角速度P|角度P|速度P|文件|
|---|---:|---:|---:|---|
|A参考，已有003|9|11.56|0.000050|无需立即补测|
|V1，先测|9|11.56|0.000045|manual_V1.csv|
|V2，V1正常后再测|9|11.56|0.000040|manual_V2.csv|

I/D全部为0。STOP状态修改Wheel speed P，退出TUNE根页确认`DEFAULT SAVED`；检查另外两个P确实为9和11.56。不要误填为0.00045。upright、限幅及原保护不变。

进入稳定自主平衡后开始记录，COM5换为实际端口：

```powershell
python tools/record_debug.py COM5 experiments/2026-11-2_speedP_probe/raw/manual_V1.csv --seconds 100 --rate 500 --format bin
```

前10秒不碰车；约10、25、40、55、70秒各短推一次，推同一车身位置，松手后至少留12～15秒观察。避免追求相同角度而追加推力，避免拨动车头对零；最后留约20秒无接触。记录推车方向与大致松手时刻即可，不要求精确施力标定。

完成后先停车。V1若正常且推车间轮速没有持续恶化，可在STOP改为V2，再执行：

```powershell
python tools/record_debug.py COM5 experiments/2026-11-2_speedP_probe/raw/manual_V2.csv --seconds 100 --rate 500 --format bin
```

若V1明显恶化，恢复A并回馈V1，不自动继续V2。降低速度P在相同恒定平衡角偏差下会增加稳态轮速占用，V1约11%、V2约25%；不要仅凭摆动更快消失判断改善。

采集脚本只负责记录，不改变参数、不启停平衡；到100秒或Ctrl+C只结束记录。停止平衡使用车上原有操作。保留CSV、BIN、quality.json，已有文件不要覆盖，重测增加后缀。

发回数据后按文件头核对参数，比较低频衰减/回摆、轮速均值与漂移、力矩余量。本轮不要求再加推力或新增激励频点，也未把低频模型判断当作高频表现保证。
