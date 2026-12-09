# 快速平衡参数首轮试验：A → S1 → S2

**实测后更新（2026-11-02）：实际顺序为A→S1→S3→S2。S2/S3因基础指令超过0.8 N·m取消辨识，S1也出现明显高频振荡。下面保留原试验计划作为历史记录，不再按此递增试验；恢复A，停止S1/S2/S3继续扩展。见[实测报告](analysis/report.md)。**

本轮改变快速平衡参数，使用现有profile 11作为统一输入；慢参考和新增动量管理留待下一阶段。依据见[模型扫描报告](../../docs/research/control_sweep_20261102/report.md)。现有支持11/12的固件即可，无需为本轮重新烧录。

## 参数与文件

|顺序|文件|角速度P|角度P|速度P|
|---|---|---:|---:|---:|
|1|gain_A0_p11.csv|9|11.560|0.000050|
|2|gain_S1_p11.csv|10|10.404|0.000050|
|3|gain_S2_p11.csv|11|9.458|0.000050|
|可选恢复核对|gain_Areturn_p11.csv|9|11.560|0.000050|

全部I/D为0，upright、限幅和保护沿用当前配置。S1/S2必须同时修改角速度P与角度P。文件名中的S1/S2是反馈参数标签，不是辨识profile编号；采集始终使用`--profile 11`。

若工况前后明显不同、或参数收益难判断，再补最后一条Areturn；首批先交前三组即可。S3留作下一轮，不在本轮自动递增执行。

## 每组操作

1. 使用原有方法停止平衡，确认STOP及输出关闭；在TUNE中填写该组参数。退出TUNE根页并看到`DEFAULT SAVED`才表示已应用，单项确认只是改草稿。
2. 不要覆盖已有存档；如需要快捷恢复A，可用自己确认空闲的存储槽保存A。存储槽编号与辨识profile 11无关。
3. 关闭占用串口的其它程序，在工程根目录运行下方对应命令，COM5换为实际端口。采集器自动建目录并拒绝覆盖同名原始文件。
4. 等`Recording ready`，按原方法启动平衡。松手稳定后继续无激励观察约30秒；这个阶段保持采集，可以检查新参数自身的运动。不要为了对零拨动车头。
5. 观察正常再按Enter。此后仍有10秒自动基线；完整profile约152秒。等待DONE后输入`q`回车，等文件保存。随后用原有车上停止方法停止平衡，再进入下一组。
6. 如果新参数明显更抖、轮速持续加速逼近限制、不能保持稳定或触发保护，停止该档试验并保留数据，不继续下一档。`a`回车只取消激励、`q`回车只停止采集，二者都不停止平衡。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_gain_scan/raw/gain_A0_p11.csv --profile 11 --seconds 360
```

完成A，停车改为S1，再运行：

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_gain_scan/raw/gain_S1_p11.csv --profile 11 --seconds 360
```

S1表现正常，停车改为S2，再运行：

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_gain_scan/raw/gain_S2_p11.csv --profile 11 --seconds 360
```

可选的恢复A记录：

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_gain_scan/raw/gain_Areturn_p11.csv --profile 11 --seconds 360
```

`--seconds 360`从采集过程开始计时，含按Enter前的等待。若准备超时，不要用同名文件重来；保留原文件并追加`_retry1`等后缀。

## 回馈与分析

保留每组同名CSV、BIN和quality.json。记录实际顺序、是否触碰车身/车头、是否有明显振动加重、是否正常DONE。最终按文件头参数核对分组，不能仅凭文件名，以免重复此前忘记恢复A的问题。

三组正常完成后可运行：

```powershell
python tools/analyze_identification.py experiments/2026-11-2_gain_scan/raw/gain_A0_p11.csv experiments/2026-11-2_gain_scan/raw/gain_S1_p11.csv experiments/2026-11-2_gain_scan/raw/gain_S2_p11.csv --output experiments/2026-11-2_gain_scan/analysis
```

该工具输出原有的频响与逐周期结果；整体低频运动、工况偏差和模型预测对照由后续复核补充。中途退出的记录也应保留，不能因为通用分析器未接受为完整辨识就删除。

测试完成后恢复A并确认保存，待这批数据分析后再决定长期使用哪组。候选参数用于受控试验，尚未证明比赛工况下优于A。
