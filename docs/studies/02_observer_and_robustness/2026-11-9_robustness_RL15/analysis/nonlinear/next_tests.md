# 下一轮：两个模型筛选候选

测试顺序M1→M2。无需烧录，使用现有电脑调参/采集工具。各轮先按原方式停车、关闭上一采集并等它排空，再运行对应命令；脚本会改参、读回核对并记录到独立输出目录。命令尚未执行。

## M1：K112、Rlow16

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-9_model_candidates record --name M1_K112_RL16_slow_on_impact --seconds 420 --set K=112 W=0.0036414 Rhigh=8 Rlow=16 fc=2.5 lp=8 mode=on slow=on observer=on
```

## M2：K112、Rlow18

M1正常完成后再做M2；若M1出现新的持续振动或不能保持平衡，结束升级并恢复基线。

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-9_model_candidates record --name M2_K112_RL18_slow_on_impact --seconds 420 --set K=112 W=0.0036414 Rhigh=8 Rlow=18 fc=2.5 lp=8 mode=on slow=on observer=on
```

每组进入自主平衡后静止约90 s，随后同一点左→右交替6次短推、间隔约20 s、推后立即离手。沿用之前六次正常短推的力度范围。最后静止至少60 s，观察慢尾段和轮速回收，再按q收尾；q只结束采集，停车仍按原方式进行。420 s从采集器启动算起，包含等待启动的时间。

完整保存CSV、BIN、config、quality、run文件。记录任何误碰/扶回属于第几次，不用为了凑齐次数额外长推。两组试验不是等力测试，后续按实测初始状态和饱和状态比较。

## 恢复原工作参数

停车后执行；这是当前已验证的基线，不是新候选：

```powershell
python tools/bike.py --port COM11 set K=106 W=0.0036414 Rhigh=8 Rlow=15 fc=2.5 lp=8 mode=on slow=on observer=on
```

若只打算测一组，先做M1。不要求先重测Rlow14或补一组基线。候选不更改trim、力矩上限、慢参考Ki和observer内部参数。
