# 慢参考 On/Shadow 基线与抗扰记录 — 2026-11-06

## 新增记录核对

新增文件：`20261106_202724_196403_K100_slow_shadow_impact_51f146.csv`。

用户确认：这次没有做扰动，只进行了 180 s 自主平衡。因此文件名中的 `impact` 不代表测试内容。

- 文件头确认 `slow.mode=1`，即 Shadow；实际控制不接入慢参考修正量。
- `dynamic.mode=2`、速率滤波开启，其他 K/W/R 参数与 On 记录一致。
- 理论 90001 个样本，收到 89910 个，丢失 91 个，约 0.101%。
- MCU dropped=0、overrun=0、UART error=0，BIN/CSV 可回放，记录正常结束。

## 与已有记录的工作点比较

| 记录 | 模式 | 平均飞轮转速 | 飞轮标准差 | 慢修正范围 | LP8 角速度峰值范围 |
|---|---|---:|---:|---:|---:|
| On impact 1 | On | 161 rpm | 229 rpm | −0.067°…0° | 1.26…3.11°/s |
| On impact 2 | On | 147 rpm | 153 rpm | −0.072°…0° | 0.33…0.56°/s |
| Shadow 无扰动基线 | Shadow | 764 rpm | 120 rpm | 0° | 仅为自主平衡波动 |

Shadow 基线的飞轮平均转速约为 On 抗扰记录的 4.7～5.2 倍，但它没有外部推击；因此这里的差异只能说明三次记录的工作点不同。

因此，当前数据支持的结论是：

1. Shadow 模式已经完成有效的 180 s 无扰动采集，慢参考确实没有进入实际控制输出。
2. Shadow 基线没有抗扰事件，不能用于计算 Shadow 的恢复时间、回摆比或抗冲击能力。
3. 现有 On 抗扰记录与该 Shadow 基线的工作点不同，不能直接形成 On/Shadow 抗扰因果比较。
4. 仍需另做一组真正的 Shadow 六次短推，且尽量使两组推击前的飞轮转速和 roll 基线相近。

## 下一步：做一轮真正的配对试验

下一轮不要同时改变慢参考、K、Rlow 或 W。建议按以下方式做：

1. 先做 `slow=shadow`，记录 180 s，并在同一记录中完成六次短推。
2. 记录结束后切换 `slow=on`，重新等待车辆进入相近初始状态，再做六次短推。
3. 如果飞轮初始转速相差超过 100 rpm，放弃这对，重新做；目标是两组每次推击前的飞轮转速和 roll 基线尽量接近。
4. 六次推击固定在约 30、50、70、90、110、130 s，左右交替、同一位置、推后立即离手。
5. 尽量把每次推击做成相近的首次 LP8 角速度峰值；分析时按首次峰值分箱，而不是直接按事件编号比较。

推荐命令：

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_slow_reference record `
  --name K100_shadow_pair --seconds 180 `
  --set K=100 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=shadow
```

然后用完全相同的参数，只改 `slow=on`：

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_slow_reference record `
  --name K100_on_pair --seconds 180 `
  --set K=100 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=on
```

两组完成前不要开始扫 `slow.ki`。只有在匹配的 On/Shadow 抗扰对照完成后，才有必要比较当前 `7.2828e-7` 与更快候选值。
