# observer 未烧录时的下一阶段操作卡

## 目标

在保持原始 CH040 roll、动态结构、LP8、Rhigh/Rlow、慢参考状态和激励流程不变的前提下，先验证 K/W 候选。此次不修改固件，不启用 observer，不增加 profile22 激励幅度。

## 第一阶段：建立无 observer 的统一基线

推荐将慢参考设为 `shadow`，这样可以记录慢参考状态但不让它改变实际控制；如果当前测试流程不方便使用 shadow，则统一设为 `off`。两组必须使用同一种状态。

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_kw_scan record `
  --name K100_W36414_slow_shadow_impact --seconds 240 `
  --set K=100 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=shadow
```

程序会在 `experiments/2026-11-6_kw_scan/` 下自动保存同名前缀的 `.csv`、`.bin`、`.quality.json`、`.config.json` 和 `.run.json`。

记录一组：

- 先让车辆自主平衡并观察约 30 s；
- 记录总时长 180 s；
- 前 30 s 不推；
- 约 50、70、90、110、130、150 s 推 6 次；
- 左右交替，同一车身上部位置，短推后立即离手；
- 每次等到连续约 3 s 平稳再进行下一次；
- 记录推击前轮速、推击前 roll、首次角速度峰值、推击方向和是否有高频声音。

如果你已经有同一 `slow` 状态下质量合格的 K100 记录，可以直接使用它；但本轮仍建议补一组，因为需要和 K106 同日配对。

## 第二阶段：先测 K106/W 原值

停车后只改 K：

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_kw_scan record `
  --name K106_W36414_slow_shadow_impact --seconds 240 `
  --set K=106 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=shadow
```

按与基线完全相同的流程，再记录一组 180 s + 6 次短推。不要同时改 Rlow、fc、W、trim 或激励。

完成后恢复基线：

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_kw_scan set `
  K=100 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=shadow
```

如果 K106 出现持续高频振动、连续 2 s 以上明显发散、频繁力矩限幅或保护退出，立即停止该组，保留文件，不继续提高 K。

## 第三阶段：只有 K106 安全且结果有意义时，再测 W 折中点

```powershell
python tools/bike.py --port COM11 --out experiments/2026-11-6_kw_scan record `
  --name K106_W4200_slow_shadow_impact --seconds 240 `
  --set K=106 W=0.0042 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on slow=shadow
```

同样做 180 s + 6 次短推，然后恢复 K100/W0.0036414。不要先测 W=0.0030；模型预测它的轮速峰值增加约 13%～18%，而当前还没有主动动量管理。

## 每组必须保存的量

- 无推 20～30 Hz 角速度 RMS；
- 无推 20～200 Hz 角速度、电流和命令 RMS；
- 六次短推的首次 roll 峰值、反向峰值、回摆比、恢复时间；
- 首次角速度峰值；
- 飞轮速度偏移和最大绝对轮速；
- 力矩/电流峰值、限幅时间和保护事件；
- 推击前 2 s 的平均 roll、角速度和轮速。

力度不一致时，不能直接按事件编号比较。优先按首次角速度峰值分箱，例如 0～1.5、1.5～2.2、2.2～3.0、>3.0 °/s；比较相近首次峰值下的回摆比和恢复时间。

## 判定门槛

K106 暂时保留的条件：

- 相近首次角速度峰值下，回摆比中位数下降至少 5%；
- 恢复时间中位数不增加超过 10%；
- 无推 20～30 Hz RMS 不增加超过 10%；
- 最大绝对轮速不超过基线约 5%；
- 没有新增高频振荡或保护退出。

K106/W0.0042 暂时保留的条件：

- 最大绝对轮速或轮速偏移相对 K106/W原值下降至少 5%；
- 回摆比不恶化超过 10%；
- 无推高频指标不增加超过 10%；
- 恢复时间不恶化超过 10%。

这些是工程筛选门槛，不是统计置信区间。六次手推不足以证明全局最优。

## 暂时不要做的事

- 不烧录或接入 observer；
- 不同时修改 K、W、Rlow、fc；
- 不继续增大 profile22 激励；
- 不先扫 K112；
- 不以绝对 roll 零点判断优劣；
- 不用单次短推的绝对峰值宣布参数最优。

## observer 何时重新加入

完成 K106 对照后再回到 observer。届时保持 K100/W原值，先做 shadow，再做 on；observer 两组完成后，重新评价 K106 和 K106/W0.0042。这样可以把“控制参数收益”和“测量链改善”分开。
