# 慢平衡参考

慢参考用于补偿长时间的飞轮平均转速漂移。它把低通后的绝对飞轮角速度积分成一个很慢的倾角参考修正量，手动 `reference.trim` 不会被改写，也不会写入 Flash 学习值。

## 工作模式

- `slow=off`：原控制器，输出和采集格式保持原行为。
- `slow=shadow`：计算并记录慢参考状态，但不把修正量接入实际控制；用于先看状态、冻结原因和是否触顶。
- `slow=on`：接入慢参考。非 OFF 模式要求 `lqr=on`，或 `dynamic=on`、速率滤波 `on` 且 `dynamic.w>0`。`equilibrium.mode=on` 时，由平衡位置观测器更新同一参考。 [平衡位置参考](../../control/EQUILIBRIUM_REFERENCE.md)

出厂默认是 `off`。每次停止、故障或重新应用参数都会清零慢参考状态；它不是永久零点标定。

## 默认参数

`ki=7.2828e-7`、飞轮低通 `0.1 Hz`、修正范围 `±0.1 deg`、修正斜率 `0.002 deg/s`、静止门限 `0.3 deg/s` 与 `0.25 deg`、静止保持 `2 s`。慢参考在有运动、辨识、任一控制级限幅或上一周期最终输出限幅时冻结，并把飞轮低通状态重置到当前值，避免把推车冲击积入慢状态。

## 采集与检查

完整控制采集按配置选择 schema 5～8，均为 164 字节。慢参考启用且 LQR、observer 均关闭时使用 schema 6。LQR 启用时使用 schema 8，可查看 `slow_applied_rad`、`slow_next_rad` 和 `slow_flags`。 [二进制协议](../../guides/DEBUG_BINARY.md)

PC 端命令均为停止态参数事务：

```text
param show
param begin
param set slow.mode shadow
param validate
param apply
```

建议先用 `shadow` 连续记录 120–180 s，确认 `slow_next_rad` 没有快速漂移、频繁触顶或长期处于冻结，再单独切换 `on` 做相同基线记录。慢参考只能改善长时间余量，不能替代抗扰控制，也不能从 shadow 记录直接推断车辆稳定性。
