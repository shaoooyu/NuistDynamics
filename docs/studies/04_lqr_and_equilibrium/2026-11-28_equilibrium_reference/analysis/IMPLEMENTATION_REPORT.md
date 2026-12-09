# 平衡位置估计参考：实现验证

日期：2026-11-28。操作和完整配置说明见 [EQUILIBRIUM_REFERENCE.md](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/User/EQUILIBRIUM_REFERENCE.md)。

本轮完成了固件、配置持久化、屏幕参数、电脑端调参、连续二进制采集与解码。没有烧录或执行设备操作。

## 控制行为

off保持原方案；shadow计算独立候选且不影响原输出；on替代现有慢参考生成，共用一个实际参考出口。估计器使用角动量方程，输出有效平衡位置。保留LQR172、姿态observer和原门控，增加有界轮速残差积分、总参考抗饱和、变化速度限制。ON不叠加旧动量增益协调，动量余量监测仍可用。

本版只按静止工况设计；行进参考源被选择时，新参考应用冻结并标记SOURCE。参数切换仅STOP事务允许。旧配置迁移保留原参数并补新模式OFF。

## 实际C内核闭环验证

`verify_kernel.py`编译并调用真实`User/app_balance.c`，没有另写一套Python控制器。机械对象采用此前模型的精确ZOH离散形式，含两路等效滞后；滤波、LQR记忆、限幅和参考门控由实际C代码执行。

场景：80秒；10～11秒加载、保持至31秒、31～32秒撤力。恢复判据与之前报告一致：轮速≤100 rpm、真实倾角≤0.05°、滤波角速度≤0.3°/s，直到结束至少维持5秒。数值为命令等效载荷，未标定成实机侧向力。

|中心模型场景|原参考峰值rpm|新参考峰值rpm|原恢复s|新恢复s|
|---|---:|---:|---:|---:|
|0.15名义Nm|693.90|323.85|25.462|5.950|
|0.25名义Nm|1184.23|573.03|26.964|7.102|

还检查最新模型中J/G的两端，以及宽模型集合中的最小G。共16场景均未达到3000rpm或15°模型停止条件。宽模型最小G、0.25场景，新参考峰值969rpm、恢复34.09秒，保持末段仍约867rpm；其车身倾角峰值由旧方案0.657°增加到0.756°。因此轮速改善不等于全部指标同时改善，不能把中心收益当成保证，也不能声称已实现任意持载下零轮速。

详细逐场景数值、模型和源文件SHA256见 `kernel_results.json`，中心轨迹见 `kernel_traces.npz`。仿真未执行完整IMU非线性observer、测量噪声、轮胎接触变化和FOC实机，因此只验证代码实现与设计预测的一致性。

## 验证入口

```powershell
python -X utf8 tests/run_equilibrium_tests.py
python -X utf8 experiments/2026-11-28_equilibrium_reference/analysis/verify_kernel.py
cmake --build --preset Debug
```

10个C套件/变体、76个Python测试通过。Release、Debug、balance-latency、balance-phase编译通过；保持用户当前预设，不借此切换相位同步配置。Release RAM使用126920字节（96.83%），Flash约191KB，未扩大主采样队列。

更广Python发现测试174项中173通过、1项缺少本地历史无线记录而跳过；旧全量C入口还受缺失`comm_policy.c`的历史测试夹具阻断，专用入口已覆盖本功能涉及的实际控制/存储/UI/采集路径。

下一步：先EQ_shadow_hold，后EQ_on_baseline，再EQ_on_hold。使用同一载荷程序，比较轮速峰值、持载末段斜率、门控原因及撤力恢复。无需重新测p21/p22。
