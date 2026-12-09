# 2026-11-01 基线与小激励数据分析

## 结论

9 次基线和 6 次辨识均已检查，原始 BIN 重新进行 CRC/序号校验并解码，数值行与原 CSV 完全一致。用户确认基线在进入平衡后开始，几乎没有外部扰动。未纳入旧 0013。
6 次辨识均到达 DONE，原因码为 0。小激励已按记录正确叠加，但这批 ±0.005 Nm、240 ms 脉冲还未给出稳定可重复的车身响应。暂不据此发布 J、h、闭环极点或“最优增益”。
这是数据审计、基线比较及脉冲可辨识性初筛；没有把低信噪比数据强行拟合成物理参数，也没有进行完整的系统辨识模型选择。

## 数据质量

|记录|丢失样本/提交样本|CRC错误|最大相邻样本间隔 ms|元数据完整|
|---|---:|---:|---:|---|
|run_001|26/30003 (0.087%)|17|6|True|
|run_002|49/30003 (0.163%)|31|6|False|
|run_003|44/30003 (0.147%)|22|8|True|
|run_004|29/30002 (0.097%)|15|8|True|
|run_005|19/30003 (0.063%)|11|6|True|
|run_006|26/30002 (0.087%)|13|6|True|
|run_007|19/30003 (0.063%)|12|6|True|
|run_008|19/30002 (0.063%)|11|6|True|
|run_009|22/30003 (0.073%)|12|8|True|
|profile_001-2|47/40312 (0.117%)|30|6|True|
|profile_001-3|22/33107 (0.066%)|15|6|True|
|profile_001|56/36640 (0.153%)|29|10|True|
|profile_002-2|39/34523 (0.113%)|23|8|True|
|profile_002-3|46/39860 (0.115%)|24|8|True|
|profile_002|57/45434 (0.125%)|29|8|True|

全部有正常 END；板端 dropped、overruns、uart_errors、tx_aborts 均为 0。全部 complete_without_loss=false。损坏发生在端到端传输/接收链路，现有统计不能定位到无线、线缆、USB 或电脑中的具体环节。
基线 run_002 丢失了 debug_stream_v1 元数据；BEGIN、tuning 和列名仍在，允许在明确披露缺头的条件下做数值描述，本报告没有补写原始文件。
有效片段可继续使用，不能把所有数据一律作废；也不能删除缺样后把剩余点当成严格 500 Hz 连续序列。拟合须按 tick/ms 时间轴或按无缺样片段进行。

## 基线参数与表现

下表为每组三次运行各自去均值标准差的中位数。角度是 IMU roll，不等于已经标定的真实车身倾角。
|组|文件|rate P|roll P|speed P|roll 标准差 °|角速度标准差 °/s|轮速标准差 rpm|力矩指令标准差 Nm|
|---|---|---:|---:|---:|---:|---:|---:|---:|
|A|run_001, run_002, run_003|8|13.00|0.00005|0.0403|0.2259|54.6|0.0755|
|B|run_004, run_005, run_006|8|13.00|0.00003|0.0339|0.1946|70.5|0.0656|
|C|run_007, run_008, run_009|9|11.56|0.00005|0.0405|0.2114|84.8|0.0733|

B 相对 A 的三项中位数：roll 标准差约低 16%，角速度约低 14%，力矩指令约低 13%；轮速标准差约高 29%。这些是本批描述统计，不是随机配对实验得出的因果收益。只有三次独立运行，不应把每个 2 ms 样本当成独立重复来计算极小的 p 值。
C 未表现出明确优势。B 值得作为后续候选，但不能称为局部或全局最优。特别是 run_005 平均轮速约 898 rpm、最大约 1070 rpm，说明降低 speed P 的同时必须关注轮速储备。不同初始平衡点导致的平均轮速差异不能归因于参数本身。
逐次均值和标准差见 summary.json。谱密度、稳定裕度、物理参数尚未由本次初筛确定。

![基线比较](baseline.png)

## 小激励执行与响应

全部辨识使用 C 参数：rate P=9，roll P≈11.56，speed P≈0.00005，I/D=0。profile 1 是先正后负，profile 2 是先负后正；每个文件都包含两个脉冲，不能只按文件名给整个运行乘一个符号。
每次辨识的基线为 10 s，第一次脉冲从 ident_tick=5000 开始，第二次从 15120 开始。单脉冲 240 ms，含 20 ms 上升、200 ms 平台和 20 ms 下降；两脉冲之间及最后各恢复 20 s，总实验约 50.48 s。
12 段脉冲中 11 段完整；profile_002 第一个脉冲丢 1 点。记录中 requested_nm=applied_nm；BALANCE 段 torque_cmd_nm=base_nm+applied_nm，最大残差约 6e-9 Nm。证明软件注入和记录一致，不等于电机物理输出力矩已验证。
applied_nm 是限幅检查后的附加力矩指令，不是测得的轴力矩。实际轴力矩还受电流跟踪、力矩常数、延迟等影响。
5 mNm 按现用 0.032 Nm/A 对应约 0.156 A 附加电流指令。辨识内部基线力矩指令标准差约 0.039–0.092 Nm；脉冲幅值比这个背景小约 8–18 倍。该比值只是信噪比警示，不能单独证明不可辨识。
下面再检验实际重复性：每个脉冲减去前 1 s 均值，按该脉冲正负方向对齐，取后 0–0.5 s 均值；先在每次运行内平均两个脉冲，再用六次运行给出探索性 t 区间。未插值；区间依赖运行独立和近似分布假设，并非全时间响应的同时置信带。
|量|符号对齐后的平均变化|探索性约95%区间|
|---|---:|---:|
|roll / °|-0.00816|[-0.04429, 0.02797]|
|角速度 / °/s|-0.01353|[-0.06603, 0.03897]|
|轮速 / rpm|-0.29200|[-11.94123, 11.35724]|

三个区间均跨零，各次响应正负不一致。这个窗口检验无法排除某些频率存在可测响应，但不足以支持当前直接进行可信的车身参数估计。曲线中较晚的峰值也不能直接认定为系统脉冲响应。

![正负对齐的脉冲响应](pulse_response.png)

## 对前述理论与操作建议的修正

1. 减去每次平均 roll 仅消除常量偏置，不能消除缓慢漂移、IMU 旋转/比例误差，或轮胎/车头姿态改变的动力学。基线角度目前用于保护与分析参考，并不会自动标定物理零点或改写控制器 upright。
2. 独立激励 v=applied_nm 用于辨识闭环“激励→状态”响应；被控对象的输入应区分总力矩指令 u=torque_cmd_nm 和实际电机力矩。闭环中直接回归 u 与状态容易受反馈相关噪声影响。后续可使用已知独立激励作工具变量，或进行周期平均、闭环预测误差拟合。频域比值 S_yv/S_uv 可用于估计总指令到输出的对象响应，但要验证输入相关性、相干性、线性与噪声假设；若用总指令作为输入，模型包含执行器。
3. 即使取得有效系数，也不一定能唯一分离 h、车身惯量、IMU 比例与 Kt。质量 15.8 kg、g=9.7949 已知；h 未知，不代入 0.4 m。当前 0.008352841 kg·m² 只是飞轮，转子与连接件未计入。
4. 现有多正弦档位的 5/10 mNm 是保守峰值上界，不是每个频点的幅值，更不是 RMS。10 个正弦按 1/10.01 缩放，稳态总 RMS 理论约 1.12/2.23 mNm，因此不能指望直接换 profile 5 就有更大的响应。

## 下一步操作

先保持 C 参数继续辨识，便于与这六次记录比较；这不表示 C 最优。普通基线已足够进行本轮描述分析，无需把相同九次全部重做。
先用当前链路做 20–30 s 普通 bin 采集检查。目前源码 APP_DEBUG_UART 已为 1，即工程定义的有线 DAPLink 通道，但记录不能证明当时烧录的版本和实际链路。若本批已经走有线，优先检查或对比 USB 线、USB 端口、串口桥及接收链路，不要把缺帧先归因于无线。若本批仍走无线，再比较有线。主机与板端波特率须匹配；只有台架核实后才能定位环节。不要为掩盖缺帧而把辨识采样率降到不支持的 250 Hz。
链路确认后先做一次 profile 3（±0.01 Nm），检查保护是否触发、响应是否比背景清楚，再决定 profile 4 及重复。沿用 C 参数、相同安装/胎压/车头姿态，启动辨识时轮速绝对值须低于 500 rpm，试验中 800 rpm 保护保持不变。保证防倒装置不在正常平衡时施加接触力。
```powershell
python tools/record_identification.py COM12 experiments/2026-11-1_identification_next/raw/profile_003.csv --profile 3
```
COM12 换实际端口。STOP 下启动脚本，用原方式进入平衡，稳定后按 Enter；先观察本次完成状态再增加次数。若 10 mNm 仍被背景淹没，下一版应设计更长的独立重复激励/重新分配多正弦各频点能量和稳态平均周期，而不是继续大量复制 5 mNm 短脉冲，或立即大幅加力矩。
对参数优劣的下一轮实验，应另做 A/B/C 交错顺序、相近轮速与基线条件的重复比较，评估 roll/rate、控制量、轮速储备和扰动恢复；不应在同一辨识文件内修改增益。

## 文件与复现

本目录 summary.json 保存逐次统计、END 计数、脉冲样本数量和响应统计；analyze_session.py 可复算。原始 CSV/BIN/quality.json 未改写；未改固件或控制参数。
```powershell
python experiments/2026-11-1_identification/analysis/analyze_session.py
```

原始来源：
- [experiments\2026-11-1_balance_baseline\raw\run_001.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_001.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_002.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_002.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_003.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_003.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_004.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_004.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_005.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_005.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_006.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_006.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_007.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_007.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_008.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_008.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_balance_baseline\raw\run_009.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_balance_baseline/raw/run_009.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_001-2.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_001-2.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_001-3.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_001-3.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_001.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_001.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_002-2.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_002-2.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_002-3.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_002-3.csv)，以及同名 .bin（原始重解码校验）。
- [experiments\2026-11-1_identification\raw\profile_002.csv](D:/shaoy/Desktop/NuistDynamics/NuistDynamics/experiments/2026-11-1_identification/raw/profile_002.csv)，以及同名 .bin（原始重解码校验）。
