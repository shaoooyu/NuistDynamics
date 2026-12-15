# 教学实验索引

[全书目录](README.md#contents) · [Python 运行说明](python/README.md) · [符号与记录](reference.md)

[第一章](01_一辆不会轻易倒下的自行车.md#s1-3)先读实车曲线，从第二章起共有 31 组实验。按章运行计算文件，或在文件中搜索列出的函数名。小节链接回到讲解，图号打开原图。**实验号和图号分别编排**，例如实验 4C 看图 4D。

从索引跳入长章节时，若插图加载后位置偏移，可用 GitHub 的文件目录按节号定位。

- 建模　[第二章](#lab2) · [第三章](#lab3)
- 反馈　[第四章](#lab4) · [第五章](#lab5) · [第六章](#lab6) · [第七章](#lab7)
- 实现　[第八章](#lab8) · [第九章](#lab9) · [第十章](#lab10)
- 评价　[第十一章](#lab11) · [第十二章](#lab12)

<a name="lab2"></a>

## 第二章　自行车为什么会倒

[ch02_fall.py](python/ch02_fall.py)

- **实验 2A　同一倾角的三种去向**　初速怎样决定返倒或穿越？倾角与发散分量何时各自翻倍？\
  [§2.4](02_自行车为什么会倒.md#s2-4)、[§2.5](02_自行车为什么会倒.md#s2-5) · `experiment_a`、`clocks` · [图 2B（a）](figures/ch02_futures.png)、[图 2B（b）](figures/ch02_turn.png)、[图 2B（c）](figures/ch02_clocks.png)

- **实验 2B　步长与模型误差**　步长减半，能消掉小角近似的误差吗？\
  [§2.6](02_自行车为什么会倒.md#s2-6)、[§2.7](02_自行车为什么会倒.md#s2-7) · `experiment_b` · [图 2C（a）](figures/ch02_euler.png)、[图 2C（b）](figures/ch02_errors.png)

<a name="lab3"></a>

## 第三章　用一只飞轮扶住自行车

[ch03_wheel.py](python/ch03_wheel.py)　先按 [§3.6](03_用一只飞轮扶住自行车.md#s3-6) 从空文件写起，再用下面的函数对照。

- **实验 3A　一段恒矩**　同一段力矩怎样同时改变车身和飞轮的角动量？\
  [§3.6](03_用一只飞轮扶住自行车.md#s3-6) · `pulse`、`midpoint` · [图 3C（a）](figures/ch03_motion.png)、[图 3C（b）](figures/ch03_exchange.png)

- **实验 3B　从 2700 rpm 开始**　轮速先触限，还是先消掉发散分量？\
  [§3.7](03_用一只飞轮扶住自行车.md#s3-7) · `high_speed`、`limit_time` · [图 3D](figures/ch03_reserve.png)

- **实验 3C　撤矩前后各移 10 ms**　提前和推迟收手，车分别倒向哪边？\
  [§3.8](03_用一只飞轮扶住自行车.md#s3-8) · `release_time`、`pulse` · [图 3E](figures/ch03_timing.png)

<a name="lab4"></a>

## 第四章　让自行车第一次站稳

[ch04_feedback.py](python/ch04_feedback.py)

- **实验 4A　比例与阻尼**　加大比例增益能止住振荡吗？角速度反馈改变了什么？\
  [§4.2](04_让自行车第一次站稳.md#s4-2)、[§4.3](04_让自行车第一次站稳.md#s4-3) · `run` · [图 4A（a）](figures/ch04_proportion.png)、[图 4A（b）](figures/ch04_damping.png)

- **实验 4B　回正后的余速**　车身停下时飞轮为何还在转？加入轮速反馈后呢？\
  [§4.4](04_让自行车第一次站稳.md#s4-4)、[§4.6](04_让自行车第一次站稳.md#s4-6) · `run`、`hold`、`cascade` · [图 4B（a）](figures/ch04_impulse.png)、[图 4B（b）](figures/ch04_return.png)

- **实验 4C　积分与限幅**　误差反向后，输出为什么还会顶在上限？\
  [§4.5](04_让自行车第一次站稳.md#s4-5) · `accumulation` · [图 4D](figures/ch04_integral.png)

<a name="lab5"></a>

## 第五章　从几个物理量到状态空间

[ch05_state.py](python/ch05_state.py)

- **实验 5A　一拍和多拍的作用**　恒矩直算与矩阵递推是否吻合？去掉重力还可控吗？\
  [§5.6](05_从几个物理量到状态空间.md#s5-6)、[§5.7](05_从几个物理量到状态空间.md#s5-7) · `reach`、`direct`、`constant` · [图 5C（a）](figures/ch05_hold.png)

- **实验 5B　采样闭环的极点**　单拍倍率只比 1 大一点，30 s 后看得出来吗？\
  [§5.8](05_从几个物理量到状态空间.md#s5-8) · `closed`、`trajectory`、`residual` · [图 5C（b）](figures/ch05_poles.png)

<a name="lab6"></a>

## 第六章　怎样设计一个更好的控制器

[ch06_lqr.py](python/ch06_lqr.py)

- **实验 6A　标量最优控制**　终点也计费，第一步应走多远？\
  [§6.2](06_怎样设计一个更好的控制器.md#s6-2)、[§6.3](06_怎样设计一个更好的控制器.md#s6-3)、[§6.4](06_怎样设计一个更好的控制器.md#s6-4) · `scalar`、`experiment_a` · [图 6A](figures/ch06_parabola.png)、[图 6B](figures/ch06_directions.png)

- **实验 6B　自行车的权重选择**　改变用力代价或启用限幅后，车身与轮速怎样恢复？\
  [§6.8](06_怎样设计一个更好的控制器.md#s6-8)、[§6.9](06_怎样设计一个更好的控制器.md#s6-9) · `backward`、`steady`、`simulate`、`score` · [图 6D（a）](figures/ch06_horizon.png)、[图 6D（b）](figures/ch06_weights.png)、[图 6D（c）](figures/ch06_limit.png)

<a name="lab7"></a>

## 第七章　让控制器记住上一拍

[ch07_increment.py](python/ch07_increment.py)

- **实验 7A　标准 LQR 与 172**　同从半度松手，谁会削顶？谁留下更高的轮速峰值？\
  [§7.5](07_让控制器记住上一拍.md#s7-5) · `augmented`、`simulate` · [图 7B（a）](figures/ch07_commands.png)、[图 7B（b）](figures/ch07_motion.png)

- **实验 7B　逐拍重新规划**　在桥接模型上先做几拍反馈，还能按时撤矩吗？\
  [§7.6](07_让控制器记住上一拍.md#s7-6) · `bridge`、`required`、`crossing` · [图 7C（a）](figures/ch07_plans.png)、[图 7C（b）](figures/ch07_crossing.png)

- **实验 7C　换模型后重新设计**　沿用 172 与按原权重重算，轨迹差多少？\
  [§7.5](07_让控制器记住上一拍.md#s7-5) · `coefficients`、`simulate` · [图 7B（c）](figures/ch07_transfer.png)

<a name="lab8"></a>

## 第八章　控制器看到的世界

[ch08_measure.py](python/ch08_measure.py)　8A 读取 [J2 片段](../public-data/README.md#j1-j2)。偏置、正弦输入与编码器计数另由程序构造。

- **实验 8A　估计角与偏置**　J2 的警告何时可见？给模型一个小偏置会怎样？\
  [§8.1](08_控制器看到的世界.md#s8-1)、[§8.2](08_控制器看到的世界.md#s8-2)、[§8.3](08_控制器看到的世界.md#s8-3) · `read_j2`、`warning_window`、`drift` · [图 8A（a）](figures/ch08_j2.png)、[图 8A（b）](figures/ch08_axes.png)、[图 8A（c）](figures/ch08_timers.png)、[图 8A（d）](figures/ch08_drift.png)

- **实验 8B　低通的幅值和延迟**　8 Hz 正弦与相邻频率构成的包络各晚多少？\
  [§8.4](08_控制器看到的世界.md#s8-4)、[§8.5](08_控制器看到的世界.md#s8-5) · `lowpass`、`waves`、`response`、`group` · [图 8B（a）](figures/ch08_step.png)、[图 8B（b）](figures/ch08_waves.png)、[图 8B（c）](figures/ch08_peak.png)、[图 8B（d）](figures/ch08_response.png)

- **实验 8C　编码器与锁相环**　连续几拍没有新计数，怎样得到可用的轮速？\
  [§8.6](08_控制器看到的世界.md#s8-6)、[§8.7](08_控制器看到的世界.md#s8-7) · `encoder`、`pll`、`mismatch` · [图 8C（a）](figures/ch08_counts.png)、[图 8C（b）](figures/ch08_tracking.png)、[图 8C（c）](figures/ch08_timing.png)

<a name="lab9"></a>

## 第九章　从一行控制代码到真实力矩

[ch09_delivery.py](python/ch09_delivery.py)　9B1 至 9B3 是同一组电流实验的三个部分。通信处理耗时和绕组参数采用正文给出的计算条件。

- **实验 9A　一条请求的时刻表**　怎样把力矩编码为电流？返回的数据最早哪一拍能用？\
  [§9.1](09_从一行控制代码到真实力矩.md#s9-1)、[§9.2](09_从一行控制代码到真实力矩.md#s9-2)、[§9.3](09_从一行控制代码到真实力矩.md#s9-3)、[§9.5](09_从一行控制代码到真实力矩.md#s9-5) · `encode`、`events`、`publish` · [图 9A（a）](figures/ch09_path.png)、[图 9A（b）](figures/ch09_exchange.png)、[图 9A（c）](figures/ch09_clocks.png)

- **实验 9B　绕组、电流环与电压余量**　通电后电流如何建立？转速升高后电压还够吗？\
  [§9.4](09_从一行控制代码到真实力矩.md#s9-4)、[§9.5](09_从一行控制代码到真实力矩.md#s9-5)、[§9.6](09_从一行控制代码到真实力矩.md#s9-6) · `rl`、`step`、`voltage` · [图 9B（a）](figures/ch09_field.png)、[图 9B（a）续](figures/ch09_projection.png)、[图 9B（b）](figures/ch09_loop.png)、[图 9B（c）](figures/ch09_rl.png)、[图 9B（d）](figures/ch09_step.png)、[图 9B（e）](figures/ch09_pwm.png)、[图 9B（f）](figures/ch09_margin.png)

- **实验 9C　七种撤矩条件**　晚到、少交付和量化怎样改变撤矩时的发散分量？\
  [§9.7](09_从一行控制代码到真实力矩.md#s9-7) · `prefix`、`plans`、`trajectory` · [图 9C（a）](figures/ch09_switch.png)、[图 9C（b）](figures/ch09_release.png)

<a name="lab10"></a>

## 第十章　重物还挂着，飞轮为什么慢了下来

[ch10_load.py](python/ch10_load.py)　三组都用历史 J1 反馈做模型计算。实测图 10F（a）用 [RF2](../public-data/README.md#load)，图 10F（b）用 [J1](../public-data/README.md#j1-j2)。

- **实验 10A　三次模拟挂撤载**　从固定参考换到慢参考，再加快补偿，轮速和命令峰值怎样变？\
  [§10.8](10_重物还挂着，飞轮为什么慢了下来.md#s10-8) · `simulate` · [图 10D](figures/ch10_compare.png)

- **实验 10B　角动量交换**　飞轮已经减速，整车角动量还能增加吗？\
  [§10.8](10_重物还挂着，飞轮为什么慢了下来.md#s10-8) · `exchange`、`impulse` · [图 10E](figures/ch10_exchange.png)

- **实验 10C　只改一次参考**　完整步长超出余量时，哪些状态能留下来？\
  [§10.7](10_重物还挂着，飞轮为什么慢了下来.md#s10-7) · `guard_case` · [图 10C](figures/ch10_guard.png)

<a name="lab11"></a>

## 第十一章　站稳以后，还要考虑什么

[ch11_robustness.py](python/ch11_robustness.py)　11A 用程序合成的正弦做反推。[§11.5](11_站稳以后，还要考虑什么.md#s11-5) 另列历史实测窗口，供比较。

- **实验 11A　从两个频点反推参数**　两点都贴近原值，为什么截距仍可能偏得很远？\
  [§11.3](11_站稳以后，还要考虑什么.md#s11-3)、[§11.4](11_站稳以后，还要考虑什么.md#s11-4)、[§11.5](11_站稳以后，还要考虑什么.md#s11-5) · `synthetic`、`identify` · [图 11B](figures/ch11_fit.png)

- **实验 11B　两条等待队列**　分别推迟读数和命令，在哪两个相邻格点间失稳？\
  [§11.6](11_站稳以后，还要考虑什么.md#s11-6) · `scan`、`modal_trace` · [图 11C（a）](figures/ch11_scan.png)、[图 11C（b）](figures/ch11_modes.png)

- **实验 11C　最后一次重新规划**　16 ms 和 18 ms 作决定，为什么会有不同结论？\
  [§11.7](11_站稳以后，还要考虑什么.md#s11-7) · `high_speed`、`run_track`、`replan`、`events` · [图 11D（a）](figures/ch11_release.png)、[图 11D（b）](figures/ch11_timing.png)

<a name="lab12"></a>

## 第十二章　让真实的自行车回答问题

[ch12_records.py](python/ch12_records.py)　实验 12A 至 12C 对照[挂撤载主记录和辅助帧](../public-data/README.md#load)，实验 12D 使用[短推片段](../public-data/README.md#push)。按正文顺序先做 12C 的命令读回，再用 12B 的计时方法完成 12C 的模型比较。

- **实验 12A　从文件重找峰值**　RF2、D50a 和 D50b 各从哪一拍开始响应？\
  [§12.2](12_让真实的自行车回答问题.md#s12-2)、[§12.3](12_让真实的自行车回答问题.md#s12-3) · `origins`、`event_row` · [图 12A（a）](figures/ch12_cycle.png)、[图 12A（b）](figures/ch12_align.png)

- **实验 12B　回落与联合恢复**　三场撤载按原始或滤后速率计时，排序会变吗？\
  [§12.5](12_让真实的自行车回答问题.md#s12-5)、[§12.6](12_让真实的自行车回答问题.md#s12-6) · `decay`、`release`、`joint`、`grid` · [图 12C（a）](figures/ch12_fading.png)、[图 12C（b）](figures/ch12_reversal.png)

- **实验 12C　命令记忆与模型对照**　D50a 缺拍时能读回哪条命令？模型与实测恢复用时相同，机理就相同吗？\
  [§12.4](12_让真实的自行车回答问题.md#s12-4)、[§12.7](12_让真实的自行车回答问题.md#s12-7) · `memory`、`plateaus`、`model` · [图 12B](figures/ch12_command.png)、[图 12C（c）](figures/ch12_simulation.png)、[图 12C（d）](figures/ch12_residual.png)

- **实验 12D　两组短推的配对**　Dynamic 与 172 的短推怎样配对？两种最优配对的结论相同吗？\
  [§12.8](12_让真实的自行车回答问题.md#s12-8) · `push_rows`、`matching` · [图 12D（a）](figures/ch12_pairing.png)、[图 12D（b）](figures/ch12_price.png)

[返回全书目录](README.md#contents) · [查阅实验数据](../public-data/README.md)
