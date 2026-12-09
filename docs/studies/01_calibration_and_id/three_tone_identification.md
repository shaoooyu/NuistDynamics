# 三频增强辨识操作说明（2026-11-02）

本次增加独立 profile 11/12，把激励集中到 0.55、0.7、3 Hz。相对于 9/10，这三个频点的单频指令峰值由约 0.003 Nm 提高至 0.006 Nm；实际合成指令峰值约 0.01786/0.01775 Nm，保持与之前相近的峰值量级。这里的 Nm 是力矩指令单位，不代表已标定的实际输出力矩。

0.55、0.7 Hz 用于进一步检查此前主要响应及参数比较的不确定性；3 Hz 用于补充较高频响应。三频只能改善这些频点的观测，不足以单独识别完整宽频模型。11/12 采用不同相位，用于检查结果是否依赖某次波形与自然扰动的叠加。保留所有原有保护、人工启动和终止功能；没有修改平衡参数、IMU 设置或电机控制算法。

## 上板与采集

1. 烧录新编译的 `build/Debug/NuistDynamics.hex`。目前仅完成编译，没有自动烧录。保持 `User/config.h` 的 `APP_IDENTIFICATION_ENABLE=1`；置 0 编译则禁用辨识。同步使用本目录最新版 `tools/record_identification.py` 和 `tools/debug_binary.py`。
2. 本轮建议固定为此前 A 参数：角速度 P=9、角度 P=11.56、速度 P=0.00005，所有 I/D=0。这是统一比较基准，并非已证明的最优参数；实际参数以采集头为准。
3. 车辆处于 STOP、串口没有被其它工具占用时，在工程根目录运行下面命令，替换实际 COM 口。脚本会配置档位并开始二进制记录。

```powershell
python tools/record_identification.py COM5 experiments/2026-11-2_three_tone/raw/profile_011.csv --profile 11 --seconds 360
```

4. 等待 `Recording ready`，再按原有方法启动平衡，松手并等待稳定后按 Enter 启动辨识。Recording ready 仅表示采集就绪，不代表车辆已满足启动条件。启动要求包括自主平衡、反馈新鲜及轮速绝对值低于 500 rpm；原有运行保护阈值没有放宽。
5. Enter 后保持记录至少 152 s，等到辨识 DONE，输入 `q` 后回车正常结束采集并等待文件保存。`a` 后回车仅取消激励；`q` 后回车结束采集；两者都不停止平衡。`--seconds 360` 是整个采集过程的时间上限，包含按 Enter 前的等待。
6. 11 正常完成后，按原有方法停止平衡，另开 12：输出换成 `profile_012.csv`，参数换成 `--profile 12`。不要在同一次采集中切换参数或档位。同名文件禁止覆盖。

## 时序与分析

| Enter 后时间 | 用途 |
| --- | --- |
| 0–10 s | 基线 |
| 10–30 s | 第一周期，包含渐入，舍弃其稳态估计 |
| 30–130 s | 5 个完整的 20 s 周期，逐周期估计 |
| 130–132 s | 渐出 |
| 132–152 s | 恢复 |

保留同名 CSV、BIN 和 quality.json，一起分析：

```powershell
python tools/analyze_identification.py experiments/2026-11-2_three_tone/raw/profile_011.csv experiments/2026-11-2_three_tone/raw/profile_012.csv --output experiments/2026-11-2_three_tone/analysis
```

仅完成 11 时也可只传一个 CSV。依赖为 NumPy 和 Matplotlib。先看完成状态、丢样、时序和保护记录，再看三个频点的逐周期幅值/相位、同步平均与逐周期幅值 RMS、相邻未激励频点以及两种相位下的结果。分析按真实时间戳进行，不补齐缺帧。相邻频点可能含背景运动、泄漏和非线性响应，不能直接当作纯传感器噪声。

分析器输出 `summary.json`、`frequency_response.csv`、`period_response.csv`、`*_overview.png`、`*_periods.png` 和 `frequency_response.png`。避免只比较同步平均：各周期相位改变时，平均可能抵消，即使实际运动幅值没有下降。5 个周期也不能直接给出可靠模型置信区间。

本次已通过主机 C 波形频谱与保护测试、禁用宏测试、C 编码/Python 解码联调、带缺帧的已知响应合成测试和 ARM 构建；旧 1–10 档完整波形逐字节一致。实车信噪比及模型辨识改善程度需用这批新记录验证。暂不以未知重心高度进行物理参数计算，也不把指令到测量的闭环频响当成裸机械模型。
