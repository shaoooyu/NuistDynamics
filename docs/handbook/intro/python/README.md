# 教学程序运行说明

[全书目录](../README.md#contents) · [按实验找函数和图](../experiments.md) · [数据与字段](../../public-data/README.md)

> **重绘前请复制教材目录。** `--plot` 会覆盖正式图片，第一章绘图脚本直接运行也会写文件。

## 第一次运行

建议使用 Python 3.10 或更新版本。从项目根目录打开终端，依次执行下面三行。第一行进入本页所在的 `python` 目录，下文的命令都从这里运行。

```sh
cd docs/handbook/intro/python
python -m pip install numpy
python ch02_fall.py --check
```

在实验 2A 找到初速为 0°/s 的一行。倾角从 +0.5° 增到 400 ms 时的约 +1.47656°，最后应看到“2A、2B 检查通过。”这次只计算，不开图窗。若平时用 `python3` 或 `py`，安装和运行时统一替换 `python`。

**只想从空文件写起，可以暂缓安装 NumPy。** [§2.6](../02_自行车为什么会倒.md#s2-6) 前两段依次写进 `first_fall.py`，每次保存后运行 `python first_fall.py`。第三段画图，另存为 `fall_plot.py`，需要 NumPy 和 Matplotlib。[§3.6](../03_用一只飞轮扶住自行车.md#s3-6) 另建空文件 `first_wheel.py`，依次追加三段，每写完一段就运行 `python first_wheel.py`。只用标准库，最后核对 150 ms 撤矩和 400 ms 末态。

## 计算、看图和导出

从第二章到第十二章，下面的用法通用。把示例中的文件名换成表内对应脚本即可。建议先按原参数通过自检，再到自己的副本里改数。

- `python ch02_fall.py --check` 只需 NumPy 和本章所需文件。检查采用书中的条件。
- `python ch02_fall.py` 计算并显示插图。需图形桌面、同章绘图文件和 Matplotlib，关闭图窗退出。
- `python ch02_fall.py --plot` 无需图形桌面。**会写入脚本上一级的 `figures/`，覆盖同名正式 PNG。请先复制教材目录，在副本中重绘。** 更换终端所在目录不会改变输出位置。

看图或导出前运行 `python -m pip install matplotlib`。图中文字需要中文字体，如微软雅黑或 Noto Sans CJK SC。只有选做 `--scipy` 交叉核验时，才需运行 `python -m pip install scipy`。

| 实验 | 计算脚本 | 另可选用 |
| --- | --- | --- |
| [2A–2B](../experiments.md#lab2) | [ch02_fall.py](ch02_fall.py) | — |
| [3A–3C](../experiments.md#lab3) | [ch03_wheel.py](ch03_wheel.py) | — |
| [4A–4C](../experiments.md#lab4) | [ch04_feedback.py](ch04_feedback.py) | — |
| [5A–5B](../experiments.md#lab5) | [ch05_state.py](ch05_state.py) | `--scipy` |
| [6A–6B](../experiments.md#lab6) | [ch06_lqr.py](ch06_lqr.py) | `--scipy` |
| [7A–7C](../experiments.md#lab7) | [ch07_increment.py](ch07_increment.py) | `--scipy` |
| [8A–8C](../experiments.md#lab8) | [ch08_measure.py](ch08_measure.py) | `--scipy` |
| [9A–9C](../experiments.md#lab9) | [ch09_delivery.py](ch09_delivery.py) | `--scipy` |
| [10A–10C](../experiments.md#lab10) | [ch10_load.py](ch10_load.py) | `--record` |
| [11A–11C](../experiments.md#lab11) | [ch11_robustness.py](ch11_robustness.py) | `--scipy` |
| [12A–12D](../experiments.md#lab12) | [ch12_records.py](ch12_records.py) | `--data 路径` |

第一章可以直接读，不必运行程序。本章只有[绘图脚本](ch01_figures.py)，依赖 NumPy、Matplotlib 和 RF2。**直接运行 `python ch01_figures.py` 就会覆盖三张图**，没有单独的检查模式。

## 文件放在哪里

建议保留以下相对位置。`chNN_*.py` 表示表内的计算脚本，绘图代码另放在同目录。

```text
handbook/
  intro/
    python/
      chNN_*.py
      chNN_figures.py
    figures/
  public-data/
    manifest.csv
    timeseries/
    ch06_*.csv
```

[公开数据](../../public-data/README.md)和 `intro` 并列，压缩文件无需解压或重新打包。[§8.1](../08_控制器看到的世界.md#s8-1) 和 [§12.1](../12_让真实的自行车回答问题.md#s12-1) 的首次读表只用标准库。正文里用相对路径读文件或导入 `chNN_…` 的示例，请在本页所在目录运行。导入教学计算文件也会用到 NumPy。遇到正文标明的函数内部摘录，请打开相应程序对照，不要把带缩进的几行单独运行。

- 第五、六、七、八、九、十一章支持独立数值核验，例如 `python ch05_state.py --scipy`。第八章各入口均需 [清单](../../public-data/manifest.csv)和 [J2](../../public-data/timeseries/J2.csv.gz)。
- 第十章单用 `--check` 可离线算模型，无需实验文件。`python ch10_load.py --record` 只核对 J1、RF2 片段，也可加 `--check` 一起算模型。默认显示和导出都需要这两份记录。
- 第十二章要保留同目录的 [ch11_robustness.py](ch11_robustness.py)。所有入口读取清单与十份压缩文件。只有 `--check` 另读五张 `ch06_*.csv` 结果表。`--check` 与 `--plot` 不能同时使用。默认按脚本位置找数据。显式给路径时，从**当前工作目录**算起。

```sh
python ch12_records.py --check --data ../../public-data
```

## 自己换数据时

[实验 8C](../experiments.md#lab8) 的 `unwrap` 需要非空的一维整数计数，范围为 0 至 8191。缺失值或恰好相差半圈会报错。换数据前还要确认相邻采样间实际转动小于半圈。

做[实验 12B](../experiments.md#lab12)时，给 `dwell` 传严格递增的整数拍号、布尔判据和正整数拍数。返回的两个下标指向合格段起点和确认点。若为 `(None, None)`，窗口内没有确认。

做实验 12D 时保留每组原有的唯一事件号，以便查回并列最优方案。

[返回实验索引](../experiments.md) · [返回全书目录](../README.md#contents)
