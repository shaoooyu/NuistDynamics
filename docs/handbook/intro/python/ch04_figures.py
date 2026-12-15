"""复现第四章的六幅图，由 ch04_feedback.py 调用。"""
from ch04_feedback import DEG, G, J, KQ, KP, run
import math

import matplotlib as mpl
from matplotlib import font_manager
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


INK, BLUE, RED = "#182f44", "#1264ae", "#bc481c"
TEAL, GRAY, GRID = "#007767", "#536b7d", "#d6e3ee"


def style():
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    candidates = ["Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
                  "PingFang SC", "SimHei", "DengXian"]
    font = next((x for x in candidates if x in fonts), "DejaVu Sans")
    if font == "DejaVu Sans":
        print("请安装中文字体，例如 Noto Sans CJK SC。")
    mpl.rcParams.update({"font.family": [font, "DejaVu Sans"], "font.size": 12,
                         "mathtext.fontset": "stix", "lines.linewidth": 2.2,
                         "text.color": INK, "axes.labelcolor": INK, "axes.titlecolor": INK,
                         "xtick.color": INK, "ytick.color": INK, "figure.facecolor": "white",
                         "axes.facecolor": "white"})


def plate(height):
    f = plt.figure(figsize=(9.4, .094*height))
    ax = f.add_axes([0, 0, 1, 1], xlim=(0, 100), ylim=(0, height), aspect="equal")
    ax.axis("off")
    return f, ax


def label(ax, x, y, s, color=INK, size=13):
    ax.text(x, y, s, ha="center", va="center", color=color, fontsize=size)


def arrow(ax, a, b, c=INK, lw=2, ls="-", head="-|>"):
    ax.annotate("", b, a, arrowprops=dict(arrowstyle=head, color=c, lw=lw,
                                         linestyle=ls, shrinkA=0, shrinkB=0))



def decorate(ax):
    ax.spines[["right", "top"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(GRAY)
    ax.grid(color=GRID, lw=.8)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=11)


def chart(labels, height=6.2, shared=True):
    f, axes = plt.subplots(len(labels), 1, figsize=(9.4, height),
                           sharex=shared, layout="constrained")
    for ax, lab in zip(axes, labels):
        decorate(ax)
        ax.set_ylabel(lab)
        ax.margins(x=0)
    axes[-1].set_xlabel("时间 / s")
    return f, axes


def legend(ax, cols=2):
    ax.legend(loc="lower center", bbox_to_anchor=(.5, 1.01),
              frameon=False, ncol=cols, fontsize=11, borderaxespad=.2)


def proportion(short, pure):
    f, (a, b) = chart(["倾角 / °", "倾角 / °"], shared=False)
    for (t, x, *_), lab, col, ls in zip(short, ["半 G", "等于 G", "等于 G，初速 +1°/s", "强 P"],
                                      [RED, GRAY, TEAL, BLUE], ["-", ":", "--", "-."]):
        a.plot(t, x[:, 0]/DEG, ls, color=col, label=lab)
    a.set_xlabel("时间 / s")
    legend(a, 4)
    for (t, x, *_), col, lab, style_ in zip(pure, [BLUE, RED], ["连续 P", "2 ms 保持"], ["-", "--"]):
        b.plot(t, x[:, 0]/DEG, style_, color=col, label=lab)
    for y in (.5, -.5):
        b.axhline(y, color=GRAY, ls=":", lw=1.6)
    legend(b)
    return f


def damping(pure, runs):
    f, (a, b, c) = chart(["倾角 / °", "横滚速率 / (°/s)", "采样减连续 / 毫度"], 7.8)
    critical = 2*math.sqrt(J*(KP-G))
    for (t, x, *_), col, ls, lab in zip(
            [pure[0], runs[0], run(kq=critical, end=4.), run(kq=50, end=4.)],
            [GRAY, BLUE, TEAL, RED], [":", "-", "--", "-."],
            ["纯 P", "PD  8.5", "临界  22.45", "过阻尼  50"]):
        a.plot(t, x[:, 0]/DEG, ls, color=col, label=lab)
        b.plot(t, x[:, 1]/DEG, ls, color=col)
    legend(a, 4)
    t, x, *_ = runs[2]
    c.plot(t, 1000*(x[:, 0]-runs[0][1][::2, 0])/DEG, color=RED)
    c.axhline(0, color=GRAY, lw=1)
    c.set_xlim(0, 4)
    c.set_title("PD 倾角差值    2 ms 保持与连续反馈", fontsize=12)
    return f


def impulse(data):
    t, x, u, n, area = data
    f, (a, b, c, d) = chart(["车身运动", "力矩 / (N·m)", "角冲量 / (N·m·s)", "相对转速 / rpm"], 10.6)
    f.set_figwidth(8)
    a.plot(t, x[:, 0]/DEG, color=BLUE, label="倾角 / °")
    a.plot(t, x[:, 1]/DEG, "--", color=TEAL, label="横滚速率 / (°/s)")
    legend(a)
    b.plot(t, u, color=INK, lw=1.5)
    for sign, col, lab, hatch in [(1, RED, "正面积", "//"), (-1, BLUE, "负面积", "")]:
        b.fill_between(t, u, 0, where=sign*u>=0, color=col, alpha=.32, hatch=hatch, label=lab)
    b.legend(frameon=False, ncol=2, loc="upper right")
    c.plot(t, area.sum(axis=1), color=TEAL)
    d.plot(t, n, color=BLUE)
    for ax, value, lab in [(c, sum(area[-1]), "净面积"), (d, n[-1], "余速")]:
        ax.axhline(value, lw=1.4, ls="--", color=GRAY)
        ax.text(.63, .79, f"{lab}  {value:.3f}", transform=ax.transAxes)
    d.set_xlim(0, 5)
    return f


def integral(wind):
    f, (a, b) = chart(["积分状态", "受限输出"], 5.6)
    for (t, state, output, zero), ls, col, lab in zip(
            wind, ["-", "--"], [BLUE, RED], ["只限输出", "另限积分"]):
        a.plot(t, state, ls, color=col, label=lab)
        b.plot(t, output, ls, color=col)
        b.plot(zero, 0, "o", color=col, clip_on=False)
    for ax in (a, b):
        ax.axvline(1., color=GRAY, ls=":", lw=1.6)
        ax.axhline(0, color=GRAY, lw=1.)
    legend(a)
    a.text(.06, .87, "误差 +1", transform=a.transAxes)
    a.text(.78, .87, "误差 −1", transform=a.transAxes)
    return f


def returning(runs):
    f, axes = chart(["倾角 / °", "横滚速率 / (°/s)", "相对转速 / rpm", "力矩 / (N·m)"], 10.6)
    f.set_figwidth(8)
    for (t, x, u, n, _), col, ls, lab in zip(runs[2:], [BLUE, TEAL], ["--", "-"],
                                            ["PD", "加入轮速反馈"]):
        for ax, y in zip(axes, (x[:, 0]/DEG, x[:, 1]/DEG, n, u)):
            ax.plot(t, y, ls, color=col, label=lab)
    axes[2].annotate("PD 余速", (7, runs[2][3][-1]), xytext=(5.7,180),
                     color=BLUE, arrowprops=dict(arrowstyle="->",color=BLUE))
    legend(axes[0])
    axes[-1].set_xlim(0, 9)
    return f


def cascade():
    f, ax = plate(64)
    label(ax, 50, 60, "普通三环    每一级先限幅，再交给下一级", BLUE, 15)
    for x, title, formula, lim in [
            (16, "轮速环", r"$-0.000035\,\Omega$", "修正限 ±3°"),
            (50, "角度环", r"$11.765\,(R-\theta)$", "目标速率限 ±0.5 rad/s"),
            (84, "速率环", r"$8.5\,(q-q_{\rm ref})$", "请求限 ±1.6 N·m")]:
        ax.add_patch(Rectangle((x-14, 39), 28, 16, ec=BLUE, fc="#f3f8fd", lw=1.4))
        label(ax, x, 52, title, BLUE)
        label(ax, x, 47, formula, INK, 16)
        label(ax, x, 42, lim, GRAY, 11)
    arrow(ax, (30, 47), (36, 47))
    arrow(ax, (64, 47), (70, 47))
    label(ax, 33, 51, r"$R$", INK, 15)
    label(ax, 67, 51, r"$q_{\rm ref}$", INK, 14)
    label(ax, 50, 35, r"修正加 $R_{\mathrm{base}}$ 后目标角再限 ±3°    ·    速率测量可切换为滤波值")
    ax.plot([2, 98], [31, 31], color=GRID)
    label(ax, 50, 27, "Dynamic 候选    另算目标，保留各层限制", TEAL, 15)
    label(ax, 50, 22, r"轮速修正 $-(0.0036414/100)\,\Omega$     →     目标角     →     目标速率 $q_d$（增益 100/8）")
    label(ax, 14, 14, r"$q$ 经 8 Hz 低通得 $q_f$", TEAL, 12)
    arrow(ax, (27, 14), (50, 14), TEAL)
    arrow(ax, (19, 12), (19, 6), TEAL)
    label(ax, 33, 6, r"1.5 Hz 低通得 $q_s$", TEAL, 12)
    arrow(ax, (46, 6), (50, 6), TEAL)
    label(ax, 62, 14, r"$8(q_f-q_d)$", INK, 16)
    label(ax, 62, 6, r"$+\,2.5q_s$", INK, 16)
    ax.plot([71, 73, 73, 71], [14, 14, 6, 6], color=GRAY)
    arrow(ax, (73, 10), (78, 10))
    label(ax, 88, 10, "相加后限矩", RED)
    return f


def draw(short, pure, runs, wind):
    style()
    return {"ch04_proportion": proportion(short, pure), "ch04_damping": damping(pure, runs),
            "ch04_impulse": impulse(runs[0]), "ch04_integral": integral(wind),
            "ch04_return": returning(runs), "ch04_cascade": cascade()}
