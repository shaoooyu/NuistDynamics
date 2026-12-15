"""第七章配图。由 ch07_increment.py 传入同一批实验数据。"""
from ch07_increment import (DEG, T, BRIDGE, outputs, crossing, memory, in_tick,
                            CAP, LIMIT)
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


def structure():
    f, ax = plate(58)
    label(ax, 50, 54, "设计时    给上一拍的命令留一个位置", BLUE, 15)
    for x, top, bottom in [(15, "已知", r"$x_k,\quad p_k$"),
                           (50, "选增量", r"$v_k=-Kz_k$"),
                           (85, "合成命令", r"$u_k=p_k+v_k$")]:
        ax.add_patch(Rectangle((x-13, 36), 26, 13, ec=BLUE, fc="#f3f8fd", lw=1.5))
        label(ax, x, 46, top, BLUE, 12)
        label(ax, x, 40, bottom, INK, 16)
    for x in (28, 63):
        arrow(ax, (x, 42), (x+9, 42))
    label(ax, 50, 31, r"三行机械运动   $x^+=A_d x_k+B_d(p_k+v_k)$       第四行   $p^+=p_k+v_k$", INK, 14)
    ax.plot([2, 98], [26, 26], color=GRID)
    label(ax, 50, 22, "执行时    用同一条受限命令推进并写回", TEAL, 14)
    label(ax, 13, 13, r"原始请求  $u_k^{\rm raw}$")
    arrow(ax, (25, 13), (33, 13), TEAL)
    ax.add_patch(Rectangle((34, 9), 24, 8, ec=TEAL, fc="#edf8f6"))
    label(ax, 46, 13, r"限幅得到 $u_k$", TEAL)
    for y, txt in [(17, r"推进车身与飞轮 $x_{k+1}$"), (7, r"写回记忆 $p_{k+1}=u_k$")]:
        arrow(ax, (58, 13), (69, y), TEAL)
        label(ax, 84, y, txt)
    label(ax, 28, 4, "只限制力矩幅值，不限制每拍变化量", GRAY, 11)
    return f


def build(law, run):
    f, (a, b) = chart(["力矩 / (mN·m)", "命令 / (N·m)"], 6.3, False)
    t, x, p, _ = run
    k = np.arange(3)
    old = 1000*law[0]*p[:3]
    new = 1000*(x[:3]@law[1:])
    a.bar(k, old, .5, color=TEAL, hatch="//", label="上一拍留下的贡献")
    a.bar(k, new, .5, bottom=old, color=BLUE, label="三个机械量的贡献")
    for i in k:
        a.text(i, old[i]+new[i]+4, f"{1000*p[i+1]:.3f}", ha="center")
    a.set(xlim=(-.6, 2.6), ylim=(0, 148), xticks=k, xticklabels=["0 ms", "2 ms", "4 ms"])
    legend(a)
    gain = law[0]
    tau = -T/math.log(gain)
    target = .1*DEG*law[1]/(1-gain)
    m = np.arange(121)
    b.step(m*T*1000, target*(1-gain**(m+1)), where="post", color=BLUE)
    b.axhline(target, ls="--", lw=1.5, color=TEAL)
    b.axvline(tau*1000, ls=":", color=RED)
    b.text(58, .068, f"记忆时间 {tau*1000:.2f} ms", color=RED)
    b.set(xlabel="命令发出时刻 / ms", ylim=(0,.25))
    b.set_title("固定角误差 +0.1°，虚线为稳态值", fontsize=12)
    return f


def replay(law):
    f, (a, b) = chart(["力矩 / (N·m)", "请求差 / (mN·m)"], 6.1)
    r = memory(law)
    k = np.arange(3)
    for i, col, mark, title in [(1, RED, "o-", "原始请求"), (2, BLUE, "s--", "写回值"),
                                 (4, TEAL, "x:", "最终请求")]:
        a.plot(k, r[:, i], mark, color=col, ms=9, label=title)
    legend(a, 3)
    for offset, mode, col, lab in [(-.15, "raw", BLUE, "误存原始请求"),
                                   (.15, "final", RED, "误存最终请求")]:
        error = (memory(law, mode)[:, 1]-r[:, 1])*1000
        b.bar(k+offset, error, .27, color=col, hatch="//" if offset<0 else "", label=lab)
        i = np.argmax(error)
        b.text(k[i]+offset, error[i]+.32, f"{error[i]:.3f}", ha="center")
    legend(b)
    b.set(xlim=(-.5, 2.5), ylim=(0, 11.4), xticks=k, xticklabels=list("甲乙丙"), xlabel="合成记录")
    return f


def comparison():
    # 同一控制器共用颜色与点形，受限组另用虚线，保留重合轨迹。
    return [("标准", BLUE, "-", None), ("标准限幅", BLUE, "--", "o"),
            ("172", RED, "-", None), ("172 限幅（重合）", RED, "--", "s")]


def commands(runs):
    f, (a, b, c) = chart(["命令 / (N·m)", "标准组 / (N·m)", "增量 / (N·m)"], 9.6, False)
    f.set_figwidth(8)
    for (t, _, p, raw), (name, color, ls, marker) in zip(runs, comparison()):
        for ax, y, stride in [(a, p[1:], 20), (c, np.diff(p), 3)]:
            ax.step(1000*t[:-1], y, where="post", color=color, ls=ls, label=name,
                    marker=marker, markevery=(1, stride), ms=5, mfc="white")
    legend(a, 2)
    a.set(xlim=(0, 400), xlabel="松手后时间 / ms")
    t, _, p, raw = runs[1]
    b.step(1000*t[:-1], raw, ls=":", color=BLUE, where="post", label="原始请求")
    b.step(1000*t[:-1], p[1:], color=BLUE, where="post", marker="o", ms=5,
           mfc="white", label="限幅后写回")
    b.axvspan(0, 14, color=BLUE, alpha=.07)
    b.axvline(14, ls=":", color=GRAY)
    b.text(7, 1.51, "前 7 拍削顶", color=BLUE, ha="center", fontsize=13)
    legend(b)
    b.set(xlim=(0, 24), ylim=(1.44, 1.79), xticks=[0,4,8,12,14,18,22], xlabel="松手后时间 / ms")
    c.set(xlim=(0, 36), xlabel="松手后时间 / ms")
    c.set_yscale("symlog", linthresh=.06)
    c.set_yticks([-.03, 0, .04, .2, 1.75], ["−0.03", "0", "0.04", "0.2", "1.75"])
    c.set_title("增量绝对值在 0.06 N·m 内用线性刻度，之外用对数", fontsize=12)
    return f


def motion(runs, transfer=False):
    labs = ["倾角 / °", "横滚速率 / (°/s)", "相对转速 / rpm"]
    if transfer:
        labs.insert(0, "命令 / (N·m)")
    f, axes = chart(labs, 10 if transfer else 8.6)
    f.set_figwidth(8)
    styles = ([("冻结 172", RED, "-", "s"), ("演示对象重算", TEAL, "--", "^")]
              if transfer else comparison())
    for (t, x, p, raw), (name, col, ls, marker) in zip(runs, styles):
        ys = list(outputs(x))
        if transfer:
            ys.insert(0, p[1:])
        for ax, y in zip(axes, ys):
            ax.plot(t[:len(y)], y, ls=ls, color=col, label=name, marker=marker,
                    markevery=(50, 180), ms=5, mfc="white",
                    drawstyle="steps-post" if len(y)<len(t) else "default")
        idx = np.argmax(abs(ys[-1]))
        axes[-1].plot(t[idx], ys[-1][idx], marker=marker or ".", color=col, ms=7)
        if not transfer and marker:
            axes[-1].annotate(f"{name}  {ys[-1][idx]:.1f} rpm", (t[idx],ys[-1][idx]),
                              xytext=(104, 3 if marker=="s" else 6), textcoords="offset points",
                              color=col, va="center", arrowprops=dict(arrowstyle="-",color=col))
    legend(axes[0], 2)
    axes[-1].axhline(100, ls=":", lw=1.3, color=GRAY)
    axes[-1].set_xlim(0, 3.5)
    axes[-1].margins(y=.15)
    return f



def schedules(plans):
    f, (a, b, c) = chart(["命令 / (N·m)", "倾角 / °", "相对转速 / rpm"], 7.3)
    for (t, x, p, _), name, ls, col in zip(plans[:2], ["起点安排恒矩", "先反馈，150 ms 改恒矩"],
                                            ["--", "-"], [BLUE, RED]):
        angle, _, n = outputs(x)
        a.step(t*1000, np.r_[p[1:], 0], where="post", ls=ls, color=col, label=name)
        b.plot(t*1000, angle, ls=ls, color=col)
        c.plot(t*1000, n, ls=ls, color=col)
        idx = np.argmax(n)
        c.plot(t[idx]*1000, n[idx], "o", color=col)
    for ax in (a, b, c):
        for when in (150, 172):
            ax.axvline(when, ls=":", color=GRAY, lw=1.5)
    a.set(ylim=(-.1, 1.8))
    c.axhline(CAP, color=GRAY, ls="--", lw=1.4)
    c.set(xlabel="时间 / ms", xticks=[0, 25, 50, 75, 100, 125, 150, 172, 200])
    legend(a)
    return f


def between(plans):
    f, (a, b, c) = chart(["发散分量 / °", "相对转速 / rpm", "相对转速 / rpm"], 8., False)
    hit, idx = crossing(plans[2])
    lam = math.sqrt(BRIDGE[0]/BRIDGE[1])
    for (t, x, p, _), name, ls, col in zip(plans[1:], ["改恒矩后撤除", "继续反馈"],
                                           ["--", "-"], [BLUE, RED]):
        ts, states = [], []
        for k in range(75, idx):
            hs = np.linspace(0, T, 51)
            if k == idx-1:
                hs = np.sort(np.append(hs, hit-t[k]))
            for h in hs:
                ts.append(t[k]+h)
                states.append(in_tick(BRIDGE, x[k], p[k+1], h))
        ts = 1000*np.array(ts)
        angle, q, n = outputs(np.array(states))
        end = np.searchsorted(ts, 1000*hit)+1 if col == RED else len(ts)
        for ax, y in [(a, angle+q/lam), (b, n)]:
            ax.plot(ts[:end], y[:end], ls=ls, color=col, label=name)
            ax.plot(ts[end-1:], y[end-1:], ls=":", color=GRAY)
            if col == BLUE:
                ax.axvline(172, color=GRAY, ls=":", lw=1)
            ax.set(xticks=[150, 156, 162, 168, 172, 178, 184], xlabel="时间 / ms")
    legend(a)
    for ax in (b, c):
        ax.axhline(CAP, color=GRAY, lw=1.3, ls="--")
        ax.plot(1000*hit, CAP, "o", color=RED)
    # 上面的最后一组是继续反馈，截取最后 2 ms。
    c.plot(ts[:end], n[:end], color=RED)
    c.plot(ts[end-1:], n[end-1:], color=GRAY, ls=":")
    c.plot(t[-2:]*1000, outputs(x[-2:])[2], "s", color=INK)
    c.axvline(1000*hit, ls=":", lw=1.4, color=RED)
    c.text(182.09, 3001.4, f"{1000*hit:.3f} ms 触限", color=RED)
    c.text(183.14, 2999.1, "方块为采样点", color=INK)
    c.set(xlabel="继续反馈的最后一拍 / ms", xlim=(181.98, 184.02),
          xticks=np.arange(182, 184.1, .4), ylim=(2998.15, 3002.55))
    c.ticklabel_format(useOffset=False, axis="y")
    return f


def draw(law, runs, plans, moved):
    style()
    return {"ch07_memory": structure(), "ch07_build": build(law, runs[3]),
            "ch07_commands": commands(runs), "ch07_motion": motion(runs),
            "ch07_transfer": motion(moved, True), "ch07_plans": schedules(plans),
            "ch07_crossing": between(plans), "ch07_replay": replay(law)}
