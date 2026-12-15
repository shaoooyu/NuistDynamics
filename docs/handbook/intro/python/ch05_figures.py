"""第五章。坐标按正文定义和单位绘制，入口为 ch05_state.py。"""
from ch05_state import DEG, G, J, KP, KQ, T, LAWS, closed, scalar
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


def rows():
    f, ax = plate(52)
    for pos, title in zip([15, 40, 50, 60, 71, 80, 92],
                          ["三行方程", r"$\theta$", r"$q$", r"$\Omega$",
                           r"$u$", r"$d$", "行单位"]):
        label(ax, pos, 48, title, INK, 14)
    for i, (lhs, vals, unit) in enumerate([
            (r"$\dot\theta=q$", ["0", "1", "0", "0", "0"], "rad/s"),
            (r"$\dot q=(G\theta-u+d)/J$", ["G/J", "0", "0", "-1/J", "1/J"], "rad/s²"),
            (r"$\dot\Omega=u/W$", ["0", "0", "0", "1/W", "0"], "rad/s²")]):
        y = 40-i*9
        label(ax, 15, y, lhs, INK, 16)
        arrow(ax, (29, y), (33, y), GRAY, 1.4)
        for x, val, col in zip([40, 50, 60, 71, 80], vals, [BLUE]*3+[RED, TEAL]):
            label(ax, x, y, "$"+val+"$", col if val!="0" else GRAY, 16)
        label(ax, 92, y, unit, GRAY)
    for x, w, name, col in [(35, 30, "A", BLUE), (66.5, 9, "B", RED), (76, 8, "E", TEAL)]:
        ax.add_patch(Rectangle((x, 17.5), w, 27, ec=col, fill=False, lw=1.6))
        label(ax, x+w/2, 14, "$"+name+"$", col, 16)
    label(ax, 50, 9, "内部轴矩作用在两边，外力矩只直接扳动车架", INK, 13)
    label(ax, 50, 3.7, r"相对转速      $n=(30/\pi)\,[\,0\quad -1\quad 1\,]\,x$      （rpm）", BLUE, 14)
    return f


def rotation():
    f = plt.figure(figsize=(9.4, 7.6), layout="constrained")
    grid = f.add_gridspec(2, 2, height_ratios=[1., .84])
    a, b, d = f.add_subplot(grid[0, 0]), f.add_subplot(grid[0, 1]), f.add_subplot(grid[1, :])
    freq = math.sqrt((KP-G)/J)
    alpha = KQ/(2*J)
    damp = math.sqrt(freq**2-alpha**2)
    for ax in (a, b, d):
        decorate(ax)
        ax.axhline(0, color=GRAY, lw=1)
        ax.axvline(0, color=GRAY, lw=1)
    a.plot([0, 0], [freq, -freq], "o", color=BLUE, ms=8, label="P")
    a.plot([-alpha]*2, [damp, -damp], "s", color=RED, ms=8, label="PD")
    a.set(xlim=(-2.3, 1), ylim=(-4.4, 4.4), xlabel="实部 / s⁻¹", ylabel="虚部 / s⁻¹")
    legend(a)
    b.set_aspect("equal")
    b.set(xlim=(-1.3, 1.3), ylim=(-1.3, 1.3), xlabel="实部（投影）", ylabel="虚部")
    b.set_title("单位箭头与水平投影", fontsize=13)
    phase = np.linspace(0, 2*np.pi, 501)
    b.plot(np.cos(phase), np.sin(phase), color=GRAY, lw=1.4)
    pos = np.exp(1j*1.0)
    arrow(b, (0, 0), (pos.real, pos.imag), BLUE)
    b.plot([pos.real]*2, [0, pos.imag], "--", color=GRAY, lw=1.5)
    b.plot([0, pos.real], [0, 0], color=RED, lw=4)
    label(b, -.55, .43, r"$e^{i\varphi}$", BLUE, 16)
    label(b, .33, -.23, r"$\cos\varphi$", RED, 13)
    t = np.linspace(0, 4, 500)
    for s, col, ls, lab in [(-.3, TEAL, "--", "衰减"), (0., BLUE, ":", "等幅"),
                            (.15, RED, "-", "增长")]:
        env = np.exp(s*t)
        d.plot(t, env*np.cos(freq*t), ls, color=col, label=lab)
        d.plot(t, env, ls, color=col, lw=1, alpha=.65)
        d.plot(t, -env, ls, color=col, lw=1, alpha=.65)
    d.set(xlabel="时间 / s", ylabel="实部（初值为 1）", xlim=(0, 4))
    legend(d, 3)
    return f


def phase():
    f, ax = plt.subplots(figsize=(8.1, 6.5), layout="constrained")
    decorate(ax)
    lam = math.sqrt(G/J)
    line = np.linspace(-1.25, 1.8, 100)
    ax.plot(line, lam*line, "--", color=RED, label=r"增长方向  $q=\lambda\theta$")
    ax.plot(line, -lam*line, ":", color=BLUE, label=r"衰减方向  $q=-\lambda\theta$")
    for v, col, ls in [(3, RED, "-"), (0, INK, "-."), (-1, TEAL, "--"), (-3, BLUE, "-")]:
        t = np.linspace(0, .24, 121)
        a = .5*np.cosh(lam*t)+v*np.sinh(lam*t)/lam
        q = .5*lam*np.sinh(lam*t)+v*np.cosh(lam*t)
        ax.plot(a, q, ls, color=col, lw=2.5)
        ax.plot(a[0], q[0], "o", color=col)
        arrow(ax, (a[80], q[80]), (a[95], q[95]), col)
        ax.annotate(f"{v:+d}" if v else "0", (a[0], q[0]), xytext=((-25, 7) if v==3 else (12, -12) if v==-3 else (12, 4)), textcoords="offset points", color=col)
    ax.axhline(0, color=GRAY, lw=.8)
    ax.axvline(0, color=GRAY, lw=.8)
    ax.set(xlabel="倾角 / °", ylabel="横滚角速度 / (°/s)", xlim=(-.5, 1.85), ylim=(-4.2, 8))
    ax.text(.04,.92,"箭头沿时间前进",transform=ax.transAxes,color=GRAY)
    legend(ax)
    return f


def hold_plot(traces):
    t, x = traces["PD"]
    n = 8
    ticks = t[:n+1]*1000
    u = x[:n+1] @ LAWS["PD"]
    f, (a, b) = chart(["命令 / (N·m)", "倾角 / °"], 5.5)
    a.step(ticks, u, where="post", color=RED)
    a.plot(ticks, u, "o", color=RED, clip_on=False)
    for k in range(n):
        h = np.linspace(0, T, 21)
        y = [scalar(x[k], u[k], step)[0]/DEG for step in h]
        b.plot(ticks[k]+h*1000, y, color=BLUE)
    b.plot(ticks, x[:n+1, 0]/DEG, "o", color=BLUE, clip_on=False)
    b.set_xticks(ticks)
    b.set_xlabel("时间 / ms")
    b.ticklabel_format(axis="y", useOffset=False)
    return f


def poles():
    f = plt.figure(figsize=(9.4, 7.), layout="constrained")
    grid = f.add_gridspec(2, 2, height_ratios=[1.35, .85])
    a, b, d = f.add_subplot(grid[0, 0]), f.add_subplot(grid[0, 1]), f.add_subplot(grid[1, :])
    for ax in (a, b, d):
        decorate(ax)
    phi = np.linspace(0, 2*np.pi, 800)
    a.plot(np.cos(phi), np.sin(phi), color=GRAY, lw=1.6)
    a.set_aspect("equal")
    a.set(xlim=(-1.2, 1.2), ylim=(-1.2, 1.2), xlabel="实部", ylabel="虚部", title="单位圆")
    y = np.linspace(-.009, .009, 300)
    b.plot(np.sqrt(1-y*y), y, color=GRAY, lw=1.6)
    b.set(xlim=(.9968, 1.0005), ylim=(-.009, .009), xlabel="实部", ylabel="虚部", title="右端放大")
    b.set_xticks([.997, .998, .999, 1])
    for name, marker, color in zip(LAWS, ["^", "s", "o"], [RED, BLUE, TEAL]):
        z = np.linalg.eigvals(closed(LAWS[name]))
        moving = z[z!=1]
        if name == "P":
            top = z[np.argmax(z.imag)]
        for ax in (a, b):
            ax.plot(moving.real, moving.imag, marker, color=color, ms=8, label=name)
    b.plot(1, 0, "x", color=INK, ms=10, mew=2)
    b.annotate("P 和 PD 共有 1", (1, 0), xytext=(.997, .002),
               arrowprops=dict(arrowstyle="->", color=GRAY), fontsize=11)
    b.legend(loc="lower center", bbox_to_anchor=(.5, 1.07), ncol=3, frameon=False,
             fontsize=11, handlelength=1., columnspacing=1.2)
    b.set_title("右端放大", fontsize=12, pad=5)
    y = np.linspace(.00709, .00718, 120)
    d.plot((np.sqrt(1-y*y)-1)*1e6, y*1e3, color=GRAY)
    d.plot((top.real-1)*1e6, top.imag*1e3, "^", color=RED, ms=9)
    d.set(xlim=(-40, 20), ylim=(7.09, 7.18), xlabel=r"（实部 − 1）$\times 10^6$",
          ylabel=r"虚部 $\times 10^3$", title="纯 P 上半平面极点与单位圆边界")
    label(d, -32, 7.145, "圆内", GRAY)
    label(d, 6, 7.16, "圆外", RED)
    return f


def draw(traces):
    style()
    return {"ch05_rows": rows(), "ch05_rotation": rotation(), "ch05_phase": phase(),
            "ch05_hold": hold_plot(traces), "ch05_poles": poles()}
