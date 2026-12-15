"""由 ch02_fall.py 调用，重绘第二章六幅图。"""
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle
from ch02_fall import THETA0, DEG, LAM, exact, coefficients, clocks, event, integrate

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


def gravity():
    f, a = plate(61)
    for x, angle in [(24, 0), (66, .55)]:
        u, v = x + 32*np.sin(angle), 11 + 32*np.cos(angle)
        label(a, x+3, 49, "向右倾斜" if angle else "直立", size=15)
        a.plot([x-17, x+24], [11, 11], c=GRAY, lw=1.5)
        a.plot([x, x], [11, 45], "--", c=GRAY, lw=1.4)
        a.plot([x, u], [11, v], c=INK, lw=4)
        if angle:
            a.plot([u, u], [v, 6], ":", c=RED, lw=1.7)
            a.plot([x, x], [11, 6], ":", c=GRAY)
            arrow(a, (x, 7), (u, 7), TEAL, 1.7, head="<->")
            label(a, (x+u)/2, 3.5, r"$h\sin\theta$", TEAL, 16)
            t = np.linspace(0, angle, 30)
            a.plot(x+17*np.sin(t), 11+17*np.cos(t), c=BLUE)
            label(a, x+5.6, 31, r"$\theta$", BLUE, 16)
            label(a, x+12, 26, "$h$", size=16)
            # 地面支承作用通过 O，方向只作示意。
            arrow(a, (x, 11), (x+2, 22), BLUE)
            label(a, x-5.8, 19, "支承", BLUE)
        else:
            arrow(a, (x-5, 11), (x-5, v), TEAL, 1.6, head="<->")
            label(a, x-8, 27, "$h$", TEAL, 16)
            arrow(a, (x, 11), (x, 23), BLUE)
            label(a, x+5, 20, "支承", BLUE)
        a.add_patch(Circle((u, v), 1, color=INK, zorder=5))
        label(a, u+3, v+1, "$C$", size=16)
        arrow(a, (u, v-1), (u, v-13), RED, 2.8)
        label(a, u+4, v-8, "$mg$", RED, 16)
        a.plot(x, 11, "o", mfc="white", mec=INK, mew=2, ms=9, zorder=6)
        label(a, x-2, 7, "$O$", size=16)
    label(a, 50, 57, "从车尾向前看   ·   重力对接地点的力矩", size=16)
    label(a, 23, 4, "力臂为零", TEAL, 14)
    t = np.linspace(1.51, .56, 50)
    xx, yy = 66+9*np.cos(t), 11+9*np.sin(t)
    a.plot(xx, yy, c=RED, lw=2)
    arrow(a, (xx[-6], yy[-6]), (xx[-1], yy[-1]), RED, 2)
    label(a, 77, 14.3, "正力矩", RED, 14)
    return f


def pair(ylabs, height=6.4, shared=True):
    f, axes = plt.subplots(2, sharex=shared, figsize=(9.4, height))
    f.subplots_adjust(left=.14, right=.955, bottom=.12, top=.87, hspace=.20 if shared else .55)
    for a, title in zip(axes, ylabs):
        a.grid(color=GRID, lw=.8)
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
        a.set_ylabel(title)
        if shared:
            a.set_xlim(0, 400)
    if shared:
        axes[1].set_xlabel("释放后时间 / ms")
    return f, axes


def futures():
    f, (a, b) = pair(["倾角 / °", "横滚角速度 / (°/s)"])
    t = np.linspace(0, .4, 401)
    for ax in (a, b):
        ax.axhline(0, color=GRAY, lw=1)
    for speed, color, ls in [(3, RED, "-"), (0, BLUE, "--"), (-3, TEAL, "-.")]:
        theta, q = exact(THETA0, speed*DEG, t)
        a.plot(t*1000, theta/DEG, ls, c=color, label=f"初速 {speed:g}°/s")
        b.plot(t*1000, q/DEG, ls, c=color)
        a.plot([0, 200], [.5, .5+.2*speed], ":", lw=1.6, c=color)
    cross = event(THETA0, -3*DEG, .4)[1]
    a.plot(1000*cross, 0, "o", mfc="white", mec=TEAL, mew=2)
    label(a, 255, .34, "穿过直立", TEAL, 11)
    f.legend(loc="upper center", ncol=3, frameon=False)
    return f


def turning():
    f, (a, b) = pair(["倾角 / °", "分量 / °"])
    t = np.linspace(0, .4, 401)
    t0 = event(THETA0, -DEG, .4)[1]
    for ax in (a, b):
        ax.axvline(t0*1000, ls=":", c=GRAY, lw=1.6)
    x, q = exact(THETA0, -DEG, t)
    a.plot(t*1000, x/DEG, c=INK, label="两项相加")
    a.plot(1000*t0, exact(THETA0, -DEG, t0)[0]/DEG, "o", c=INK)
    a.set_ylim(.39, .9)
    label(a, 190, .60, f"{t0*1000:.3f} ms 时转向", size=12)
    cp, cm = coefficients(THETA0, -DEG)
    b.plot(t*1000, cp*np.exp(LAM*t)/DEG, "--", c=RED, label="增长项")
    b.plot(t*1000, cm*np.exp(-LAM*t)/DEG, "-.", c=BLUE, label="衰减项")
    f.legend(loc="upper center", ncol=3, frameon=False)
    return f


def doubling():
    f, (a, b) = pair([r"$\xi$ / °", r"$\theta$ / °"])
    t = np.linspace(0, .4, 401)
    x, q = exact(THETA0, 0, t)
    for ax, data, moment, c, name in [(a, x+q/LAM, clocks()[0], RED, "发散分量"),
                                      (b, x, clocks()[1], BLUE, "静止释放的倾角")]:
        ax.plot(t*1000, data/DEG, c=c, label=name)
        ax.set_ylim(0, 3.05 if ax is a else 1.6)
        ax.axhline(1, ls="--", c=GRAY, lw=1.5)
        ax.axvline(moment*1000, ls=":", c=c, lw=1.8)
        ax.plot(moment*1000, 1, "o", c=c)
        label(ax, moment*1000-58, 1.45 if ax is a else 1.25, f"{moment*1000:.2f} ms", c)
    f.legend(loc="upper center", ncol=2, frameon=False)
    return f


def first_steps():
    f, (a, b) = pair(["倾角 / °", "倾角增量 / 微度"], 6.7, False)
    for ax, end in [(a, .30), (b, .008)]:
        t = np.linspace(0, end, 401)
        grid, x, _ = integrate(THETA0, 0, end, .002)
        offset, scale = (0, 1) if ax is a else (.5, 1e6)
        ax.plot(t*1000, (exact(THETA0, 0, t)[0]/DEG-offset)*scale, c=BLUE, label="线性解析解")
        ax.plot(grid*1000, (x/DEG-offset)*scale, "o--" if ax is b else "--",
                c=RED, label="欧拉法，步长 2 ms")
        ax.set(xlabel="释放后时间 / ms", xlim=(0, end*1000))
    b.set_ylim(-18, 330)
    b.annotate("第一步仍停在原角度", (2, 0), (.4, 164),
               arrowprops=dict(arrowstyle="->", color=RED), color=RED)
    f.legend(*a.get_legend_handles_labels(), loc="upper center", ncol=2, frameon=False)
    return f


def errors_plot(errors, linear, nonlinear):
    f, (a, b) = pair(["欧拉绝对误差 / °", "线性减正弦 / °"], 6.6, False)
    a.plot([4, 2, 1, .5], errors, "o-", c=BLUE)
    a.set(xlim=(4.2, .3), xlabel="步长 / ms", xticks=[4, 3, 2, 1, .5], ylim=(0, .0125))
    a.set_title("初角 0.5°，统一算到 0.30 s", pad=10)
    t, theta, _ = linear
    b.plot(t*1000, (theta-nonlinear[1])/DEG, c=TEAL)
    b.set(xlim=(0, 400), xlabel="释放后时间 / ms")
    b.set_title("初角 5°，两种模型都用同一精度积分", pad=9)
    return f


def draw(errors, linear, nonlinear, folder):
    style()
    figures = {"gravity": gravity(), "futures": futures(), "turn": turning(),
               "clocks": doubling(), "euler": first_steps(),
               "errors": errors_plot(errors, linear, nonlinear)}
    if folder is None:
        plt.show()
    else:
        folder.mkdir(exist_ok=True, parents=True)
        for name, fig in figures.items():
            path = folder/f"ch02_{name}.png"
            fig.savefig(path, dpi=150)
            print(path)
            plt.close(fig)
