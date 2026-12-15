"""第六章的七幅插图。由 ch06_lqr.py 传入计算结果。"""
import numpy as np
import matplotlib as mpl
from matplotlib import font_manager

INK, BLUE, TEAL = "#182f44", "#1264ae", "#007767"
RED, GRAY, GRID = "#bc481c", "#536b7d", "#d6e3ee"
STYLE = [(RED, "--"), (TEAL, "-"), (BLUE, "-.")]


def axes_style(ax):
    ax.set_axisbelow(True)
    ax.grid(color=GRID, linewidth=.8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("bottom", "left"):
        ax.spines[side].set_color(GRAY)


def legend(f, ax, columns):
    handles, names = ax.get_legend_handles_labels()
    f.legend(handles, names, ncol=columns, loc="upper center", frameon=False,
             handlelength=3.0, columnspacing=1.8)


def projections(plt):
    f, ax = plt.subplots(figsize=(7.6, 5.4))
    f.subplots_adjust(left=.10, right=.98, bottom=.15, top=.95)
    axes_style(ax)
    ax.set(aspect="equal", xlim=(-.55, 2.63), ylim=(-.85, 1.97),
           xticks=[0, .5, 1, 1.5, 2, 2.5], yticks=[-.5, 0, .5, 1, 1.5],
           xlabel=r"$z_1$", ylabel=r"$z_2$")
    ax.axhline(0, color=GRAY, lw=1)
    ax.axvline(0, color=GRAY, lw=1)
    z = np.array([2., 1.])
    for sign, color, marker in ((1, BLUE, "o"), (-1, RED, "s")):
        e = np.array([1., sign]) / np.sqrt(2)
        foot = (e @ z)*e
        ax.axline((0, 0), slope=sign, color=color, lw=1.1)
        ax.plot(*np.array([foot, z]).T, color=color, ls="--", lw=1.6)
        ax.plot(*np.array([[0, 0], foot]).T, color=color, lw=3)
        ax.plot(*foot, marker, color=color, ms=8)
    ax.annotate("", z, (0, 0), arrowprops=dict(arrowstyle="-|>", lw=2.3, color=INK))
    ax.text(2.03, 1.02, r"$z=(2,1)$", fontsize=16)
    ax.text(1.45, 1.55, "和方向  (1.5, 1.5)", ha="right", color=BLUE, fontsize=14)
    ax.text(.68, -.67, "差方向  (0.5, −0.5)", color=RED, fontsize=14)
    return f


def parabola(plt):
    f, ax = plt.subplots(figsize=(9.4, 4.5))
    f.subplots_adjust(left=.105, right=.96, bottom=.18, top=.84)
    axes_style(ax)
    u = np.linspace(-1.5, .6, 421)
    for s, color, ls, marker in [(0, BLUE, "--", "o"), (1, TEAL, "-", "s")]:
        y = 1 + u**2 + s*(1+u)**2
        ax.plot(u, y, ls, color=color, label=f"终端权 {s}　"+r"$f^{\prime\prime}="+str(2+2*s)+"$")
        x0 = -s/(1+s)
        ax.plot(x0, 1-x0, marker, color=color, ms=8)
        ax.vlines(x0, .68, 1-x0, color=color, ls=":", lw=1.5)
    ax.annotate("（−0.5，1.5）", (-.5, 1.5), (-.79, 2.64), color=TEAL,
                arrowprops=dict(color=TEAL, arrowstyle="->", shrinkB=7))
    ax.annotate("（0，1）", (0, 1), (.12, 1.61), color=BLUE,
                arrowprops=dict(color=BLUE, arrowstyle="->", shrinkB=7))
    ax.set(xlim=(-1.5, .6), ylim=(.68, 4), xlabel="动作  $u$", ylabel="总费用  $f(u)$")
    legend(f, ax, 2)
    return f


def directions(plt):
    f = plt.figure(figsize=(9.4, 4.55))
    ax = f.add_axes([0, 0, 1, 1], xlim=(0, 100), ylim=(0, 50))
    ax.axis("off")

    def label(x, y, title, color=INK, size=14):
        ax.text(x, y, title, color=color, fontsize=size, ha="center", va="center")

    ax.axhline(25, color=GRID, xmin=.03, xmax=.97, lw=1.3)
    for k, x in enumerate((14, 50, 86)):
        label(x, 46, f"时刻 {k}", GRAY, 13)
        label(x, 34, [r"$P_0=1.6$", r"$P_1=1.5$", r"$P_2=1$"][k], BLUE, 18)
        label(x, 15, [r"$x_0=1$", r"$x_1=0.4$", r"$x_2=0.2$"][k], TEAL, 18)
    for k, x in enumerate((32, 68)):
        for y, direction, color in [(34, -1, BLUE), (15, 1, TEAL)]:
            ax.annotate("", (x+10*direction, y), (x-10*direction, y),
                        arrowprops=dict(arrowstyle="-|>", color=color, lw=2.1))
        label(x, 38, [r"$K_0=0.6$", r"$K_1=0.5$"][k], BLUE, 16)
        label(x, 19, [r"$u_0=-0.6$", r"$u_1=-0.2$"][k], TEAL, 16)
    label(50, 28.5, "反向设计　从终端费用出发", BLUE, 13)
    label(50, 6, "正向执行　从初始位置出发", TEAL, 13)
    return f


def contours(plt):
    f, axes = plt.subplots(1, 2, figsize=(9.4, 4.55))
    f.subplots_adjust(left=.102, right=.975, bottom=.18, top=.86, wspace=.34)
    phi = np.linspace(0, 2*np.pi, 401)
    for ax, h, v in zip(axes, [.5, 1], [8, 1]):
        axes_style(ax)
        ax.axhline(0, color=GRAY, lw=1)
        ax.axvline(0, color=GRAY, lw=1)
        ax.plot(h*np.cos(phi), v*np.sin(phi), color=BLUE)
        ax.plot([0, .6*h, .6*h], [.8*v, .8*v, 0], color=RED, ls=":", lw=1.5)
        ax.plot(.6*h, .8*v, "o", color=RED, ms=8)
        ax.plot([h, 0], [0, v], "s", color=BLUE, ms=6)
    axes[0].set(xlim=(-.96, .96), ylim=(-10, 10), xticks=[-.5, 0, .5],
                yticks=[-8, -4, 0, 4, 8], title="物理读数", xlabel=r"倾角  $\theta$ / °",
                ylabel="横滚角速度  $q$ / (°/s)")
    axes[1].set(xlim=(-1.25, 1.25), ylim=(-1.25, 1.25), aspect="equal",
                title="除以各自的代表尺度", xlabel=r"$\theta/\theta_s$", ylabel=r"$q/q_s$")
    return f


def horizon(plt, data):
    f, axes = plt.subplots(2, figsize=(9.4, 6))
    f.subplots_adjust(left=.14, right=.96, top=.95, bottom=.13, hspace=.5)
    for ax in axes:
        axes_style(ax)
        ax.set_xlabel("设计拍数  $N$")
    N, gain, _, _, residual = data.T
    axes[0].plot(N, gain, color=BLUE)
    axes[0].set(xlim=(0, 1200), ylabel=r"首拍 $K_\theta$ / (N·m/rad)")
    value = gain[N == 500][0]
    axes[0].annotate(f"500 拍，约 {value:.2f}", (500, value), (580, -86),
                     arrowprops=dict(arrowstyle="->", color=INK))
    valid = N <= 16000
    axes[1].semilogy(N[valid], residual[valid], color=TEAL)
    axes[1].axhline(1e-10, ls="--", color=RED, lw=1.6)
    axes[1].text(350, 2e-14, r"参考线  $10^{-10}$", color=RED)
    axes[1].set(xlim=(0, 16000), ylabel="相对残差", yticks=10.**np.arange(-15, 1, 5))
    return f


def weights(plt, results, outputs, T):
    f, axes = plt.subplots(4, sharex=True, figsize=(8.4, 10.4))
    f.subplots_adjust(left=.155, right=.96, bottom=.095, top=.92, hspace=.18)
    for ax, title in zip(axes, [r"倾角 $\theta$ / °", "速率 $q$ / (°/s)",
                                "相对转速 / rpm", "力矩 / (N·m)"]):
        axes_style(ax)
        ax.set_ylabel(title)
        ax.axhline(0, lw=.8, color=GRAY)
    for (R, runs), (color, ls) in zip(results.items(), STYLE):
        x, _, u = runs[0]
        t = np.arange(len(x)) * T
        for ax, y in zip(axes, outputs(x)):
            ax.plot(t, y, ls, color=color, label=rf"$R_u={R:g}$")
        axes[3].step(t[:-1], u, where="post", color=color, ls=ls)
    axes[3].set(xlabel="时间 / s", xlim=(0, 1.2))
    legend(f, axes[0], 3)
    return f


def limit(plt, runs, outputs, T, bound):
    f, axes = plt.subplots(3, figsize=(8.6, 8.9))
    f.subplots_adjust(left=.15, right=.95, top=.91, bottom=.10, hspace=.58)
    for ax in axes:
        axes_style(ax)
    (x, _, u), (xc, rc, uc) = runs
    t = np.arange(len(x)) * T
    axes[0].axhline(bound, ls=":", color=GRAY, lw=1.4)
    for y, color, ls, title in [(u, GRAY, "--", "无限幅输出"),
                                (rc, BLUE, ":", "限幅运行的请求"),
                                (uc, BLUE, "-", "限幅运行的输出")]:
        axes[0].step(t[:-1]*1000, y, where="post", c=color, ls=ls, label=title,
                     marker="o" if ls=="-" else None, ms=4, mfc="white")
    axes[0].set(xlim=(0, 26), ylim=(1.41, 1.78), xlabel="时间 / ms",
                ylabel="力矩 / (N·m)", xticks=np.arange(0, 27, 2))
    axes[0].axvspan(0, 14, color=BLUE, alpha=.07)
    axes[0].text(2, 1.47, "前 7 拍削顶", color=BLUE)
    axes[0].text(20, 1.63, "上限 1.6", color=GRAY)
    legend(f, axes[0], 3)
    theta, _, n = outputs(xc-x)
    for ax, y, label in [(axes[1], theta*1000, "倾角差 / (0.001°)"),
                         (axes[2], n, "转速差 / rpm")]:
        ax.axhline(0, lw=1, color=GRAY)
        ax.plot(t, y, c=BLUE)
        ax.set(xlim=(0, .8), ylabel=label, xlabel="时间 / s")
    return f


def draw(history, results, outputs, T, bound, folder):
    if folder is not None:
        mpl.use("Agg")
        folder.mkdir(exist_ok=True, parents=True)
    import matplotlib.pyplot as plt
    available = {f.name for f in font_manager.fontManager.ttflist}
    choices = ["Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
               "PingFang SC", "SimHei", "DengXian"]
    font = next((name for name in choices if name in available), "DejaVu Sans")
    if font == "DejaVu Sans":
        print("请安装 Noto Sans CJK SC 等中文字体以显示中文。")
    mpl.rcParams.update({"font.family": [font, "DejaVu Sans"], "font.size": 12,
                         "mathtext.fontset": "stix", "lines.linewidth": 2.5,
                         "axes.labelcolor": INK, "axes.titlecolor": INK,
                         "text.color": INK, "xtick.color": INK, "ytick.color": INK,
                         "figure.facecolor": "white", "axes.facecolor": "white"})
    figures = {"parabola": parabola(plt), "directions": directions(plt),
               "contours": contours(plt), "horizon": horizon(plt, history[0]),
               "weights": weights(plt, results, outputs, T),
               "limit": limit(plt, results[1.0], outputs, T, bound),
               "projection": projections(plt)}
    if folder is None:
        plt.show()
    else:
        for name, fig in figures.items():
            path = folder / f"ch06_{name}.png"
            fig.savefig(path, dpi=150, facecolor="white")
            print(path)
            plt.close(fig)
