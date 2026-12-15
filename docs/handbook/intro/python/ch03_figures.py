"""第三章插图。由 ch03_wheel.py 调用，计算与绘图分开。"""
import numpy as np
import matplotlib as mpl
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch

INK, BLUE, TEAL = "#182f44", "#1264ae", "#007767"
RED, GRAY, PALE = "#bc481c", "#536b7d", "#e6eef5"
STYLE = [(GRAY, ":"), (BLUE, "--"), (RED, "-")]
WIDTH = 9.4


def plate(plt, height):
    f = plt.figure(figsize=(WIDTH, WIDTH * height / 100))
    ax = f.add_axes([0, 0, 1, 1], xlim=(0, 100), ylim=(0, height), aspect="equal")
    ax.set_axis_off()
    return f, ax


def label(ax, x, y, s, color=INK, size=13, **kw):
    ax.text(x, y, s, color=color, ha="center", va="center", fontsize=size, **kw)


def sweep(ax, x, y, radius, start, end, color):
    a = np.deg2rad(np.linspace(start, end, 100))
    xx, yy = x + radius*np.cos(a), y + radius*np.sin(a)
    ax.plot(xx[:-3], yy[:-3], c=color, lw=2.5)
    ax.add_patch(FancyArrowPatch((xx[-6], yy[-6]), (xx[-1], yy[-1]),
                                 arrowstyle="-|>", color=color, lw=2.5,
                                 mutation_scale=18, shrinkA=0, shrinkB=0))


def reaction(plt):
    f, ax = plate(plt, 52)
    label(ax, 50, 48.7, "从车尾看向车头　·　顺时针为正　·　轴线指向纸内", size=14)
    ax.plot([3, 97], [45.5]*2, c="#bccddb", lw=1)
    for x, name, sign, c in [(25, "飞轮与转子", "+u", BLUE), (75, "定子与车架", "-u", TEAL)]:
        y = 25.5
        label(ax, x, 41.7, name + "    $" + sign + "$", c, 16, weight="bold")
        if x < 50:
            ax.add_patch(Circle((x, y), 9, ec=BLUE, fc="#d8eafa", lw=2))
            ax.add_patch(Circle((x, y), 6.5, ec=BLUE, fc="white", lw=1.5))
            ax.plot([x, x], [y+2, y+9], color=BLUE, lw=3)
            sweep(ax, x, y, 11.5, 158, -49, c)
        else:
            for dx in (-9, 9):
                ax.plot([x, x+dx], [y, y-10], lw=8, c=TEAL, solid_capstyle="round")
            ax.plot([x-9, x+9], [y-10]*2, c=TEAL, lw=3)
            ax.add_patch(Circle((x, y), 7, ec=TEAL, fc="#d6eeea", lw=2))
            sweep(ax, x, y, 11.5, 20, 190, c)
        ax.add_patch(Circle((x, y), 2, fc="white", ec=INK, lw=1.6, zorder=5))
        label(ax, x, y, r"$\times$", size=16, zorder=6)
    ax.plot([50, 50], [12, 43], c="#ccd8e3", lw=1)
    label(ax, 25, 8.7, "轮受顺时针力矩", BLUE, 15)
    label(ax, 75, 8.7, "车架受逆时针力矩", TEAL, 15)
    label(ax, 50, 3.4, r"同一只飞轮   ·   地面看 $\Omega$，车架看 $r=\Omega-q$", INK, 14)
    return f


def inertia(plt):
    f, ax = plate(plt, 48)
    label(ax, 25, 44.5, "轴心随车身移动", TEAL, 15, weight="bold")
    label(ax, 75, 44.5, "轮绕轴心自旋", BLUE, 15, weight="bold")
    ax.plot([50, 50], [5, 45], c="#ccd8e3", lw=1)
    x, y = 14, 10
    rho = 24
    ang = np.deg2rad(32)
    a, b = x + rho*np.sin(ang), y + rho*np.cos(ang)
    phi = np.deg2rad(np.linspace(0, 53, 71))
    ax.plot(x+rho*np.sin(phi), y+rho*np.cos(phi), "--", color=TEAL)
    ax.plot([x,x], [y, y+rho], ":", c=GRAY, lw=1.5)
    ax.plot([x, a], [y, b], c=INK, lw=3)
    ax.add_patch(Circle((a, b), 6.7, ec=TEAL, fc="#e1f4f1", lw=1.7, alpha=.85))
    ax.plot([x,a], [y,b], "o", c=INK, ms=6)
    ax.plot([5, 43], [y,y], c=GRAY, lw=1, zorder=0)
    sweep(ax, x, y, 9, 90, 58, TEAL)
    label(ax, 17.2, 31, r"$m_f$", TEAL, 16)
    label(ax, 24, 21, r"$\rho$", size=17)
    label(ax, 16, 22.5, "$q$", TEAL, 16)
    label(ax, 37, 36, "轴心", size=12)
    ax.plot([34, a], [35,b], c=INK, lw=1)
    label(ax, 14, 6, "接地线的投影", size=12)
    label(ax, 35.5, 15.5, r"$m_f\rho^2$", TEAL, 17)
    ax.add_patch(Circle((75, 25), 11, ec=BLUE, fc="#e1effa", lw=2))
    ax.plot(75, 25, "o", c=INK)
    ax.plot([75, 86], [25,25], c=INK, lw=1.5)
    label(ax, 80.5, 27, "$R$", size=14)
    label(ax, 75, 20, "$W$", BLUE, 18)
    sweep(ax, 75, 25, 14, 156, -25, BLUE)
    label(ax, 92, 29, r"$\Omega$", BLUE, 17)
    label(ax, 75, 8, r"均匀圆盘　$W=m_f R^2/2$", size=14)
    return f


def chart(plt, height, rows=2, top=.87, bottom=.105, gap=.38):
    fig, axes = plt.subplots(rows, 1, figsize=(WIDTH, height))
    fig.subplots_adjust(left=.123, right=.961, bottom=bottom, top=top, hspace=gap)
    for ax in axes:
        ax.grid(True, color="#d7e1eb", lw=.85)
        ax.set_axisbelow(True)
        ax.tick_params(length=3, pad=5)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color("#8aa0b1")
    return fig, axes


def legend(f, ax, y=.99):
    f.legend(*ax.get_legend_handles_labels(), loc="upper center", ncol=3,
             frameon=False, bbox_to_anchor=(.54, y), columnspacing=1.5, handlelength=2.6)


def loaded(ax):
    ax.axvspan(0, 150, color="#f9f1df", zorder=-2)
    ax.axvline(150, c=GRAY, lw=1.2, ls="--")
    ax.set(xlim=(0,400), xticks=np.arange(0,401,50))


def motion(plt, m):
    f, axes = chart(plt, 7.1, 3, top=.896, gap=.32)
    for u,(c,style) in zip((0, 1, m.U), STYLE):
        t, theta, q, omega = m.pulse(u, .15, .4)
        for ax, values in zip(axes, [theta/m.DEG, q/m.DEG, m.rpm(q, omega)]):
            ax.plot(t*1000, values, c=c, ls=style, label=f"{u:.1f} N·m")
    for ax, name in zip(axes, ["倾角  θ / °", "角速度  q / (°/s)", "相对转速  n / rpm"]):
        loaded(ax)
        ax.set_ylabel(name)
    axes[0].annotate("撤矩", (150, 2.25), (105, 2.2), arrowprops=dict(arrowstyle="->", color=GRAY))
    axes[1].axhline(0, color=INK, lw=.9)
    axes[2].set_xlabel("时间 / ms")
    legend(f, axes[0])
    return f


def exchange(plt, m):
    f, axes = chart(plt, 6.0, top=.83, gap=.45, bottom=.13)
    for ax, g, title in zip(axes, [m.G,0], ["有重力矩", "移去全部外矩"]):
        t, theta, q, omega = m.pulse(m.U, .15, .4, g=g)
        for y, name, c, ls in [(m.J*q, r"车身  $Jq$", TEAL, "--"),
                                (m.W*omega, r"飞轮  $W\Omega$", BLUE, "-."),
                                (m.J*q+m.W*omega, "整车  $H$", RED, "-")]:
            ax.plot(t*1000, y, color=c, ls=ls, label=name)
        loaded(ax)
        ax.set_title(title, loc="left", pad=8, weight="bold")
        ax.set_ylabel("角动量 / (N·m·s)")
    # 圆圈按独立积分得到的外角冲量绘制。
    t, th, _, _ = m.pulse(m.U, .15, .4)
    integral = np.cumsum((th[:-1]+th[1:])*np.diff(t)*m.G/2)
    axes[0].plot(t[1::10]*1000, integral[::10], "o", mec=RED, mfc="white", ms=5)
    axes[0].text(198, .055, "空心点为外角冲量", color=RED)
    axes[1].set_xlabel("时间 / ms")
    legend(f, axes[0])
    return f


def reserve(plt, m):
    f, axes = plt.subplots(3, 1, figsize=(WIDTH, 6.9), height_ratios=[.48,1,1])
    f.subplots_adjust(left=.14, right=.947, bottom=.104, top=.974, hspace=.31)
    bar = axes[0]
    bar.set(xlim=(-3300,3300), ylim=(-1,1))
    bar.axis("off")
    for x, s in [(-3000,"−3000"),(0,"0"),(2700,"+2700 rpm")]:
        label(bar, x, -.57, s)
        bar.plot(x,0,"o",color=INK,ms=5)
    bar.plot([-3000,2700], [0,0], color=TEAL, lw=6, zorder=0)
    bar.plot([2700,3000], [0,0], color=RED, lw=6, zorder=0)
    label(bar,-1050,.55,"负向可用 5700 rpm", TEAL)
    bar.annotate("正向 300 rpm", (2860,.02), (1670,.54), color=RED, ha="center",
                 arrowprops=dict(arrowstyle="->", color=RED))
    hit, star = m.limit_time(), m.release_time()
    for ax in axes[1:]:
        ax.set_xlim(0,260)
        ax.grid(True, color="#d7e1eb")
        ax.axvspan(hit*1000,260, color="#fcf0e7")
        ax.axvline(hit*1000,color=RED, ls=":",lw=1.6)
        ax.axvline(star*1000,color=GRAY, ls=":",lw=1.6)
        for s in ax.spines.values():
            s.set_color("#a6b7c6")
    for start, end, style in [(0,hit,"-"),(hit,star,"--")]:
        t, n, xi = m.high_speed(start,end)
        axes[1].plot(t*1000,n, style, color=BLUE)
        axes[2].plot(t*1000,xi, style, color=TEAL)
    axes[1].axhline(m.LIMIT, color=RED, lw=1.5)
    axes[1].plot(hit*1000, m.LIMIT, "o", color=RED, ms=9)
    axes[1].text(8,3035,"3000 rpm 上界",color=RED)
    axes[1].text(162,2810,f"{hit*1000:.3f} ms 触限",ha="right",color=RED)
    axes[1].text(204,2810,"假想延拓",ha="center",color=GRAY)
    axes[1].set_ylabel("相对转速 / rpm")
    axes[2].plot(star*1000,0, "o", mec=TEAL, mfc="white",ms=9)
    axes[2].text(205,.72,f"{star*1000:.3f} ms\n发散分量归零",ha="center",color=TEAL)
    axes[2].set(xlabel="时间 / ms", ylabel="发散分量  ξ / °", ylim=(-.08,1.05))
    return f


def timing(plt, m):
    f, axes = chart(plt, 6.3, top=.88, gap=.43, bottom=.12)
    star = m.release_time()
    for shift, color, ls, marker, name in [(-.01, RED,"--","^","提前 10 ms"),
                                           (0,TEAL,"-","o","理想时刻"),
                                           (.01,BLUE,"-.","s","推迟 10 ms")]:
        off = star + shift
        t, theta, q, omega = m.pulse(m.U, off, .9)
        k = np.searchsorted(t, off)
        for ax,y in zip(axes,[theta/m.DEG,(theta+q/m.LAM)/m.DEG]):
            ax.plot(t[k:]*1000,y[k:],ls, color=color, label=name)
            ax.plot(off*1000,y[k],marker, color=color, ms=8, zorder=5)
    for ax in axes:
        ax.axhline(0, color=INK, lw=.9)
    # 三条轨迹共用的施矩段经过各自准确的分支点，黑线在标记下方。
    stops = [star-.01, star, star+.01]
    t = np.unique(np.append(np.arange(0, stops[-1], m.DT), stops))
    theta, q, _ = np.array([m.exact_step(m.initial(), s, m.U) for s in t]).T
    axes[0].plot(t*1000, theta/m.DEG, color=INK, lw=1.7, zorder=3)
    axes[0].set(xlim=(0,900), ylim=(-.61,1.09), ylabel="倾角  θ / °", xlabel="时间 / ms")
    axes[0].annotate("理想撤矩时仍倾斜 0.673°", (star*1000,.673), (395,.79),
                     arrowprops=dict(arrowstyle="->",color=INK))
    axes[1].plot(t*1000,(theta+q/m.LAM)/m.DEG, color=INK, lw=1.7, zorder=3)
    axes[1].set(ylim=(-.11,.12), xlim=(225,300), ylabel="发散分量  ξ / °",
                xlabel="撤矩附近的时间 / ms")
    axes[1].set_xticks([225, 233,243,253,265,280,300])
    axes[1].text(263,.025,"圆点处撤矩后，ξ 保持为零",fontsize=11)
    legend(f, axes[0])
    return f


def draw(model, folder):
    if folder is not None:
        mpl.use("Agg")
        folder.mkdir(exist_ok=True, parents=True)
    import matplotlib.pyplot as plt
    candidates = ["Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
                  "PingFang SC", "SimHei", "DengXian"]
    available = {f.name for f in font_manager.fontManager.ttflist}
    font = next((name for name in candidates if name in available), "DejaVu Sans")
    if font == "DejaVu Sans":
        print("请安装 Noto Sans CJK SC 等中文字体以显示中文。")
    mpl.rcParams.update({"font.family": [font, "DejaVu Sans"], "font.size": 12,
                         "mathtext.fontset": "stix", "lines.linewidth": 2.5,
                         "axes.labelcolor": INK, "axes.titlecolor": INK,
                         "text.color": INK, "xtick.color": INK, "ytick.color": INK,
                         "figure.facecolor": "white", "axes.facecolor": "white"})
    figures = {"reaction": reaction(plt), "inertia": inertia(plt),
               "motion": motion(plt, model), "exchange": exchange(plt, model),
               "reserve": reserve(plt, model), "timing": timing(plt, model)}
    if folder is None:
        plt.show()
    else:
        for name, fig in figures.items():
            path = folder / f"ch03_{name}.png"
            fig.savefig(path, dpi=150, facecolor="white")
            print(path)
            plt.close(fig)
