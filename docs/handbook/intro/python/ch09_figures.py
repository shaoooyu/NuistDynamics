"""第九章原理示意与合成曲线。通过 ch09_delivery.py 运行。"""
from ch09_delivery import H, TAU, step, voltage, rl, trajectory, describe, settling
from matplotlib.patches import Circle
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



def box(ax, x, y, msg, w=24, h=8, color=BLUE):
    ax.add_patch(Rectangle((x-w/2, y-h/2), w, h, ec=color, fc="#f5f9fc", lw=1.5))
    label(ax, x, y, msg, color, 12)


def path():
    f, a = plate(47)
    for x, msg in zip((16, 50, 84), ("基础限幅与写回", "获准激励、最终限幅", "名义电流与编码")):
        box(a, x, 40, msg, 28)
    for x in (30, 64):
        arrow(a, (x, 40), (x+6, 40))
    arrow(a, (84, 36), (84, 28))
    label(a, 70, 32, "CAN 传输", GRAY, 11)
    for x, msg in zip((84, 50, 16), ("驱动采用目标", "电流调节与 PWM", "绕组电流")):
        box(a, x, 24, msg, 28, color=TEAL)
    for x in (70, 36):
        arrow(a, (x, 24), (x-6, 24))
    a.plot([22, 22, 50], [20, 16, 16], color=GRAY, ls="--")
    arrow(a, (50, 16), (50, 20), GRAY)
    label(a, 36, 13.4, "采样反馈", GRAY, 11)
    arrow(a, (10, 20), (10, 10))
    for x, msg in zip((16, 50, 84), ("电磁力矩", "计入损耗后的净矩", "角动量改变")):
        box(a, x, 6, msg, 28, color=RED)
    for x in (30, 64):
        arrow(a, (x, 6), (x+6, 6))
    return f


def exchange():
    f, a = plate(60)
    for x, txt in zip((16, 50, 84), ("G474 主控", "G431 驱动", "功率级与绕组")):
        label(a, x, 57, txt, BLUE)
        a.plot([x, x], [2, 54], ls=":", color=GRID, zorder=0)
    a.axhspan(28, 35, color="#fff0db", zorder=-1)
    for y, x, X, msg in [(50, 16, 50, "发送目标与序号"), (42, 84, 50, "ADC 采样"),
                          (35, 50, 84, "提交比较值"), (28, 84, 84, "底点装载"),
                          (21, 50, 16, "FAST 到达邮箱")]:
        if x!=X:
            arrow(a, (x, y), (X, y), TEAL)
            label(a, (x+X)/2, y+2.5, msg, TEAL, 11)
        else:
            label(a, x, y, msg, RED)
    label(a, 50, 31.5, "标记已应用", RED, 12)
    label(a, 22, 40, "旧电压仍在作用", GRAY, 11)
    label(a, 82, 17, "电流继续变化", RED)
    arrow(a, (84, 25), (84, 20), RED)
    label(a, 16, 14, "电机任务确认、发布", BLUE, 12)
    arrow(a, (16, 11), (16, 8))
    label(a, 16, 5, "下拍读取轮速", BLUE, 12)
    label(a, 65, 6, "时间向下，间距不按比例", GRAY, 11)
    return f


def clocks():
    f, a = plt.subplots(figsize=(8.2, 4.2), layout="constrained")
    decorate(a)
    for y, first, period, c in [(2, 0, 2, BLUE), (1, .125, .5, TEAL), (0, .035, H*1000, RED)]:
        t = np.arange(first, 2.001, period)
        a.hlines(y, 0, 2, color=GRID)
        a.vlines(t, y-.23, y+.23, lw=2, color=c)
    a.set(yticks=[0, 1, 2], yticklabels=["电流调节", "编码器测速", "平衡计算"],
          xlabel="相对时间 / ms", xticks=np.arange(0, 2.01, .25))
    a.set_title("主控 2 ms     编码器约 0.5 ms     电流环 50 μs", pad=15)
    return f


def field():
    f, a = plate(46)
    a.plot([50, 50], [3, 42], color=GRID)
    for x in [25, 75]:
        a.add_patch(Circle((x, 22), 14, fill=False, lw=1.5, color=GRAY))
    label(a, 25, 42, "定子三相正向轴", BLUE)
    for ang, phase in zip((0, 120, 240), "UVW"):
        v = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        origin = np.array([25, 22])
        arrow(a, origin, origin+v*13, BLUE)
        label(a, *(origin+v*17), phase, BLUE)
        a.add_patch(Circle(origin+v*14, .9, color=RED))
    label(a, 25, 2.5, "绕组轴相隔 120° 电角", GRAY, 11)
    label(a, 75, 42, "转子磁链与正交电流", BLUE)
    a.add_patch(Circle((75, 22), 6.8, color="#e7eef6"))
    for i, name in ((-1, "S"), (1, "N")):
        label(a, 75+4*i, 20, name, INK)
    arrow(a, (75, 22), (91, 22), RED)
    arrow(a, (75, 22), (75, 38), TEAL)
    label(a, 92, 20.2, r"$d$ 轴", RED, 12)
    label(a, 69, 37, r"$q$ 轴", TEAL, 12)
    a.annotate("", (80, 33), (87, 25), arrowprops=dict(arrowstyle="-|>",
               connectionstyle="arc3,rad=.24", color=GRAY, lw=1.6))
    label(a, 92, 33, "正向", GRAY, 11)
    label(a, 75, 2.5, "单对磁极原理示意", GRAY, 11)
    return f


def loop():
    f, a = plate(52)
    a.plot([10, 10, 27], [42, 45, 45], c=INK)
    a.plot([39, 49], [45, 45], c=INK)
    a.add_patch(Rectangle((27, 43), 12, 4, fill=False, ec=INK, lw=2))
    for x in (51, 55, 59, 63):
        phi = np.linspace(0, np.pi)
        a.plot(x-2*np.cos(phi), 45+2*np.sin(phi), c=INK)
    a.plot([65, 86, 86], [45, 45, 42], c=INK)
    a.plot([86, 86, 10, 10], [36, 33, 33, 36], c=INK)
    for x, txt, xx in [(10, r"$v_q$", 4), (86, r"$e_q$", 93)]:
        a.add_patch(Circle((x, 39), 3, fill=False, ec=INK, lw=2))
        label(a, xx, 39, txt, BLUE, 15)
        label(a, x+4.5, 42, "+", RED)
        label(a, x+4.5, 36, "−", RED)
    arrow(a, (16, 45), (23, 45), BLUE)
    for x, msg in [(20, r"$i_q$"), (33, r"$R_s$"), (57, r"$L_q$")]:
        label(a, x, 49.5, msg, BLUE, 14)
    label(a, 48, 38, "局部单轴电压平衡", GRAY, 12)
    for x, msg in zip((10, 36, 64, 90), ("目标", "误差与 PI", "限压与 PWM", "绕组")):
        box(a, x, 17, msg, 18 if x in (10, 90) else 22)
    for x, end in ((19, 25), (47, 53), (75, 81)):
        arrow(a, (x, 17), (end, 17))
    a.plot([10, 10, 50], [21, 27, 27], c=TEAL)
    arrow(a, (50, 27), (50, 17), TEAL)
    label(a, 30, 29.5, "电阻前馈", TEAL, 11)
    a.plot([90, 90, 36], [13, 6, 6], c=RED, ls="--")
    arrow(a, (36, 6), (36, 13), RED)
    label(a, 63, 3, "ADC 采样后与目标相减", RED, 11)
    return f


def charts(n, height, cols=1):
    f, axes = plt.subplots(n, cols, figsize=(9.4, height), layout="constrained")
    for ax in np.atleast_1d(axes):
        decorate(ax)
    return f, axes


def rl_plot():
    f, a = charts(1, 4.5)
    t = np.linspace(0, 12, 481)
    for R, L, e, c, ls, name in [
            (.015, 50, 0, BLUE, "-", "基准"),
            (.015, 25, 0, RED, "--", "电感减半"),
            (.030, 50, 0, TEAL, "-.", "电阻加倍"),
            (.015, 50, .1, GRAY, ":", "反电动势 0.10 V")]:
        a.plot(t, rl(0., .15, t*.001, R, L*1e-6, e), ls, c=c, label=name)
    a.plot(1, rl(0., .15, .001), "o", c=BLUE)
    a.text(1.4, 2.1, "1 ms，2.592 A", color=BLUE)
    a.set(xlabel="时间 / ms", ylabel="电流 / A", xlim=(0, 12), ylim=(0, 10.6))
    a.legend(loc="lower right", ncol=2, fontsize=11)
    return f


def steps():
    f, axes = charts(2, 6)
    for fall, a in enumerate(axes):
        t, y = step(bool(fall))
        goal = 1-fall
        c = RED if fall else BLUE
        ts = settling(t, y, goal)*1000
        a.axhspan(goal-.02, goal+.02, color="#bcddd7")
        a.axvline(ts, color=GRAY, ls=":")
        a.plot(t*1000, y, c=c)
        a.set(ylabel="归一化电流", xlim=(0, 10), ylim=(-.25, 1.28))
        a.text(ts+.2, .48, f"{ts:.2f} ms", color=GRAY)
        a.text(2.5, .52, "撤流，最低 −0.179" if fall else "升流，峰值 1.179", color=c)
    axes[1].set_xlabel("从参考切换处采样算起 / ms")
    return f


def pwm():
    f, a = charts(1, 5.5)
    f.set_figwidth(8)
    h, tau = H*1e6, TAU*1e6
    a.axvspan(0, tau, color="#fbeada")
    a.axvspan(tau, h, color="#dcecf8")
    a.plot([0, tau, tau+25, h], [3859, 0, 4250, 3859], color=INK)
    a.vlines([0, tau, h], 0, 4900, ls=":", color=GRAY)
    for x, txt in [(0,"采样"), (tau,"零点装载"), (h,"再采样")]:
        a.text(x, 5100, txt, ha="center")
    a.text(12, 3350, "旧比较值\n22.70 μs", ha="center", color=RED)
    a.text(36, 900, "新比较值\n27.30 μs", ha="center", color=BLUE)
    a.plot([0,tau,h],[3859,0,3859],"o",ms=7,color=INK,clip_on=False)
    a.set(xticks=[0, 10, tau, 30, 40, 50], yticks=[0, 1000, 2000, 3000, 3859, 4250],
          ylabel="定时器计数", xlabel="相对本次采样触发 / μs", ylim=(0, 5600), xlim=(-3, 53))
    return f


def margin():
    f, axes = charts(2, 6.5)
    speed = np.linspace(0, 3000, 301)
    for k, a in enumerate(axes):
        limit = [20, 24*(.8869-.0201)][k]
        for L, c, ls in [(20, TEAL, "--"), (50, BLUE, "-")]:
            a.plot(speed, voltage(speed, L*1e-6)[k+3], ls, color=c, label=f"{L} μH")
        a.axhline(limit, ls=":", color=RED, label=f"限制 {limit:.2f} V")
        a.set(xlim=(0, 3000), ylim=(0, 25), ylabel=["两轴绝对值和 / V", "最大相间跨度 / V"][k])
        a.legend(loc="upper left", ncol=3, fontsize=10, framealpha=1)
    axes[1].set_xlabel("相对转速 / rpm")
    return f


def switch(pivot, cases):
    f, axes = charts(2, 7.4)
    f.set_figwidth(7.3)
    for a, center, low in zip(axes, [150, 172], [1.32, -.07]):
        t = np.linspace(center-1, center+2, 601)
        for name, color, ls in [("理想", BLUE, "-"), ("两次晚", RED, "--"), ("少交付", TEAL, ":")]:
            _, u = trajectory(pivot, cases[name], np.maximum(t, 150))
            a.step(t, np.where(t<150, 1.6, u), where="post", c=color, ls=ls, label=name)
        a.set(xticks=np.arange(center-1, center+3), xlabel="时间 / ms",
              xlim=(t[0], t[-1]), ylim=(low, 1.64))
        a.set_ylabel("交付量 / (N·m)")
        a.set_title("降矩   ·   局部纵轴" if center==150 else "撤矩   ·   保留零点")
        a.axvspan(center,center+1,color=GRAY,alpha=.07)
    axes[0].legend(loc="lower left", ncol=3, fontsize=12, columnspacing=.7)
    return f


def release(pivot, cases):
    f, (a, b) = charts(2, 6.8)
    t, s = np.linspace(171.5, 173.5, 201), np.linspace(174, 1150, 977)
    for name, color, ls in [("理想", BLUE, "-"), ("两次晚", RED, "--"),
                            ("少交付", TEAL, "-."), ("旧速率", GRAY, ":")]:
        a.plot(t, describe(trajectory(pivot, cases[name], t)[0])[3], ls, color=color, label=name)
        b.plot(s/1000, describe(trajectory(pivot, cases[name], s)[0])[0], ls, color=color)
    a.axvline(172, c=GRAY, lw=1)
    a.axvline(173, c=GRAY, lw=1)
    a.legend(loc="lower center", bbox_to_anchor=(.5, 1), ncol=4, fontsize=11)
    a.set(xticks=[171.5, 172, 172.5, 173, 173.5], xlim=(171.5, 173.5),
          ylabel=r"发散分量 $\xi$ / °", xlabel="时间 / ms")
    b.axhline(0, c=GRAY, lw=1)
    b.set(xlabel="时间 / s", xlim=(.65, 1.15), ylim=(-.055, .26), ylabel="倾角 / °")
    return f


def projection():
    f, axes = plt.subplots(1, 2, figsize=(9.4, 4.35))
    f.subplots_adjust(left=.02, right=.98, top=.87, bottom=.16, wspace=.06)
    for ax, angle in zip(axes, (0, 90)):
        ax.set(xlim=(-1.47, 1.47), ylim=(-1.24, 1.24), aspect="equal")
        ax.axis("off")
        ax.set_title(f"电角度 {angle}°", fontsize=15)
        dirs = np.deg2rad([0, 120, 240])
        unit = np.column_stack((np.cos(dirs), np.sin(dirs)))
        for lab, v in zip("UVW", unit):
            ax.plot([0, v[0]], [0, v[1]], "--", color=GRAY, lw=1.5)
            ax.text(*(1.15*v), lab, color=GRAY, va="center", ha="center", fontsize=14)
        a = np.deg2rad(angle)
        d, q = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        for v, c in [(.76*d, BLUE), (q, RED)]:
            ax.annotate("", v, (0, 0), arrowprops=dict(arrowstyle="-|>", color=c, lw=3))
        ax.text(*(.66*d-.17*q), "d", color=BLUE, va="center", ha="center", fontsize=16)
        ax.text(*(.77*q+.10*d), "q   10 A",
                color=RED, ha="left" if not angle else "center", va="bottom", fontsize=13)
        amps = unit @ (10*q)
        ax.text(.5, -.13, "    ".join(f"{n}  {i:.2f}" for n, i in zip("UVW", amps))+"  A",
                transform=ax.transAxes, ha="center", color=INK, fontsize=12)
    return f


def draw(states, commands, cases):
    style()
    return {"ch09_path": path(), "ch09_exchange": exchange(), "ch09_clocks": clocks(),
            "ch09_projection": projection(), "ch09_field": field(), "ch09_loop": loop(), "ch09_rl": rl_plot(),
            "ch09_step": steps(), "ch09_pwm": pwm(), "ch09_margin": margin(),
            "ch09_switch": switch(states[-1], cases), "ch09_release": release(states[-1], cases)}
