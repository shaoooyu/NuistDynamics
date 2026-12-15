"""第八章插图。由 ch08_measure.py 提供数据。"""
from ch08_measure import T, Observer, lowpass, response, group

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


def record(log):
    t, y, est, warn = log
    f, (a, b) = chart(["相对角度 / °", "警告位"], 5.3)
    gaps = np.flatnonzero(np.diff(t)>1.5*T)+1
    for ax, values, color, ls, title in [(a, est, BLUE, "-", "主控估计角"),
                                          (a, y, TEAL, "--", "模块角"),
                                          (b, warn, RED, "-", "警告")]:
        ax.plot(np.insert(t, gaps, np.nan), np.insert(values, gaps, np.nan),
                color=color, ls=ls, lw=1.5, label=title)
        ax.scatter(t, values, c=color, s=.6)
    legend(a)
    first = t[np.flatnonzero(warn)[0]]
    for ax in (a, b):
        ax.axvline(first, color=RED, ls=":", lw=1.5)
    b.set(yticks=[0, 1], ylim=(-.15, 1.15), xlabel="J2 记录时间 / s")
    b.text(first+.5, .53, f"{first:.3f} s 首次可见", color=RED)
    return f


def axes_map():
    f, ax = plate(45)
    label(ax, 50, 41, "车尾看向车头    近直立的单轴对应关系", BLUE, 15)
    ax.plot([3, 38], [8, 8], color=INK)
    ax.plot([18, 18], [8, 36], ":", color=GRAY)
    ax.plot([18, 26], [8, 34], color=BLUE, lw=5)
    ax.plot(18, 8, "o", color=INK)
    ang = np.linspace(0, .74, 60)
    x, y = 18+17*np.sin(ang), 8+17*np.cos(ang)
    ax.plot(x, y, color=RED)
    arrow(ax, (x[-4], y[-4]), (x[-1], y[-1]), RED)
    label(ax, 33, 26, "正横滚", RED)
    label(ax, 19, 4, "纵轴指向纸内", GRAY)
    label(ax, 54, 32, "模块字段", BLUE)
    label(ax, 86, 32, "车身量", TEAL)
    for h, left, right in [(24, r"Pitch    eul[1]", r"倾角  $y$"),
                           (14, r"X 轴    −gyr[0]", r"速率  $q_m$")]:
        label(ax, 54, h, left)
        arrow(ax, (66, h), (77, h), TEAL)
        label(ax, 86, h, right)
    label(ax, 70, 5, r"两项分别乘 $\pi/180$，换成 rad 和 rad/s", GRAY, 12)
    return f


def timers():
    f, axes = chart(["计时 / s", "计时 / s"], 6.4)
    t = np.arange(5501)*T
    for ax, moment in zip(axes, (-1, 3750)):
        o = Observer()
        data = []
        for k in range(len(t)):
            o.update(k, 0., .5 if k==moment else 0.)
            data.append([o.hold*T, o.quiet*T, o.weak])
        h, q, weak = np.array(data).T
        ax.plot(t, h, color=BLUE, label="角度保持")
        ax.plot(t, q, "--", color=TEAL, label="连续安静")
        start = t[np.flatnonzero(weak)[0]]
        ax.axvspan(start, t[-1], color=TEAL, alpha=.09)
        ax.axvline(start, color=RED, ls=":")
        ax.text(start-.18, 4.4, f"{start:g} s 开始弱回靠", color=RED, ha="right")
        ax.set(ylim=(-.3, 8.6), yticks=[0, 2, 4, 6, 8])
    axes[1].text(7.2, .6, "7.5 s 运动一次", ha="right")
    legend(axes[0])
    axes[1].set_xlabel("从最后一次新角算起 / s")
    return f


def drift_plot(synthetic):
    t, y = synthetic
    f, (a, b) = chart(["估计误差 / °", "估计误差 / °"], 6.3, False)
    for col, title, color, ls in [(3, "纯积分", INK, ":"), (2, "长保持", RED, "-"),
                                  (1, "每十拍", TEAL, "--"), (0, "每拍", BLUE, "-.")]:
        a.plot(t, y[:, col], color=color, ls=ls, label=title)
    legend(a, 4)
    a.set_xlabel("时间 / s")
    a.axvline(8, ls=":", color=GRAY, lw=1)
    b.plot(t[4000:], y[4000:, 2], color=RED)
    b.ticklabel_format(useOffset=False, style="plain")
    b.set_title("仅放大长保持组，纵轴从 0.01274° 附近开始", fontsize=12)
    return f


def steps():
    f, axes = chart(["速率 / (°/s)", "速率 / (°/s)"], 6., False)
    for ax, x in zip(axes, (np.tile([1., 3.], 11), np.r_[0., np.ones(50)])):
        t = np.arange(len(x))*2
        ax.plot(t, x, "o:", color=GRAY, ms=4, label="输入样点")
        ax.plot(t[1:], (x[1:]+x[:-1])/2, "s-.", color=INK, ms=4, label="两点平均")
        ax.plot(t, lowpass(x), color=BLUE, label="LP8")
        ax.plot(t, lowpass(x, 6), "--", color=RED, label="LP6")
        ax.set_xlabel("时间 / ms")
    legend(axes[0], 4)
    return f


def waves_plot(signals):
    f, axes = chart(["速率 / (°/s)"]*3, 7.2)
    for ax, (freq, (t, x, y, _)) in zip(axes, signals.items()):
        ax.plot(t-1, x, "--", color=GRAY, label="输入")
        ax.plot(t-1, y, color=BLUE, label="LP8 输出")
        ax.set_title(f"{freq} Hz", fontsize=12, loc="left")
        ax.set(xlim=(0, .5), ylim=(-1.12, 1.12))
    axes[0].legend(loc="lower right", bbox_to_anchor=(1, 1), ncol=2, frameon=False)
    axes[-1].set_xlabel("从 1 s 算起 / s")
    return f


def peak(signals):
    freq = 8
    t, x, y, ratio = signals[freq]
    f, ax = plt.subplots(figsize=(9.4, 4.7), layout="constrained")
    decorate(ax)
    t_ms = np.linspace(0, 125, 801)
    for values, z, name, color, ls in [(x, 1, "输入", GRAY, "--"),
                                       (y, ratio, "输出", BLUE, "-")]:
        smooth = abs(z)*np.sin(2*np.pi*freq*t_ms/1000+np.angle(z))
        ax.plot(t_ms, smooth, ls=ls, color=color, label=name)
        ax.plot((t-1)*1000, values, "o", color=color, ms=3.5)
    left = 250/freq
    lag = -1000*np.angle(ratio)/(2*np.pi*freq)
    ax.vlines([left, left+lag], [1, abs(ratio)], 1.31, colors=GRAY, linestyles=":")
    ax.hlines(abs(ratio), 0, left+lag, ls=":", color=BLUE)
    arrow(ax, (left, 1.24), (left+lag, 1.24), RED, head="<->")
    ax.text(left+lag+.8, 1.2, f"{lag:.3f} ms", color=RED)
    ax.text(1, .77, f"{abs(ratio):.4f}", color=BLUE)
    ax.set(xlim=(0, 125), ylim=(-1.1, 1.43), ylabel="速率 / (°/s)", xlabel="从 1 s 算起 / ms")
    legend(ax)
    return f


def frequency(signals):
    f, (a, b, c) = chart(["幅比", "相角 / °", "延迟 / ms"], 9.1)
    f.set_figwidth(7.6)
    hz = np.geomspace(.5, 200, 501)
    gain = response(hz)
    phase = np.unwrap(np.angle(gain))
    a.semilogx(hz, abs(gain), color=BLUE)
    b.semilogx(hz, np.degrees(phase), color=BLUE)
    c.semilogx(hz, -1000*phase/(2*np.pi*hz), color=BLUE, label="相位延迟")
    c.semilogx(hz, 1000*group(hz), "--", color=RED, label="群延迟")
    for freq, (_, _, _, ratio) in signals.items():
        a.plot(freq, abs(ratio), "o", color=RED)
        b.plot(freq, np.angle(ratio, deg=True), "o", color=RED)
    for ax in (a, b, c):
        ax.axvline(8, ls=":", color=GRAY, lw=1.5)
    a.text(9, .77, "8 Hz    0.7071", color=RED)
    b.text(9, -38, "−45°", color=RED)
    phase_ms = -1000*np.angle(response(8.))/(2*np.pi*8)
    group_ms = 1000*group(8.)
    for value, col, offset in [(phase_ms,BLUE,(20,5)), (group_ms,RED,(-105,-24))]:
        c.plot(8,value,"o",ms=7,color=col)
        c.annotate(f"{value:.3f} ms",(8,value),xytext=offset,textcoords="offset points",
                   color=col,arrowprops=dict(arrowstyle="-",color=col))
    c.legend(loc="upper right", frameon=False)
    ticks = [.5, 1, 2, 4, 8, 20, 50, 100, 200]
    c.set(xticks=ticks, xticklabels=[str(x) for x in ticks], xlabel="频率 / Hz")
    return f



def counts(enc):
    t, _, pairs = enc
    f, (a, b) = chart(["位置 / 计数", "差分转速 / rpm"], 5.8)
    pos, diff, slow, _ = pairs[1]
    sl = (t>=.1) & (t<=.112)
    tx = (t[sl]-.1)*1000
    a.plot(tx, pairs[0][0][sl], "--", color=GRAY, label="连续位置")
    a.step(tx, pos[sl], "o-", where="post", color=BLUE, ms=5, label="整格位置")
    a.plot(tx, slow[0][sl], "x:", color=RED, label="预测位置（150）")
    legend(a, 3)
    b.vlines(tx, 0, diff[sl], color=BLUE, lw=2)
    b.plot(tx, diff[sl], "o", color=BLUE, ms=5)
    b.axhline(4, color=GRAY, ls="--", label="实际匀速 4 rpm")
    legend(b)
    b.set(xlabel="从 0.1 s 起步算起 / ms", xlim=(-.1, 12.1), ylim=(-.6, 16))
    return f


def tracking(enc):
    t, instant, pairs = enc
    f, axes = chart(["转速 / rpm"]*3, 9.5, False)
    f.set_figwidth(8.3)
    for ax, pair, limits, title in zip(axes, (pairs[0], pairs[1], pairs[1]),
            ((.09, .18), (.3, .32), (.5, .75)),
            ("连续位置，开始转动", "整数位置，放大匀速段", "整数位置，叠加正弦")):
        ax.plot(t, instant, ":", color=INK, label="端点瞬时速度")
        ax.plot(t, pair[2][1], color=BLUE, label=r"$B=150$ s$^{-1}$")
        ax.plot(t, pair[3][1], "--", color=RED, label=r"$B=400$ s$^{-1}$")
        ax.set(xlim=limits, xlabel="时间 / s")
        ax.set_title(title, loc="left", fontsize=11)
    axes[0].legend(loc="lower right", bbox_to_anchor=(1, 1), ncol=3, frameon=False, fontsize=10)
    axes[1].set_xticks(np.linspace(.3, .32, 5))
    axes[1].set_ylim(3.55, 4.45)
    return f


def timeline():
    f, ax = plate(55)
    label(ax, 50, 51, "轮速先写入邮箱，何时参与平衡计算？", INK, 16)
    for x, title in [(13, "本拍开始前"), (39, "本拍平衡计算"),
                     (65, "本拍电机任务"), (89, "下拍平衡计算")]:
        label(ax, x, 44, title, INK, 13)
    arrow(ax, (2, 40), (98, 40), GRAY)
    for x in (26, 52, 78):
        ax.plot([x, x], [9, 40], ":", color=GRAY if x==78 else GRID)
    label(ax, 13, 33, "旧轮速已发布", BLUE, 14)
    arrow(ax, (23, 33), (30, 33), BLUE)
    label(ax, 39, 33, "读取旧轮速", BLUE)
    label(ax, 39, 28, r"与本拍 $q_m$ 相加", BLUE, 12)
    label(ax, 13, 18, "新反馈", TEAL, 14)
    label(ax, 13, 13, "已写入软件邮箱", TEAL, 12)
    arrow(ax, (21, 18), (56, 18), TEAL)
    label(ax, 39, 21.5, "暂存，尚未发布", TEAL, 13)
    label(ax, 65, 18, "取出并检查", TEAL)
    arrow(ax, (65, 21), (65, 30), TEAL)
    label(ax, 65, 33, "发布新轮速", TEAL)
    arrow(ax, (73, 33), (81, 33), TEAL, ls="--")
    label(ax, 89, 33, "首次使用", TEAL, 15)
    label(ax, 89, 28, "新轮速", TEAL)
    label(ax, 50, 5, "主控周期 2 ms   ·   编码器约每 0.5 ms 测速   ·   示意间距不按比例", GRAY, 13)
    return f


def draw(log, synthetic, signals, enc, rows):
    style()
    return {"ch08_j2": record(log), "ch08_axes": axes_map(), "ch08_timers": timers(),
            "ch08_drift": drift_plot(synthetic), "ch08_step": steps(),
            "ch08_waves": waves_plot(signals), "ch08_peak": peak(signals),
            "ch08_response": frequency(signals), "ch08_counts": counts(enc),
            "ch08_tracking": tracking(enc), "ch08_timing": timeline()}
