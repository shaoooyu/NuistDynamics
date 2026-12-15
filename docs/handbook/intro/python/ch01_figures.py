"""重绘第一章三张图。只读取公开 RF2 片段。"""
from pathlib import Path

import numpy as np
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle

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


def bike():
    f, a = plate(67)
    label(a, 28, 62, "侧视   ·   车头向右", size=17)
    label(a, 78, 62, "后视   ·   向前看", size=17)
    a.plot([56, 56], [15, 64], c=GRID, lw=1)
    for x, name in [(14, "后轮"), (43, "前轮")]:
        a.add_patch(Circle((x, 28), 9, ec=INK, fc="white", lw=3))
        a.add_patch(Circle((x, 28), 8, ec=GRID, fc="none", lw=1))
        for angle in np.linspace(0, np.pi, 6, endpoint=False):
            a.plot(x+np.array([-8, 8])*np.cos(angle), 28+np.array([-8, 8])*np.sin(angle),
                   c=GRID, lw=.9)
        a.plot(x, 28, "o", ms=7, c=INK)
        # 自行车向画面右方滚动，顶部轮缘也向右运动。
        t = np.linspace(2.8, 1.77, 32) if x == 14 else np.linspace(1.55, .48, 32)
        xx, yy = x+10.7*np.cos(t), 28+10.7*np.sin(t)
        a.plot(xx[:-3], yy[:-3], c=BLUE, lw=1.7)
        arrow(a, (xx[-5], yy[-5]), (xx[-1], yy[-1]), BLUE, 1.7)
        label(a, x, 15.7, name)
    a.plot([14, 22, 25, 14, 25, 39, 22], [28, 38, 26, 28, 26, 39, 38],
           color=BLUE, lw=3, solid_joinstyle="round")
    a.plot([43, 38, 42], [28, 43, 44], c=INK, lw=2.8)
    a.plot([22, 21], [38, 42], c=INK)
    a.plot([18.6, 24], [42, 42], c=INK, lw=4)
    label(a, 11, 49, "后视方向", BLUE)
    arrow(a, (6, 45.5), (16, 45.5), BLUE)
    label(a, 42, 51, "前进", BLUE)
    arrow(a, (34, 48), (49, 48), BLUE)
    label(a, 29.5, 42.5, "车架", BLUE)
    a.plot([14, 43], [19, 19], "o--", c=TEAL, ms=5)
    label(a, 28, 15.7, "接地线", TEAL)
    a.add_patch(Rectangle((26, 27.6), 3, 8.8, facecolor="#dcefeb", ec=TEAL, lw=2))
    a.plot([22, 33], [32, 32], "-.", c=TEAL)
    label(a, 31.5, 23.5, "飞轮轴", TEAL, 14)
    a.plot([31.5, 31.5], [26, 32], c=TEAL, lw=1)
    a.plot([62, 94], [19, 19], c=GRAY, lw=1.5)
    a.plot([77, 77], [19, 47], c=INK, lw=4)
    a.plot([73, 81], [47, 47], c=INK, lw=4)
    a.add_patch(Circle((77, 35), 7.3, fc="#e4f3ef", ec=TEAL, lw=2.5))
    a.add_patch(Circle((77, 35), 5.9, fc="white", ec=TEAL))
    for y in (19, 35):
        a.plot(77, y, "o", mec=INK, mfc="white", ms=12, mew=1.5)
        a.plot(77, y, "x", c=INK, ms=7)
    label(a, 65, 35, "飞轮", TEAL)
    label(a, 91, 35, "飞轮轴", TEAL, 14)
    a.plot([78.4, 86], [35, 35], color=TEAL, lw=1)
    a.plot([71, 83], [24, 24], "o-", color=BLUE, lw=3, ms=5)
    label(a, 90, 24, "车轮轴", BLUE, 14)
    label(a, 77, 15.7, "接地线投影", TEAL)
    t = np.linspace(1.32, .61, 30)
    x, y = 77+33*np.cos(t), 19+33*np.sin(t)
    a.plot(x[:13], y[:13], c=RED)
    arrow(a, (x[11], y[11]), (x[15], y[15]), RED)
    label(a, 91, 54, "右倾为正", RED, 13)
    a.plot([3, 97], [12, 12], color=GRID, lw=1)
    label(a, 50, 8, "车轮轴横穿车架，飞轮轴沿车身前后方向。", INK, 15)
    label(a, 50, 3, r"后视图中的 $\otimes$ 表示指向纸内。", GRAY, 13)
    return f


def loop():
    f, a = plate(50)
    for x, y, title, note in [(17, 39, "姿态与轮速传感器", "读出运动"),
                               (48, 39, "主控", "估计姿态，比较参考"),
                               (81, 39, "驱动与电机", "调节电流"),
                               (81, 16, "飞轮与车架", "受到方向相反的力矩"),
                               (17, 16, "运动改变", "角度、转速随之改变")]:
        label(a, x, y+2.3, title, INK, 14)
        label(a, x, y-2.4, note, GRAY, 11.5)
    for x, y, end, s in [(29, 39, 39, "测量"), (58, 39, 70, "请求")]:
        arrow(a, (x, y), (end, y), BLUE)
        label(a, (x+end)/2, y+3.5, s, BLUE, 12)
    arrow(a, (17, 22), (17, 33), BLUE)
    label(a, 25, 27, "再测一次", BLUE, 12)
    arrow(a, (81, 33), (81, 22), RED, 3.8)
    label(a, 89, 27, "力矩", RED)
    arrow(a, (68, 17), (30, 17), RED, 3.8)
    label(a, 49, 13, "改变转动", RED)
    label(a, 48, 26.5, "电池", TEAL)
    arrow(a, (53, 26.5), (72, 34.5), TEAL, 2, "--")
    label(a, 63, 26, "供能", TEAL, 12)
    a.plot([4, 96], [8, 8], color=GRID, lw=1)
    for x, desc, c, lw, ls in [(7, "信息", BLUE, 2, "-"), (38, "机械作用", RED, 3.8, "-"),
                                (69, "电能", TEAL, 2, "--")]:
        arrow(a, (x, 4), (x+10, 4), c, lw, ls)
        label(a, x+18, 4, desc, c, 12)
    return f


def record(folder):
    data = np.genfromtxt(folder/"RF2.csv.gz", names=True, delimiter=",",
                         usecols=("k", "n_rpm", "theta_deg", "ref_deg", "u_nm"))
    k = data["k"].astype(int)
    n = data["n_rpm"]
    events = []
    for left, right in [(80, 95), (138, 150)]:
        mask = (k >= left*500) & (k < right*500) & (abs(data["u_nm"]) > .12)
        start = k[np.flatnonzero(mask)[0]]
        indices = np.flatnonzero((k >= start-1000) & (k < start+4000))
        peak = indices[np.nanargmax(abs(n[indices]))]
        events.append((start/500, k[peak]/500, n[peak]))
    print(events)
    f, (top, bottom) = plt.subplots(2, sharex=True, figsize=(9.4, 6.1))
    f.subplots_adjust(left=.135, right=.969, top=.84, bottom=.12, hspace=.18)
    on, off = events[0][0], events[1][0]
    for a in (top, bottom):
        a.grid(color=GRID, lw=.75)
        a.axvspan(on, off, color="#e4f3ef")
        for t in (on, off):
            a.axvline(t, ls="--", lw=1.4, c=GRAY)
        a.spines[["top", "right"]].set_visible(False)
    for t, name in [(on, "加载响应"), (off, "撤载响应"), ((on+off)/2, "持续持载")]:
        top.text(t, 1.06, name, transform=top.get_xaxis_transform(), ha="center", color=TEAL)
    # 每列独立绘点。没有记录的拍与字段均不插值。
    top.plot(k/500, data["theta_deg"], ".", c=BLUE, ms=3, label="估计倾角")
    top.plot(k/500, data["ref_deg"], "x", c=RED, ms=2.5, mew=.6, label="已用参考")
    top.set(ylabel="角度 / °", ylim=(-1.25, .08))
    f.legend(loc="upper center", ncol=2, markerscale=3, frameon=False)
    bottom.plot(k/500, n, ".", c=BLUE, ms=3)
    for _, t, peak in events:
        bottom.plot(t, peak, "o", mfc="white", mec=BLUE, mew=2)
        dx = 10 if peak > 0 else -10
        label(bottom, t+dx, peak, f"{peak:+.1f} rpm", BLUE, 12)
    bottom.set(ylabel="相对转速 / rpm", xlim=(75, 159), ylim=(-800, 800),
               xlabel="RF2 记录时间 / s")
    return f


if __name__ == "__main__":
    style()
    intro = Path(__file__).resolve().parents[1]
    out = intro/"figures"
    out.mkdir(exist_ok=True)
    for name, fig in [("bike", bike()), ("loop", loop()),
                      ("rf2", record(intro.parent/"public-data"/"timeseries"))]:
        path = out/f"ch01_{name}.png"
        fig.savefig(path, dpi=150)
        print(path)
        plt.close(fig)
