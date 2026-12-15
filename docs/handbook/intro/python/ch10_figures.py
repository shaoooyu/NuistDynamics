"""第十章插图。由 ch10_load.py 传入各次计算和两份公开记录。"""
import math
import numpy as np
import matplotlib as mpl
from matplotlib import font_manager
from matplotlib.patches import Circle
from ch10_load import DEG, RPM, G, J, W, T, LOAD, BT, NAMES

INK, BLUE, TEAL = "#182f44", "#1264ae", "#007767"
RED, GRAY, GRID = "#bc481c", "#536b7d", "#d6e3ee"
PALE = "#e4f3ef"


def chart(plt, labels, height, top=.89, gap=.20):
    f, axes = plt.subplots(len(labels), sharex=True, figsize=(9.4, height))
    f.subplots_adjust(left=.141, right=.965, top=top, bottom=.76/height, hspace=gap)
    for ax, title in zip(axes, labels):
        ax.set_axisbelow(True)
        ax.grid(color=GRID, lw=.8)
        ax.set_ylabel(title)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color(GRAY)
    return f, axes


def plate(plt, h):
    f = plt.figure(figsize=(9.4, 9.4*h/100))
    ax = f.add_axes([0, 0, 1, 1], xlim=(0, 100), ylim=(0, h), aspect="equal")
    ax.axis("off")
    return f, ax


def text(ax, x, y, s, c=INK, size=13):
    ax.text(x, y, s, ha="center", va="center", color=c, fontsize=size)


def arrow(ax, start, end, c=INK, ls="-"):
    ax.annotate("", end, start, arrowprops=dict(arrowstyle="-|>", color=c,
                lw=1.9, linestyle=ls, shrinkA=0, shrinkB=0))


def balance(plt):
    f, ax = plate(plt, 56)
    for x in [33.5, 66.5]:
        ax.plot([x, x], [4, 52], lw=1, c=GRID)
    for i, x in enumerate((17, 50, 83)):
        dx = -5 if i else 0
        text(ax, x, 52, ["强制直立", "固定参考", "参考对准平衡角"][i], size=15)
        text(ax, x, 46, [r"$\theta=R=0$", r"$\theta=\beta,\ R=0$", r"$\theta=R=\beta$"][i])
        ax.plot([x-11, x+11], [19]*2, color=GRAY, lw=1.6)
        ax.plot([x, x+dx], [19, 36], color=INK, lw=4)
        ax.plot([x, x+(dx*1.34 if i==2 else 0)], [19, 42], "--", c=BLUE, lw=2)
        ax.add_patch(Circle((x, 19), .75, fc="white", ec=INK, lw=1.7, zorder=4))
        ax.add_patch(Circle((x+dx, 36), 1.24, color=INK, zorder=4))
        arrow(ax, (x+dx, 35), (x+dx, 23), TEAL)
        text(ax, x+dx-3.1, 32, "$mg$", TEAL)
        for radius, start, end, color in [(10, 69, 10, RED), (10, 112, 169, TEAL)]:
            if not i and color == TEAL:
                continue
            angle = np.deg2rad(np.linspace(start, end, 45))
            u, v = x+radius*np.cos(angle), 19+radius*np.sin(angle)
            ax.plot(u[:-4], v[:-4], c=color, lw=2)
            arrow(ax, (u[-6], v[-6]), (u[-1], v[-1]), color)
        text(ax, x+10, 29, "$+d$", RED, 15)
        text(ax, x, 14, [r"$G\sin\theta=0$", r"$G\sin\theta=-d$", r"$G\sin\theta=-d$"][i], TEAL, 15)
        text(ax, x, 7, ["持续加速", "约 +1082 rpm", "零转速"][i], BLUE, 14)
    return f


def order(plt):
    f, ax = plate(plt, 68)
    text(ax, 50, 64, r"本拍读取的测量量　$\hat\theta,\ q_m,\ \hat\Omega=r_c+q_m$　　 反馈另取 $q_f={\rm LP8}(q_m)$", size=14)
    for y in (60, 43, 26, 9):
        ax.plot([3, 97], [y]*2, lw=1, color=GRID)
    for y, title, names, row, color in [
        (51, "估计", ["三路各经两级低通", "两路速度取增量", "合成平衡角"],
         [r"$x\ \to\ x_1\ \to\ x_2$", r"$\Delta q_2/T,\ \Delta\Omega_2/T$", r"$\hat\beta_f$ 或 $\hat\beta_s$"], INK),
        (34, "本拍", ["快目标与混合", "已用参考与主反馈", "基础限幅及写回"],
         [r"$R_k,\ \hat\beta_f,\ \gamma\ \to\ F_k$", r"$R_k,\ p_k,\ F_k$", r"$p_{k+1}=u_{\rm base}$"], BLUE),
        (17, "准备下拍\n参考", ["慢估计与残差提案", "目标、限步与投影", "保存下拍偏移"],
         [r"$\hat\beta_s,\ \eta^\star$", r"$\Delta s\ \to\ \Delta s_{\rm allow}$", r"$s_{k+1}$"], TEAL)]:
        text(ax, 7, y, title, color, 11.5)
        for x, name, s in zip((23, 53, 83), names, row):
            text(ax, x, y+3, name, color)
            text(ax, x, y-3, s, size=14)
        for x in (38, 68):
            arrow(ax, (x-3,y), (x+3,y), color)
    arrow(ax, (7,47), (7,38), GRAY)
    arrow(ax, (7,30), (7,21), TEAL, "--")
    text(ax, 50, 4.5, "快、慢各用一套估计。先算快估计和命令，再算慢估计与下拍参考。", size=12)
    return f


def guard_plot(plt, case):
    raw, full, final, upper, step, part = case
    f, ax = plate(plt, 48)
    delta = -BT*step*1e6
    text(ax, 50, 44, "试移参考 −0.003° 时，两条路径同时改变请求", size=15)
    text(ax, 17, 36, "角度反馈", BLUE)
    text(ax, 50, 36, "快项变化", RED)
    text(ax, 83, 36, "完整步长合计", INK)
    for x, val, c in [(17, delta, BLUE), (50, (full-raw)*1e6-delta, RED),
                      (83, (full-raw)*1e6, INK)]:
        text(ax, x, 30.6, f"{val:+.1f} μN·m", c, 15)
    text(ax, 33.5, 31, "+", size=18)
    text(ax, 66.5, 31, "=", size=18)
    ax.plot([4,96], [26]*2, c=GRID, lw=1)
    origin, edge, end = 11, 11+78*(upper-raw)/(full-raw), 89
    ax.plot([origin,edge], [15]*2, c=TEAL, lw=5)
    ax.plot([edge,end], [15]*2, c=RED, ls="--", lw=2)
    for x, label, c in [(origin, "原请求", INK), (edge, "上界 0.524646 N·m", TEAL),
                        (end, "整步试算", RED)]:
        text(ax, x, 21, label, c)
        ax.plot([x,x],[13,17], c=c, lw=1.8)
    for x,v in [(origin,0),(edge,upper-raw),(end,full-raw)]:
        text(ax,x,10,f"{v*1e6:.1f} μN·m",size=12)
    text(ax,50,4,f"接受 {part/DEG:.8f}°，残差退回旧值",TEAL)
    return f


def filter_plot(plt, z, errors):
    f, axes = plt.subplots(2, figsize=(9.4, 5.9))
    f.subplots_adjust(left=.144, right=.96, bottom=.127, top=.87, hspace=.50)
    for ax in axes:
        ax.grid(color=GRID, lw=.8)
        ax.spines[["top","right"]].set_visible(False)
    k = np.arange(1001)
    for hz, color, ls, e in zip((.5,2), (BLUE,RED), ("--","-"), errors):
        rho = math.exp(-2*math.pi*hz*T)
        axes[0].plot(k*T, 1-(1+k*(1-rho))*rho**k, ls, c=color, label=f"每级 {hz:g} Hz")
        axes[1].plot(z["t"]-2, e, ls, c=color)
    axes[0].set(xlim=(0,2), ylabel="阶跃响应", xlabel="更新经历的时间 / s")
    axes[1].set(xlim=(0,2), ylabel="估计附加误差 / °", xlabel="加载后时间 / s")
    f.legend(loc="upper center", ncol=2, frameon=False)
    return f


def compare(plt, runs):
    f, axes = chart(plt, ["外矩 / (N·m)", "倾角 / °", "相对转速 / rpm", "命令 / (N·m)"], 10.1, .93)
    f.set_figwidth(8.2)
    for ax in axes:
        ax.axvspan(2, 14, color=PALE)
        ax.axhline(0, c=GRAY, lw=.8)
    t = runs[0]["t"]
    axes[0].step(t, runs[0]["d"], where="post", color=INK)
    axes[0].set_ylim(-.05, .42)
    text(axes[0],8,.16,"持续偏载",TEAL)
    text(axes[0],21,.16,"撤载后",GRAY)
    for z, color, ls, name in zip(runs, [GRAY, BLUE, RED], [":","--","-"], NAMES):
        axes[1].plot(t, z["theta"]/DEG, ls, color=color, label=name)
        axes[2].plot(t, z["r"]/RPM, ls, color=color)
        axes[3].step(t, z["u"], ls=ls, where="post", color=color)
        peak = np.argmax(np.where((t>=2)&(t<14),z["r"],-np.inf))
        axes[2].plot(t[peak],z["r"][peak]/RPM,"o",color=color,ms=6)
    axes[-1].set(xlim=(0,28), xticks=[0,2,6,10,14,18,22,26,28], xlabel="仿真时间 / s")
    f.legend(loc="upper center", frameon=False, ncol=3)
    return f


def exchange(plt, z, event):
    f, axes = chart(plt, ["变化率 / (mN·m)", "增量 / (mN·m·s)"], 7.2, .86)
    f.set_figwidth(8.2)
    start, end = event[:2]
    t = z["t"]
    i = round(start/T)
    for ax in axes:
        ax.axvspan(start, end, color=PALE)
        ax.axhline(0, c=GRAY, lw=.9)
        for v in (start, end):
            ax.axvline(v, color=GRAY, ls=":", lw=1.4)
    # 每拍闭区间各画两个端点，同一时刻保留换矩前后两个值。
    tt = np.column_stack([t[:-1],t[1:]]).ravel()
    ext = G*z["theta"] + z["d"]
    mm = np.column_stack([ext[:-1], ext[1:]]).ravel()
    u = np.repeat(z["u"][:-1],2)
    body, wheel = J*z["q"], W*z["om"]
    rate_window = (tt >= 2.98) & (tt <= 3.14)
    window = (t >= 2.98) & (t <= 3.14)
    for rate, y, c, ls, name in [(mm-u,body,BLUE,"-","车身"),
                                  (u,wheel,RED,"--","飞轮"),
                                  (mm,body+wheel,TEAL,"-.","整车")]:
        axes[0].plot(tt[rate_window], rate[rate_window]*1000, ls, c=c, label=name, lw=2)
        axes[1].plot(t[window], (y[window]-y[i])*1000, ls, c=c, lw=2.2)
    for y, c, marker in zip(event[2:], (BLUE, RED, TEAL), ("o","s","^")):
        axes[1].plot(end, 1000*y, marker, c=c, ms=7)
    axes[-1].set(xlim=(2.98,3.14), xlabel="仿真时间 / s")
    f.legend(loc="upper center", frameon=False, ncol=3)
    for x, label in ((start, f"{start:.3f} s"), (end, f"{end:.5f} s"),
                     ((start+end)/2, f"{(end-start)*1000:.2f} ms")):
        axes[0].text(x,1.055,label,ha="center",color=TEAL,transform=axes[0].get_xaxis_transform())
    return f


def rf2(plt, rf, onsets):
    f, axes = chart(plt, ["相对转速 / rpm","已用参考 / °"], 5.4, .89)
    for ax in axes:
        for k in onsets:
            ax.axvspan(k/500+15, k/500+25, color=PALE)
            ax.axvline(k/500, color=GRAY, ls="--", lw=1.4)
    for k, name in zip(onsets, ["加载响应", "撤载响应"]):
        axes[0].text(k/500,1.08, name, transform=axes[0].get_xaxis_transform(), ha="center")
    for ax, key, c in zip(axes, ("n_rpm","ref_deg"), (BLUE,TEAL)):
        ax.plot(rf["k"]/500, rf[key], ".", c=c, ms=2.8)
    axes[0].set(ylim=(-800,800))
    axes[1].set(xlim=(70,180), ylim=(-1.05,-.23),xlabel="RF2 记录时间 / s")
    return f


def j1_plot(plt, j1):
    f, axes = chart(plt, ["角度 / °", "相对转速 / rpm", "快目标 / (N·m)"], 6.6)
    t = j1["t_s"]
    axes[0].plot(t, j1["theta_deg"], ".", ms=4.5, color=BLUE, label="姿态估计")
    axes[0].plot(t, j1["ref_deg"], "x", ms=3, color=RED, label="已用参考")
    axes[1].plot(t, j1["n_rpm"], ".", c=BLUE, ms=4)
    axes[2].plot(t, j1["fast_nm"], ".", c=TEAL, ms=4)
    for ax in axes:
        ax.axvspan(75,80,color=PALE)
        ax.axvspan(130,140,color=PALE)
    axes[2].set(xlim=(75,165), xlabel="J1 记录时间 / s")
    f.legend(loc="upper center", frameon=False, ncol=2, markerscale=2.5)
    return f


def handover(plt):
    f, ax = plate(plt, 58)
    text(ax, 50, 54, "起步  ·  20 rpm，反馈持续有效", INK, 15)
    arrow(ax, (6, 44), (95, 44), GRAY)
    for sec, when in [(0, "0 s"), (1, "1 s"), (2, "约 2 s"), (7, "约 7 s")]:
        x = 9 + 11*sec
        ax.plot(x, 44, "o", color=BLUE, ms=8)
        text(ax, x, 41, when, GRAY, 11)
    text(ax, 9, 48, "选行驶源", BLUE, 11)
    ax.plot([31, 34, 59], [44, 48, 48], color=BLUE, lw=1)
    text(ax, 47, 50, "行驶修正最早可启用", BLUE, 12)
    text(ax, 86, 48, "两圈均值可用", BLUE, 11)
    ax.plot([20, 86], [37.5, 37.5], color=TEAL, lw=1.6, marker="|", ms=10)
    ax.text(53, 37.5, "  积累两圈，约 6 s  ", ha="center", va="center",
            color=TEAL, fontsize=11, backgroundcolor="white")
    ax.plot([4, 96], [35]*2, c=GRID, lw=1)
    text(ax, 50, 31, "停车  ·  每拍 2 ms，任一拍失效就清零重计", INK, 14)
    arrow(ax, (5, 19), (22, 19), GRAY)
    for x in (24, 26):
        ax.plot([x-1, x+1], [17.5, 20.5], color=GRAY)
    arrow(ax, (28, 19), (96, 19), GRAY)
    for x, count, time, label in [(12, 1, 0, "计入 2 ms"), (40, 499, 996, "已计 998 ms"),
                                  (62, 500, 998, "交回，保持偏移"), (84, 501, 1000, "可恢复静止更新")]:
        ax.plot(x, 19, "s", color=TEAL, ms=8)
        text(ax, x, 23, f"第 {count} 拍", TEAL, 12)
        text(ax, x, 15, f"{time} ms", INK, 12)
        text(ax, x, 10.5, label, TEAL, 11)
    text(ax, 50, 4, "下排从首次合格拍计时，断开处省去第 2 至 498 拍", GRAY, 11)
    return f


def draw(runs, event, curves, case, logs, folder):
    if folder is not None:
        mpl.use("Agg")
        folder.mkdir(exist_ok=True, parents=True)
    import matplotlib.pyplot as plt
    available = {f.name for f in font_manager.fontManager.ttflist}
    choices = ["Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
               "PingFang SC", "SimHei", "DengXian"]
    font = next((n for n in choices if n in available), "DejaVu Sans")
    if font == "DejaVu Sans":
        print("请安装 Noto Sans CJK SC 等中文字体。")
    mpl.rcParams.update({"font.family":[font,"DejaVu Sans"], "font.size":12,
                         "mathtext.fontset":"stix", "lines.linewidth":2.2,
                         "text.color":INK, "axes.labelcolor":INK, "axes.titlecolor":INK,
                         "xtick.color":INK, "ytick.color":INK, "figure.facecolor":"white",
                         "axes.facecolor":"white"})
    j1, rf, onsets = logs
    figs = {"rf2":rf2(plt,rf,onsets), "balance":balance(plt),
            "filter":filter_plot(plt,runs[2],curves), "order":order(plt),
            "guard":guard_plot(plt,case), "compare":compare(plt,runs),
            "exchange":exchange(plt,runs[2],event), "j1":j1_plot(plt,j1),
            "handover":handover(plt)}
    if folder is None:
        plt.show()
    else:
        for key, fig in figs.items():
            path = folder / f"ch10_{key}.png"
            fig.savefig(path, dpi=150, facecolor="white")
            print(path)
            plt.close(fig)
