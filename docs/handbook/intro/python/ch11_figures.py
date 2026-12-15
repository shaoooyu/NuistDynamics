"""第十一章的六张图。由 ch11_robustness.py 调用。"""
from ch11_robustness import (FREQ, DEG, T, H, G, U, LAM, synthetic, identify,
                             events)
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


def channels():
    fig,ax = plate(50)
    def arrow(x,y,x1,y1,c=INK):
        ax.annotate("",(x1,y1),(x,y),arrowprops=dict(arrowstyle="-|>",color=c,lw=1.9))
    def box(x,y,w,text):
        ax.add_patch(Rectangle((x-w/2,y-4),w,8,fc="#f3f8fc",ec=INK,lw=1.4))
        label(ax,x,y,text,INK,12)
    box(13,29,20,"基础反馈")
    box(48,29,18,"等待与交付")
    box(82,29,22,"车架与飞轮")
    box(53,10,28,"测量、估计与缓存")
    ax.add_patch(Circle((30,29),2,edgecolor=INK,facecolor="white",lw=1.4))
    label(ax,30,29,"+",INK,12)
    arrow(23,29,28,29)
    arrow(32,29,39,29)
    arrow(57,29,71,29)
    label(ax,64,32,"净矩",GRAY,11)
    arrow(82,25,82,10)
    arrow(82,10,67,10)
    arrow(39,10,13,10)
    arrow(13,10,13,25)
    label(ax,27,13,"三项反馈量",GRAY,11)
    label(ax,30,46,"命令注入  $i$  / (N·m)",BLUE)
    arrow(30,43,30,31,BLUE)
    label(ax,82,46,"车架外矩  $d$  / (N·m)",RED)
    arrow(82,43,82,33,RED)
    label(ax,53,2.8,r"陀螺误差  $\nu$  / (rad/s)",TEAL)
    arrow(53,4.6,53,6.7,TEAL)
    for x,y,s,c,dx in [(25,29,"基础命令",TEAL,-3),(35,29,"总命令",BLUE,3),
                       (82,18,"倾角",RED,6)]:
        ax.plot(x,y,"o",ms=7,c=c,zorder=5)
        label(ax,x+dx,y-6.5 if y==29 else y,s,c,11)
    return fig


def panels(nrows=1,ncols=1,height=4.4,**kwargs):
    fig,axes = plt.subplots(nrows,ncols,figsize=(9.4,height),**kwargs)
    for ax in np.ravel(axes):
        ax.spines[['top','right']].set_visible(False)
        ax.spines[['left','bottom']].set_color(GRAY)
        ax.grid(color=GRID,lw=.8)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=11)
    return fig,axes


def fit():
    fig,(a,b) = panels(ncols=2,width_ratios=[1.65,1])
    fig.subplots_adjust(left=.09,right=.97,top=.82,bottom=.17,wspace=.26)
    w = 2*np.pi*FREQ
    x = w*w
    y = synthetic()[1]
    a.axvspan(*x,color="#e6f3f0")
    for values,color,ls,marker,name in [(y,BLUE,"-","o","合成中心"),
                                        (y*[.98,1.02],RED,"--","s","改动两个纵坐标")]:
        g,j = identify(w,values)
        for ax,stop in [(a,21),(b,3.2)]:
            ax.plot([0,stop],[g,g+j*stop],ls,c=color,label=name)
            ax.plot(0,g,marker,c=color)
        a.plot(x,values,marker,c=color)
        b.text(.13,g-.3,f"{g:.3f}",va="top",c=color)
    a.text(11,104,"−2%",c=RED,ha="right")
    a.text(18,126,"+2%",c=RED,ha="right")
    a.set(xlim=(-.5,21),ylim=(46,134),ylabel=r"$Y$ / (N·m)",xticks=[0,4,8,12,16,20])
    b.set(xlim=(-.1,3.2),ylim=(47,72),xticks=[0,1,2,3])
    for ax,title in zip((a,b),("两频取点与外推","截距附近")):
        ax.set_xlabel(r"$\omega^2$ / s$^{-2}$")
        ax.set_title(title,fontsize=12)
    fig.legend(*a.get_legend_handles_labels(),ncol=2,loc="upper center",frameon=False)
    return fig


def scan_plot(scans):
    fig,(a,b) = panels(ncols=2,height=4.6)
    fig.subplots_adjust(left=.1,right=.97,top=.84,bottom=.16,wspace=.27)
    for ax in (a,b):
        ax.axhline(0,c=INK,lw=1.3)
        for key,c,ls,marker,name in [("imu",BLUE,"-","o","IMU 等待"),("lag",RED,"--","s","命令等待")]:
            t,_,y,_ = scans[key].T
            ax.plot(t,y,ls,c=c,label=name,marker=marker if ax==b else None,ms=4)
        ax.set_xlabel("该队列总等待 / ms")
    a.set(xlim=(0,72),xticks=np.arange(0,73,12),ylabel=r"增长率 / s$^{-1}$")
    b.set(xlim=(63.6,69),ylim=(-.085,.085),xticks=range(64,70))
    for x,y,label,c in [(64,-.058,"64",BLUE),(65.85,.044,"66",BLUE),
                        (67.77,-.035,"67.5",RED),(68.30,-.013,"68",RED)]:
        b.text(x,y,label,color=c,ha="center")
    fig.legend(*a.get_legend_handles_labels(),ncol=2,loc="upper center",frameon=False)
    return fig


def modes(traces):
    fig,axes = panels(4,1,10.4,sharex=True,sharey=True)
    fig.set_figwidth(7.9)
    fig.subplots_adjust(left=.16,right=.96,bottom=.08,top=.95,hspace=.42)
    for ax,((key,k),(t,y,pred)) in zip(axes.flat,traces.items()):
        color = BLUE if abs(pred[-1])<abs(pred[0]) else RED
        for sign in (1,-1):
            ax.plot(t,sign*abs(pred),"--",c=GRAY,lw=1.65)
        ax.plot(t,y,c=color,lw=1.4)
        title = ("IMU  " if key=="imu" else "命令  ")+f"{k*(2 if key=='imu' else .5):g} ms"
        ax.set_title(title+f"     包络 ×{abs(pred[-1]/pred[0]):.3f}",fontsize=14,color=color)
        ax.set(xlim=(0,12),ylim=(-.016,.016),xticks=range(0,13,2))
    for ax in axes:
        ax.set_ylabel("倾角 / °")
    axes[-1].set_xlabel("时间 / s")
    return fig


def release(free,limited):
    fig,axes = panels(2,1,5.8,sharex=True)
    fig.subplots_adjust(left=.1,right=.97,top=.88,bottom=.12,hspace=.14)
    a,b = axes
    for obj,c,ls,name in [(free,BLUE,"-","无限幅"),(limited,RED,"--","限幅写回")]:
        a.step(obj["t"],obj["cmd"],where="post",color=c,ls=ls,label=name)
        b.plot(obj["t"],obj["th"]/DEG,ls,color=c)
    a.axhline(U,color=GRAY,ls=":",lw=1.1,zorder=1,label="正向上限")
    a.set(ylabel="命令 / (N·m)",xlim=(0,.8))
    b.set(ylabel="倾角 / °",xlabel="松手后时间 / s")
    fig.legend(*a.get_legend_handles_labels(),ncol=3,loc="upper center",frameon=False)
    return fig


def timing(tr):
    fig,(a,b) = panels(2,1,8.1)
    fig.set_figwidth(8.7)
    fig.subplots_adjust(left=.115,right=.97,top=.96,bottom=.11,hspace=.38)
    cross,k,j = events(tr)
    t = np.linspace(.014,.022,401)
    pos = np.floor(t/T).astype(int)
    dt = t-pos*T
    xi = tr["xi"][pos]
    for u,h in [(tr["pending"][pos],np.minimum(dt,H)),(tr["cmd"][pos],np.maximum(0,dt-H))]:
        xi = u/G+(xi-u/G)*np.exp(LAM*h)
    a.plot(t*1000,xi/DEG,c=BLUE)
    a.plot(tr["t"]*1000,tr["xi"]/DEG,"o",c=BLUE)
    a.axhline(U/G/DEG,color=RED,ls="--",lw=1.5)
    a.text(14.1,1.5302,"纯力矩界限",c=RED,fontsize=11)
    for time,c,txt,top in [(16,TEAL,"16  最后可改规划",1.537),
                           (1000*cross,RED,f"{cross*1000:.3f}  交点",1.517),
                           (k*2,BLUE,"20  首次采样越界",1.521)]:
        a.axvline(time,c=c,ls=":",lw=1.5)
        a.text(time+.07,top,txt,color=c,fontsize=11)
    a.axvspan(18,18.5,color=GRAY,alpha=.13)
    a.text(18.25,1.535,"在途",ha="center",color=GRAY,fontsize=11)
    a.set(xlim=(14,22),ylim=(1.514,1.540),ylabel=r"发散分量 $\xi$ / °",xlabel="松手后时间 / ms")
    for key,c,ls,name in [("raw",BLUE,"-","原始请求"),("cmd",RED,"--","限后命令")]:
        b.step(tr["t"]*1000,tr[key],c=c,ls=ls,where="post",label=name)
    b.step(tr["t"]*1000+H*1000,tr["cmd"],c=TEAL,where="post",lw=1.8,ls="-.",label="交付")
    b.axvline(j*2,c=RED,ls=":",lw=1.5)
    b.text(j*2+.3,1.02,f"{j*2}  首次削顶",color=RED,fontsize=11)
    b.legend(frameon=False,ncol=3,loc="upper left",fontsize=11)
    b.set(xlim=(14,42),ylim=(.65,2.2),ylabel="力矩 / (N·m)",xlabel="松手后时间 / ms")
    return fig


def draw(scans,traces,free,limited):
    style()
    return {"ch11_channels":channels(), "ch11_fit":fit(), "ch11_scan":scan_plot(scans),
            "ch11_modes":modes(traces), "ch11_release":release(free,limited),
            "ch11_timing":timing(limited)}
