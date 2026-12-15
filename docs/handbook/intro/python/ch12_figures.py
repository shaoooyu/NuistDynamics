"""第十二章九幅图。由 ch12_records.py 调用。"""
from pathlib import Path
import numpy as np
import matplotlib as mpl
from matplotlib import font_manager, pyplot as plt
from ch12_records import NAMES, HZ, window, origins, decay, joint, memory, plateaus, by_event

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


COLORS = (BLUE, RED, TEAL)


def panels(n=1, height=4.3, cols=1):
    fig,axs = plt.subplots(n,cols,figsize=(9.4,height),layout="constrained",squeeze=False)
    for a in axs.flat:
        a.spines[["top","right"]].set_visible(False)
        a.spines[["bottom","left"]].set_color(GRID)
        a.grid(color=GRID,alpha=.64,lw=.8)
        a.set_axisbelow(True)
        a.tick_params(length=0,pad=6)
    return fig,axs.ravel()


def samples(a,x,y,color=BLUE,label=None,size=3,marker="o"):
    a.scatter(x,y,c=color,s=size,lw=0,marker=marker,label=label,zorder=3)


def legend(ax,loc="best",n=1):
    ax.legend(frameon=False,fontsize=11,ncol=n,loc=loc,markerscale=2.8,
              columnspacing=1.1,handletextpad=.4)


def cycle(data):
    fig,ax=panels(3,7.2)
    a=data["RF2"]
    on,off=origins(a,"RF2")[:2]
    w=window(a["k"],on,-9,78)
    t=a["k"][w]/HZ
    for z in ax:
        z.axvspan(on/HZ,off/HZ,color="#e6f3f5")
        z.set_xlim(74.1,161)
        z.axvline(on/HZ,ls=":",lw=1,color=TEAL)
        z.axvline(off/HZ,ls=":",lw=1,color=TEAL)
    samples(ax[0],t,a["theta_deg"][w],BLUE,"估计角")
    samples(ax[0],t,a["ref_deg"][w],RED,"已用参考")
    ax[0].set_ylabel("角度（°）")
    legend(ax[0],"upper center",2)
    samples(ax[1],t,a["n_rpm"][w])
    ax[1].set(ylabel="相对轮速（rpm）",ylim=(-780,790))
    ax[1].text(87,490,"+642.4",color=BLUE)
    ax[1].text(130,-640,"−604.1",color=BLUE)
    samples(ax[2],t,a["u_nm"][w],TEAL,"最终命令")
    samples(ax[2],t,a["iq_a"][w]*.032,RED,"反馈电流 × 名义力矩常数",1.2)
    ax[2].set(xlabel="RF2 记录时间（s）",ylabel="名义力矩（N·m）")
    legend(ax[2],"upper center",2)
    return fig


def align(data):
    fig,ax=panels(4,10.7)
    fig.set_figwidth(7.8)
    for j,z in enumerate(ax):
        for name,color,marker in zip(NAMES,COLORS,("o","s","^")):
            a=data[name]
            o=origins(a,name)[j]
            w=window(a["k"],o,-.4,6)
            samples(z,(a["k"][w]-o)/HZ,a["n_rpm"][w],color,name,4,marker)
        z.set(xlim=(-.4,6),ylim=(-1100,1160),title=("第一侧加载","第一侧撤载","第二侧加载","第二侧撤载")[j])
        z.axvline(0,color=GRAY,ls=":",lw=1)
        z.set_ylabel("相对轮速（rpm）")
        if j==3:
            z.set_xlabel("距各自响应起点（s）")
        # 在可见样本中标出各场幅值最大的点，保持记录身份。
        for name,color,marker in zip(NAMES,COLORS,("o","s","^")):
            a=data[name]
            o=origins(a,name)[j]
            w=window(a["k"],o,-.4,6)
            i=w.start+np.argmax(abs(a["n_rpm"][w]))
            z.plot((a["k"][i]-o)/HZ,a["n_rpm"][i],marker,color=color,ms=7,mfc="white",mew=1.6,zorder=5)
    legend(ax[0],"lower right",3)
    return fig


def command(data):
    a=data["D50a"]
    o=origins(a,"D50a")[0]
    _,t,u,seen,clip=memory(a,o)
    left,last,right,n=max(plateaus(t,u),key=lambda x:x[3])
    fig,ax=panels(3,8.3)
    fig.set_figwidth(8)
    z=ax[0]
    x=2*(a["k"]-o)
    m=(x>=480)&(x<=1060)
    samples(z,x[m],a["raw_nm"][m],GRAY,"原始请求",10)
    samples(z,t[seen]*2,u[seen],BLUE,"基础命令",9)
    z.axvspan(left,right,color="#f9e9d9")
    z.set(xlim=(480,1060),ylabel="命令（N·m）",ylim=(1.24,1.71))
    z.text(775,1.66,f"正满幅  [{left}, {right}) ms",ha="center",color=RED)
    legend(z,"lower center",2)
    for p,(lo,hi) in enumerate([(550,574),(-1488,-1464)],1):
        z=ax[p]
        m=(2*t>=lo)&(2*t<=hi)
        for condition,y,color,marker in [(seen&clip,2,RED,"s"),(seen&~clip,2,BLUE,"o"),
                                          (~seen&np.isfinite(u),1,TEAL,"D"),
                                          (np.isnan(u),0,GRAY,"x")]:
            q=m&condition
            z.scatter(2*t[q],np.full(q.sum(),y),s=64,c="none" if y==1 else color,
                      edgecolors=TEAL if y==1 else None,marker=marker,zorder=4)
        z.set(yticks=[0,1,2],yticklabels=["未知","读回","可见"],xticks=np.arange(lo,hi+1,4),
              xlim=(lo-1,hi+1),ylim=(-.42,2.53))
        if p==1:
            z.text(562,.52,"562 ms 满幅，削顶位未知",color=TEAL,ha="center",va="top")
        else:
            z.text(-1478,.55,"−1478 ms 在限内",color=TEAL,ha="center")
            z.text(-1471,0,"−1480 ms 未知",color=GRAY,ha="center")
    ax[2].set_xlabel("距第一侧加载响应起点（ms）")
    return fig


def fading(data):
    a=data["RF2"]
    o=origins(a,"RF2")[1]
    k,n=a["k"],a["n_rpm"]
    b,peak,amp,start,c1,end,c2=decay(k,n,o)
    fig,(top,low)=panels(2,7.4)
    fig.set_figwidth(7.6)
    t=(k-o)/HZ
    w=window(k,o,0,25)
    top.axvspan(15,25,color="#dcefee")
    samples(top,t[w],n[w])
    top.axhline(b,color=TEAL,ls="--",lw=1.6)
    top.text(20,-195,"尾窗 15 至 25 s",ha="center",color=TEAL)
    top.text(20,-310,f"均值 {b:.2f} rpm",ha="center",color=TEAL)
    top.set(xlim=(0,25),ylabel="相对轮速（rpm）",ylim=(-675,80))
    samples(low,t[w],abs(n[w]-b)/amp)
    low.set(xlim=(0,4.6),ylim=(0,1.15),xlabel="距第一侧撤载响应起点（s）",ylabel="归一化偏差")
    low.axvline(peak,color=GRAY,ls=":",lw=1.4)
    for y,s,c in [(.8,start,c1),(.2,end,c2)]:
        low.axhline(y,color=RED,ls="--",lw=1.2)
        low.axvspan(s,c,color="#f9e9d9")
        low.text(s+.05,y+.08,f"{s:.3f} → {c:.3f} s",color=RED)
        low.plot([s,c],[y,y],"|-",ms=10,c=RED)
    top.annotate(f"偏差峰  {peak:.3f} s", (peak,n[k==o+round(peak*HZ)][0]),
                 xytext=(5,-550), arrowprops=dict(arrowstyle="->",color=GRAY))
    low.annotate("",(start,.58),(end,.58),arrowprops=dict(arrowstyle="<->",color=TEAL,lw=2))
    low.text((start+end)/2+.42,.65,f"{end-start:.3f} s",color=TEAL,ha="center",fontsize=14)
    low.set_yticks([0,.2,.5,.8,1])
    return fig


def reversal(data):
    fig,(top,low)=panels(2,7.7)
    fig.set_figwidth(7.5)
    a=data["D50b"]
    o=origins(a,"D50b")[1]
    w=window(a["k"],o,3.68,4.16)
    t=(a["k"][w]-o)/HZ
    for col,color,label in [("q_deg_s",RED,"原始"),("qf_deg_s",BLUE,"LP8")]:
        samples(top,t,a[col][w],color,label,18,"^" if col=="q_deg_s" else "o")
    top.axhline(-.3,ls="--",lw=1.3,color=GRAY)
    top.axhline(.3,ls="--",lw=1.3,color=GRAY)
    top.set(xlim=(3.68,4.16),ylim=(-.66,.56),ylabel="速率（°/s）",xlabel="D50b 第一侧撤载后的时间（s）")
    for t0,tx in [(3.850,3.785),(4.000,4.045)]:
        i=np.flatnonzero(a["k"]==o+round(t0*HZ)).item()
        top.plot(t0,a["q_deg_s"][i],"o",ms=10,mfc="none",mec=RED,mew=1.5,zorder=4)
        top.annotate(f"{t0:.3f} s   第 {int(a['k'][i])} 拍",xy=(t0,a["q_deg_s"][i]),xytext=(tx,-.55),
                     ha="center",arrowprops=dict(arrowstyle="->",color=RED))
    legend(top,"upper left",2)
    for y,raw in [(1,False),(0,True)]:
        low.axhline(y,color=GRID,lw=1)
        for name,color in zip(("RF2","D50b"),(BLUE,TEAL)):
            a=data[name]
            t=joint(a,origins(a,name)[1],raw=raw)[0]
            low.plot(t,y,"o" if name=="RF2" else "s",color=color,ms=9)
            low.text(t,y+.19,f"{name}  {t:.3f}",color=color,ha="center")
        rf=joint(data["RF2"],origins(data["RF2"],"RF2")[1],raw=raw)[0]
        low.annotate("", (t,y), (rf,y),arrowprops=dict(arrowstyle="->",color=INK,shrinkA=6,shrinkB=6,lw=1.6))
        low.text((rf+t)/2,y-.28,f"D50b {'提前' if t<rf else '落后'} {abs(t-rf)*1000:.0f} ms",ha="center",color=INK)
    low.set(yticks=[0,1],yticklabels=["用原始速率","用滤后速率"],ylim=(-.55,1.6),
            xlim=(3.64,4.08),xlabel="首次满足联合驻留的起点（s）")
    return fig

def simulation(data,models):
    fig,ax=panels(2,8.1)
    fig.set_figwidth(7.6)
    for j,(s,z) in enumerate(zip(("RF2","D50b"),ax)):
        a=data[s]
        o=origins(a,s)[1]
        t=(a["k"]-o)/HZ
        n=a["n_rpm"]
        b,p,h,*_=decay(a["k"],n,o)
        keep=(t>=p)&(t<=5)
        samples(z,t[keep],abs(n[keep]-b)/h,GRAY,s+" 实测",5)
        for idx,color,label,ls in [(j,BLUE,"持续学习","-"),(j+2,RED,"固定残差","--"),
                                   (j+4,TEAL,"持载 12 s",":")]:
            k,speeds,curves=models[idx]
            b,p,h=curves[2,:3]
            keep=(k>=round(p*HZ))&(k<=5*HZ)
            z.plot(k[keep]/HZ,abs(speeds[2,keep]-b)/h,color=color,ls=ls,label=label,zorder=5)
        z.axhline(.2,color=INK,lw=.9,ls=":")
        z.set(xlim=(.7,5),ylim=(0,1.08),title=("RF2","D50")[j],xlabel="撤载后时间（s）")
        legend(z,"upper right")
        z.set_ylabel("归一化偏差")
    return fig


def groups(results):
    return [by_event(x for x in results["push"] if x["record"]==s)
            for s in ("Dynamic","172")]


def pairing(results):
    old,new=groups(results)
    positions={num:7-i for i,num in enumerate(sorted(new))}
    fig,axes=panels(2,9.3)
    fig.set_figwidth(6.6)
    for j,(ax,row) in enumerate(zip(axes,results["matches"])):
        ax.axis("off")
        ax.set(xlim=(-.6,1.6),ylim=(-.6,8.85))
        ax.text(0,8.05,"Dynamic",ha="center")
        ax.text(1,8.05,"172",ha="center")
        for side,items in enumerate((old,new)):
            for i,num in enumerate(sorted(items)):
                r=items[num]
                y = (7 if side else 6)-i
                label=f'{num}   {r["sign"]*r["amp"]:+.2f}'
                ax.text(side+(.1 if side else -.1),y,label,va="center",
                        ha="left" if side else "right",fontsize=13)
                ax.scatter(side,y,s=24,color=INK,zorder=3)
        for i,num in enumerate(sorted(old)):
            k=row[f"Dynamic_{num}_to_172"]
            ax.plot([0,1],[6-i,positions[k]],color=RED if num in (3,5) else BLUE,ls="--" if num in (3,5) else "-",lw=2)
        ax.text(.5,8.68,("配对甲","配对乙")[j],ha="center",weight="bold")
    return fig


def price(results):
    old,new=groups(results)
    fig,axes=panels(2,7.6)
    fig.set_figwidth(7.2)
    for j,(ax,row) in enumerate(zip(axes,results["matches"])):
        for i,num in enumerate(sorted(old)):
            target=row[f"Dynamic_{num}_to_172"]
            x=old[num]
            y=new[target]
            for key,c in [("rec",TEAL),("cost",RED)]:
                ax.barh(5-i,100*(y[key]/x[key]-1),color=c,height=.58,hatch="//" if key=="cost" else None,edgecolor="white")
        ax.axvline(0,color=INK,lw=1)
        ax.set(yticks=range(6),yticklabels=sorted(old,reverse=True),xlim=(-36,43),
               title=("配对甲","配对乙")[j],xlabel="相对变化（%）")
        ax.text(-17,-.94,"恢复用时",ha="center",color=TEAL)
        ax.text(19,-.94,"归一化命令",ha="center",color=RED)
        ax.set_ylim(-1.44,5.65)
        ax.set_ylabel("Dynamic 事件号")
    return fig


def residual_samples(data):
    """用辅助帧本身的拍号定位，不把主表的行号借给辅助表。"""
    fig, axes = panels(2, 7.8)
    fig.set_figwidth(7.6)
    labels = []
    counts = np.zeros((2, 2), dtype=int)
    for name in NAMES:
        main, aux = data[name], data[name+"_eq"]
        for side, origin in enumerate(origins(main, name)[1::2], 1):
            y = 5 - len(labels)
            labels.append(f"{name}   {side}侧")
            _, _, _, t80, _, t20, _ = decay(main["k"], main["n_rpm"], origin)
            dt = aux["k"] - origin
            mid = (dt >= round(t80*HZ)) & (dt <= round(t20*HZ))
            tail = (dt >= 15*HZ) & (dt < 25*HZ)
            for j, (z, take) in enumerate(zip(axes, (mid, tail))):
                for flag, shape, color in [(1, "s", RED), (0, "|", BLUE)]:
                    valid = take & (aux["valid"] == 1) & (aux["held"] == flag)
                    times = dt[valid] / HZ
                    counts[j, flag] += times.size
                    z.plot(times, np.full_like(times,y), shape, color=color, ms=6 if flag else 11)
    for z, title, detail, count, xlim in zip(
            axes, ["八成至两成", "尾窗"], ["方块为暂停", "短线为未暂停"],
            counts, [(1.1,3.5),(15,25)]):
        z.set(yticks=range(6), yticklabels=labels[::-1], ylim=(-.55,5.55), xlim=xlim,
              xlabel="距各自撤载响应起点 / s")
        z.set_title(f"{title}    {detail}    暂停 {count[1]} / {count.sum()} 帧", pad=12)
    return fig


def draw(data,results,models,save):
    style()
    figures = dict(cycle=cycle(data),align=align(data),command=command(data),
                   fading=fading(data),reversal=reversal(data),simulation=simulation(data,models),
                   residual=residual_samples(data),pairing=pairing(results),price=price(results))
    if save:
        folder = Path(__file__).resolve().parents[1]/"figures"
        folder.mkdir(exist_ok=True)
        for name,figure in figures.items():
            figure.savefig(folder/f"ch12_{name}.png",dpi=150)
            plt.close(figure)
    else:
        plt.show()
