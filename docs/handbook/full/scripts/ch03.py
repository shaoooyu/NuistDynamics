"""第3章。默认复算模型，--plot 重绘本章 PNG，使用方法见附录 B。"""
from argparse import ArgumentParser
from pathlib import Path
import math as m
import numpy as np
from numpy.testing import assert_allclose as close

HERE = Path(__file__).resolve().parents[1]
T, H, h = .002, 50e-6, .0005
RAD, RPM = np.pi/180, np.pi/30
G, J, W = 31.183756587962346, 3.970101211294012, .008590301063906654
LAM = m.sqrt(G/J)
A172 = np.array([.9624025050933873, 4.814332377644679, 1.1485699847787554, .00014253052374603898])
TAU = 3859/170e6


def filter_response(freq):
    d = np.tan(np.pi*8*T)
    w = np.pi*freq*T
    g = d/(d+1j*np.tan(w))
    delay = T*d/(2*(d*d*np.cos(w)**2+np.sin(w)**2))
    return g, delay


def filters():
    alpha = -m.expm1(-2*m.pi*.6*T)
    weak = -m.expm1(-2*m.pi*.02*T)
    d = m.tan(m.pi*8*T)
    print("alpha, pole, weak alpha, slew breakpoints deg", alpha, 1-alpha, weak, .35*T/alpha, .003*T/weak)
    print("B8 b,a; E8 alpha, group delay ms", d/(1+d),(1-d)/(1+d),
          -m.expm1(-2*m.pi*8*T), 1000*T/m.expm1(2*m.pi*8*T))
    for f in (.0001, 2, 8, 20, 40):
        gain, delay = filter_response(f)
        z = np.exp(-2j*np.pi*f*T)
        close(gain,d*(1+z)/(1+d-(1-d)*z))
        print("f, gain, phase deg, phase/group ms",f,abs(gain),np.angle(gain)/RAD,
              -np.angle(gain)*1000/(2*np.pi*f),delay*1000)
    close(abs(filter_response(8)[0]), 1/m.sqrt(2))
    # A noiseless, fixed angular reference. Compare event schedules with a small rate bias.
    time = T*np.arange(10001)
    paths = []
    for stride in (1, 10, 0):
        x = [0.]
        for k in range(1,len(time)):
            pred = x[-1]+.0016*T
            if stride:
                a, slew = (alpha,.35) if k%stride==0 else (0.,0.)
            else:
                a, slew = (weak,.003) if k*T>=8 else (0.,0.)
            x.append(pred+np.clip(a*np.clip(-pred,-.5,.5),-slew*T,slew*T))
        paths.append(x)
    print("synthetic errors at 20 s, deg",np.array(paths)[:,-1])
    return time, paths


def pll(counts, B):
    e = v = idle = 0.
    result = []
    for dx in np.diff(counts):
        innovation = e+dx-h*v
        e = (1-2*B*h)*innovation
        v += B*B*h*innovation
        idle = 0. if dx else idle+h
        if idle >= .1:
            e = v = 0.
        result.append(v*60/8192)
    return np.array(result)


def encoder():
    t = h*np.arange(2001)
    rpm = np.where(t[1:]<=.5, 4., 24.)
    position = np.r_[0.,np.cumsum(rpm*h*8192/60)]
    counts = np.floor(position)
    curves = [t[1:], rpm, np.diff(counts)*60/8192/h]
    for B in (150,400):
        c = B*h
        den = [1, -(2-2*c-c*c), 1-2*c]
        def transfer(f):
            d = np.exp(-2j*np.pi*f*h)
            return c*c/np.polyval(den[::-1],d)
        lag = -np.angle(transfer(.0001))/(2*np.pi*.0001)
        close(lag,2/B-h,rtol=1e-9)
        poles = np.roots(den)
        print("PLL B, roots, mean/instantaneous delays ms", B,poles,1000*lag,1000*(lag+h/2))
        # Unit displacement followed by small nonzero inputs so idle reset stays inactive.
        dx = np.r_[1., np.full(120, .001)]
        alt = []
        for x in dx:
            alt.append(c*c*x/h-den[1]*(alt[-1] if alt else 0.)-den[2]*(alt[-2] if len(alt)>1 else 0.))
        close(pll(np.r_[0,np.cumsum(dx)],B),np.array(alt)*60/8192,atol=1e-12)
        assert pll(np.r_[0,np.ones(205)],B)[-1]==0
        curves.append(pll(counts,B))
    return curves


def timing():
    """Section 3.5. Times in seconds. Assume continuous RUN and zero software cost."""
    can = 120e-6
    uart = 82*10/921600
    close([T, h, H], [170*2000/170e6, 170*500/170e6, 8500/170e6])
    lower = uart+108e-6+TAU
    mean = uart+T/2+can+H/2+TAU
    print("IMU frame start to PWM load, ideal lower / assumed mean ms", 1e3*lower, 1e3*mean)

    # Origin: command SOF. The reply clock runs independently of PWM loading.
    reply_period = .001
    applied = can+H/2
    bottom = applied+TAU
    snapshot = applied+reply_period/2
    received = snapshot+can
    latest = can+H+reply_period+can
    assert latest < T
    print("application, PWM, FAST snapshot, receipt, receipt bound ms",
          1e3*np.array([applied, bottom, snapshot, received, latest]))

    # Arrival strictly before a TIM7 read; the same frame must survive until then.
    def events(arrival):
        publish = (m.floor(arrival/T)+1)*T
        return np.array([publish, publish+T])

    publish, consume = events(received)
    close(events(received+T), [2*T, 3*T])
    intervals = 1e3*(np.array([received, publish, consume])-applied)
    close(intervals, [.620, 1.855, 3.855])
    print("application to RX, acknowledgement, speed use ms", intervals)
    speed_sample = snapshot-h/2  # Choose a TIM6 phase, not an inferred mean.
    pll_lag = 2/150-h/2
    lag = pll_lag+consume-speed_sample
    close(1e3*lag, 16.69, atol=.005)
    print("PLL group lag, sample to use, effective low-frequency lag ms",
          1e3*pll_lag, 1e3*(consume-speed_sample), 1e3*lag)


def current(R, L, tau=TAU, kp=.06, ki=40., ff=.015):
    a = m.exp(-R*H/L)
    b1 = -m.expm1(-R*(H-tau)/L)/R
    b0 = (1-a)/R-b1
    close(b0, -m.exp(-R*(H-tau)/L)*m.expm1(-R*tau/L)/R, atol=1e-14, rtol=1e-12)
    k = kp+ki*H
    A = np.array([[a-b1*k,b1,b0],[-ki*H,1.,0.],[-k,1.,0.]])
    B = np.array([b1*(k+ff),ki*H,k+ff])
    def transfer(f):
        d = np.exp(-2j*np.pi*f*H)
        p = (b1*d+b0*d**2)/(1-a*d)
        c = kp+ki*H/(1-d)
        return p*(c+ff)/(1+p*c)
    for f in (1.,2.,5.,8.,20.,300.,1000.,5000.):
        z = np.exp(2j*np.pi*f*H)
        g = transfer(f)
        close(g,np.linalg.solve(z*np.eye(3)-A,B)[0],atol=1e-12)
        if f<=20:
            print("Hz, gain, phase deg, phase delay us",f,abs(g),np.angle(g)/RAD,
                  -1e6*np.angle(g)/(2*np.pi*f))
    # The DC phase slope follows from d/ds of (exp(sH) I - A)^(-1) B.
    inv0 = np.linalg.solve(np.eye(3)-A,B)
    delay0 = H*np.linalg.solve(np.eye(3)-A,inv0)[0]/inv0[0]
    close(delay0,(R-ff)/ki,atol=1e-14)
    print("DC group delay ms",1000*delay0)
    t = np.arange(201)*H
    x = np.zeros(3)
    y = []
    for _ in t:
        y.append(x[0])
        # Independent two-segment RL propagation with the updated integral.
        i, integral, previous = x
        integral += ki*H*(1-i)
        voltage_cmd = kp*(1-i)+integral+ff
        bottom = m.exp(-R*tau/L)*i-m.expm1(-R*tau/L)*previous/R
        next_i = m.exp(-R*(H-tau)/L)*bottom+b1*voltage_cmd
        x = A@x+B
        close(x, [next_i, integral, voltage_cmd], rtol=1e-12, atol=1e-14)
    y = np.array(y)
    close(inv0[0],1.)
    roots = np.linalg.eigvals(A)
    assert max(abs(roots))<1
    f = np.arange(.1,10000,.1)
    mag = abs(transfer(f))
    width = f[np.flatnonzero(mag<=np.sqrt(.5))[0]]
    idx = np.flatnonzero(np.abs(y-1)>.02)[-1]+1
    print("RL, tau, roots, -3dB Hz, gain peak, step peak, 2% ms",
          R,L,tau,roots,width,max(mag),max(y),1000*t[idx])
    return t*1000,y


def voltage():
    speed = 3000*RPM
    psi = .032/21
    print("flux and EMF",psi,14*speed*psi)
    for L in (20e-6,50e-6,100e-6):
        vd, vq = -14*speed*L*50, .015*50+14*speed*psi
        print("50 A, 3000 rpm: L, vd, vq, vector norm, L1, worst span",
              L,vd,vq,m.hypot(vd,vq),abs(vd)+vq,m.sqrt(3)*m.hypot(vd,vq))
    print("current quantization, mA", int(1.46852728979*31250/2)*2)
    close((.8869-.0201)*24, 20.8032)


def flow(x, t, u):
    theta, q, om = x
    c, s = m.cosh(LAM*t), m.sinh(LAM*t)
    return np.array([c*theta+s*q/LAM-2*m.sinh(LAM*t/2)**2*u/G,
                     LAM*s*(theta-u/G)+c*q,om+u*t/W])


def xi(x):
    return x[0]+x[1]/LAM


def rate_decision(q, x, p, duration, scale):
    """Replay the rate branch only. Nothing here drives the first 75 steps."""
    assert len(q)==76 and q[-1]==x[1]
    omega = (x[2]-x[1])+q[-1]  # Encoder relative speed plus raw gyro.
    close(omega,x[2])
    raw0 = A172[0]*p+A172[1:]@x
    print("planning sensitivities (rad units), ratio to b_q, short-time J/L",
          scale, scale/LAM, scale/LAM/A172[2], J/duration)
    rows = []
    for fc in (None,8,6):
        y = q[-1]
        if fc:
            d = m.tan(m.pi*fc*T)
            b, a = d/(1+d), (1-d)/(1+d)
            y = q[0]
            for old, new in zip(q[:-1],q[1:]):
                y = b*new+b*old+a*y
            # Unroll the recursion to verify seeding and the final sample index.
            close(y,a**75*q[0]+b*np.dot(a**np.arange(74,-1,-1),q[1:]+q[:-1]))
        raw = A172 @ [p,x[0],y,omega]
        limited = np.clip(raw,-1.6,1.6)
        plan = scale*(x[0]+y/LAM)
        close(raw-raw0,A172[2]*(y-x[1]),atol=1e-14)
        close(plan-scale*xi(x),scale*(y-x[1])/LAM,atol=1e-14)
        close(xi(flow([x[0],y,omega],duration,plan)),0.,atol=1e-14)
        rows.append([y/RAD,(y-x[1])/RAD,raw,limited,plan])
        print("rate Hz, deg/s, error, raw, limited, plan, relative attenuation",
              fc,*rows[-1],1-y/x[1])
    close(rows,[[-1.99591,0.,1.61713,1.6,1.46853],
                [-1.67899,.31692,1.62348,1.6,2.49778],
                [-1.57752,.41839,1.62552,1.6,2.82732]],atol=5e-6,rtol=0)


def replan():
    x = np.array([RAD,0.,2700*RPM])
    q_history = [x[1]]
    p = 0.
    for _ in range(75):
        prior = x
        p = np.clip(A172[0]*p+A172[1:]@x,-1.6,1.6)
        x = flow(x,T,p)
        q_history.append(x[1])
    close(p,1.6)
    close(xi(x)/RAD,.161340113628,rtol=1e-9)
    duration = 11*T
    scale = -G/m.expm1(-LAM*duration)
    u = scale*xi(x)
    rate_decision(np.array(q_history),x,p,duration,scale)
    print("150 ms state SI, ideal command", x,u)
    print("angle/rate isolated stale errors deg", (prior-x)[:2]/RAD)
    # Only the falling edge moves: hold U for one extra millisecond.
    extra = .001
    late_off = xi(flow(x,duration+extra,u))
    close(late_off, -u*m.expm1(LAM*extra)/G, atol=1e-14)
    print("only release late by 1 ms: xi at 173 ms, deg", late_off/RAD)
    # Same physical history until 150 ms. Recompute once, then hold and release.
    cases = [("理想",u,0.,1.),("倾角旧一拍",u+scale*(prior[0]-x[0]),0.,1.),
             ("角速度旧一拍",u+scale*(prior[1]-x[1])/LAM,0.,1.),
             ("执行晚 1 ms",u,.001,1.),("力矩少 5%",u,0.,.95)]
    paths = []
    for label, request, delay, gain in cases:
        applied = gain*min(request,1.6)
        def state(t):
            y = flow(x,min(t,delay),p)
            y = flow(y,min(max(t-delay,0.),duration),applied)
            return flow(y,max(t-delay-duration,0.),0.)
        stop = state(duration+delay)
        # Independent exponential moment of the torque difference (3.42).
        def moment(t, width):
            return -m.exp(-LAM*t)*m.expm1(-LAM*width)/LAM
        diff = p*moment(0.,delay)+applied*moment(delay,duration)-u*moment(0.,duration)
        close(xi(stop),-m.exp(LAM*(duration+delay))*diff/(J*LAM),atol=1e-14)
        close(stop[2]-x[2], (p*delay+applied*duration)/W,atol=1e-12)
        times = np.arange(0,1.0001,.001)
        y = np.array([state(t) for t in times])
        peak = (stop[2]-stop[1])/RPM
        # Peak here refers only to the powered segment. Divergent free motion can leave the model.
        print(label,"request, applied, xi(172), xi(off), rpm(off), theta(1.15s)",
              request,applied,xi(state(duration))/RAD,xi(stop)/RAD,peak,y[-1,0]/RAD)
        close(xi(y[-1]),xi(stop)*m.exp(LAM*(1-duration-delay)),atol=1e-13)
        paths.append((label,times,y[:,0]/RAD))
    close(xi(flow(x,duration,u)),0.,atol=1e-14)
    return paths


def figures(log, obs, enc, loops, paths, cache):
    import os
    os.environ["MPLCONFIGDIR"] = cache
    import book_plot as book
    plt = book.setup()
    ink, blue, green, red, violet, gray = book.INK, book.BLUE, book.TEAL, book.RED, book.VIOLET, book.GRAY
    def pair():
        return plt.subplots(1,2,figsize=(10.9,4.45),layout="constrained")
    def setax(ax,title,x,y,limits):
        ax.set_title(title,loc="left",fontsize=12,weight="bold",color=ink,pad=11)
        ax.set(xlabel=x,ylabel=y,xlim=limits)
    def save(fig, name):
        book.export(fig, "ch03_" + name)
    if log is not None:
        fig,(a,b) = pair()
        t,raw,est,warning = log
        i = (t>=20)&(t<=45)
        d = raw[i][0]
        a.plot(t[i],est[i]-d,".",ms=1.5,color=blue,label="主控估计")
        a.plot(t[i],raw[i]-d,".",ms=1.5,color=green,label="模块倾角")
        a.axvline(t[np.flatnonzero(warning)[0]],ls=":",lw=1.5,color=red)
        a.text(35.3,.008,"首次记录警告",color=red,fontsize=10)
        a.legend(loc="upper left",markerscale=4)
        setax(a,"（a）J2 实测记录 · 角度字段保持","记录时间 / s","相对窗口首个模块角 / °",(20,45))
        t,y = obs
        for v,lab,c in zip(y,("每拍校正","每十拍校正","保持 8 s 后弱回靠"),(green,blue,red)):
            b.plot(t,v,color=c,label=lab)
        b.plot(t,.0016*t,ls="--",color=ink,lw=1.4,label="仅预测")
        b.legend(loc="upper left")
        setax(b,"（b）条件计算 · 恒定陀螺偏差 0.0016°/s","经过时间 / s","角误差 / °",(0,20))
        save(fig,"observer")
    fig,(a,b) = pair()
    freq=np.geomspace(.1,240,801)
    gain,delay=filter_response(freq)
    a.semilogx(freq,20*np.log10(abs(gain)),color=blue)
    a.plot(8,-10*m.log10(2),"o",color=red)
    a.text(10,-3,"8 Hz",color=red)
    setax(a,"（a）幅值衰减","频率 / Hz","增益 / dB",(.1,240))
    b.semilogx(freq,-1000*np.angle(gain)/(2*np.pi*freq),color=blue,label="相位延迟")
    b.semilogx(freq,delay*1000,color=red,ls="--",label="群延迟")
    for ax in (a,b):
        ax.axvline(8,color=ink,lw=1,ls=":")
    b.legend()
    setax(b,"（b）相同滤波器的两种延迟","频率 / Hz","时间 / ms",(.1,240))
    save(fig,"rate")
    fig,(a,b) = pair()
    t,rpm,diff,fly,rear = enc
    a.step(t,diff,where="post",color="#98b4cb",lw=1,label="计数差分")
    for ax in (a,b):
        ax.plot(t,rpm,color=ink,ls=":",label="输入速度")
        ax.plot(t,fly,color=blue,label="飞轮 PLL")
        ax.plot(t,rear,color=red,ls="--",label="后轮 PLL")
        ax.legend(ncol=2,loc="upper left")
    a.set_ylim(-1,21)
    b.set_ylim(0,34)
    setax(a,"（a）4 rpm 匀速段","时间 / s","速度 / rpm",(.32,.42))
    setax(b,"（b）4 → 24 rpm 的速度变化","时间 / s","速度 / rpm",(.48,.57))
    save(fig,"encoder")
    fig,(a,b) = pair()
    labels = ("15 mΩ，20 μH","15 mΩ，50 μH","30 mΩ，100 μH")
    for (time,v),lab,c,style,settle in zip(loops,labels,(blue,green,red),
                                         ("-","--","-."),(4.,5.65,7.8),strict=True):
        close(time[-1],10.)
        for ax,curve,goal in ((a,v,1.),(b,1-v,0.)):
            last = np.flatnonzero(abs(curve-goal)>.02)[-1]
            close(time[last+1],settle)
            ax.plot(time,curve,color=c,ls=style,label=lab)
    for ax,goal in ((a,1.),(b,0.)):
        ax.axhspan(goal-.02,goal+.02,color="#c8deef",zorder=0)
        ax.axhline(0,lw=.8,color=ink)
        ax.axhline(1,lw=.8,color=ink,ls=":")
    a.legend(loc="lower right",bbox_to_anchor=(1.,.14))
    setax(a,"（a）增加一单位参考电流","时间 / ms","归一化电流",(0,10))
    setax(b,"（b）从稳态撤去参考电流","时间 / ms","归一化电流",(0,10))
    save(fig,"current")
    fig,(a,b) = pair()
    for (lab,t,y),col,ls in zip(paths,(ink,green,blue,violet,red),("-","--","-.",":","-")):
        for ax in (a,b):
            ax.plot(t*1000+150,y,color=col,ls=ls,label=lab)
    a.axvline(172,color=ink,ls=":",lw=1.)
    a.text(176,.65,"计划撤矩 172 ms",fontsize=10,color=ink,va="top")
    a.legend(loc="lower left",bbox_to_anchor=(.15,.04))
    b.axhline(0,color=ink,lw=.9)
    b.set_ylim(-.055,.202)
    setax(a,"（a）从同一真实状态分开","从起步算起 / ms","车身倾角 / °",(150,350))
    setax(b,"（b）撤矩后自由演化","从起步算起 / ms","车身倾角 / °",(750,1150))
    save(fig,"replan")


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("--plot",action="store_true")
    args=parser.parse_args()
    log = None
    if args.plot:
        log = np.loadtxt(HERE.parent/'public-data/timeseries/J2.csv.gz',
                         delimiter=',',skiprows=1,unpack=True)
    obs=filters()
    enc=encoder()
    timing()
    loops=[current(r,l) for r,l in ((.015,20e-6),(.015,50e-6),(.03,100e-6))]
    voltage()
    paths=replan()
    if args.plot:
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as cache:
            figures(log,obs,enc,loops,paths,cache)
    print("Chapter 3 checks passed.")


if __name__ == "__main__":
    main()
