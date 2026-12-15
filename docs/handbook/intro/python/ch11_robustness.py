"""第十一章。11A 两频反推，11B 两条等待队列，11C 有限力矩下重新规划。"""
import argparse
import math
from pathlib import Path

import numpy as np

T, H = .002, .0005
DEG, RPM = math.pi/180, math.pi/30
U, CAP = 1.6, 3000*RPM
G = 59.9354934
J, W = G*.052483054085, G*.000143251770164
DEMO = G, J, W
OLD = 56.64955150053123, 3.8913540414534977, .008528706672533849
BRIDGE = 31.183756587962346, 3.970101211294012, .008590301063906654
LATE = 59.93549340390091, 3.145597741926155, .0085858655257334
LAM = math.sqrt(G/J)
LAW = (.9624025050933873, 4.814332377644679, 1.1485699847787554,
       .00014253052374603898)
FREQ = np.array([.55, .70])


def phasors(t, y, freq=FREQ):
    """实信号的余弦基准复峰值。允许缺拍，联合拟合常量、趋势和指定频点。"""
    t, y, f = map(np.asarray, (t, y, freq))
    if (t.ndim != 1 or f.ndim != 1 or y.ndim not in (1, 2) or len(t) != len(y)
            or not len(f) or len(t) < 2+2*len(f) or np.any(np.diff(t) <= 0)
            or np.any(f <= 0) or not all(np.all(np.isfinite(a)) for a in (t,y,f))):
        raise ValueError("检查时间、样点与频率")
    a = 2*np.pi*t[:, None]*f
    X = np.column_stack((np.ones(len(t)), t-t.mean(), np.cos(a), np.sin(a)))
    b, _, rank, _ = np.linalg.lstsq(X, y, rcond=None)
    if rank != X.shape[1]:
        raise ValueError("各列不能独立确定")
    return b[2:2+len(f)]-1j*b[2+len(f):]


def identify(omega, y):
    w, y = np.asarray(omega), np.asarray(y)
    if (w.shape != (2,) or y.shape != (2,) or not np.isfinite([w,y]).all()
            or min(w) <= 0 or w[0] == w[1]):
        raise ValueError("需要两个不同的正角频率与两个有限纵坐标")
    x = w**2
    j = (y[1]-y[0])/(x[1]-x[0])
    return np.array([y[0]-j*x[0], j])


def synthetic(gain=1., tau=0.):
    """指定物理 G,J 与已知交付增益。用稳态特解合成，不让倒立对象自由运行。"""
    if not (np.isfinite([gain,tau]).all() and gain > 0 and tau >= 0):
        raise ValueError("增益须为正，时间常数须非负")
    g, j, _ = LATE
    t = T*np.arange(10000)
    w = 2*np.pi*FREQ
    u = np.array([.018, -.018j])
    q = 1j*w*gain*u/((g+j*w*w)*(1+1j*w*tau))
    wave = np.exp(1j*t[:, None]*w)
    records = np.real(wave@np.column_stack((u,q)))
    cmd, rate = phasors(t, records).T
    P = rate/cmd
    y = -w*(1/P).imag
    return P, y, identify(w, y)


def move(x, u, dt, model=DEMO, d=0.):
    """线性小角对象，角、速率、绝对轮速。dt 用秒。"""
    if not math.isfinite(dt) or dt < 0:
        raise ValueError("时长应有限非负")
    g,j,w = model
    lam = math.sqrt(g/j)
    th,q,om = x
    center = (u-d)/g
    a, b = math.cosh(lam*dt), math.sinh(lam*dt)
    return np.array([th+(a-1)*(th-center)+b*q/lam,
                     q*a+lam*b*(th-center), om+u*dt/w])


class Loop:
    """固定 172。imu 以 2 ms 为格，lag 以 0.5 ms 为格。队首先出。"""
    def __init__(self, imu=1, lag=1):
        if any(not isinstance(k, (int,np.integer)) or k < 0 for k in (imu,lag)):
            raise ValueError("等待格数应为非负整数")
        self.imu, self.lag = imu, lag
        self.n = 11+2*imu+lag

    def initial(self, degrees):
        z = np.zeros(self.n)
        z[0] = degrees*DEG
        z[5:5+self.imu] = z[0]
        z[7+2*self.imu] = z[0]
        return z

    def tick(self, z, limited=False, injection=0., noise=0., external=0.):
        """拍初读数。实验 11C 仅开基础限幅，三个外加量为零。"""
        th,q,om,e,v = z[:5]
        m = self.imu
        # 将新样本放到各历史队列的末端，抽走最左一项。
        y, *angles = [*z[5:5+m], th]
        qm, *rates = [*z[5+m:5+2*m], q]
        r, newer, estimate, previous, filtered, memory = z[5+2*m:11+2*m]
        qm += noise
        alpha = -math.expm1(-2*math.pi*.6*T)
        estimate += T*qm
        estimate += alpha*(y-estimate)
        b = math.tan(math.pi*8*T)
        filtered = ((1-b)*filtered+b*(previous+qm))/(1+b)
        a,bt,bq,bw = LAW
        raw = a*memory+bt*estimate+bq*filtered+bw*(r+qm)
        cmd = max(-U,min(U,raw)) if limited else raw
        queue = [*z[11+2*m:], *([cmd+injection]*4)]
        history = [*angles,*rates,newer,v,estimate,qm,filtered,cmd,*queue[4:]]
        for u in queue[:4]:
            th1,q1,om1 = move((th,q,om), u, H, d=external)
            displacement = H*(om+om1)/2-(th1-th)
            innovation = e+displacement-H*v
            e = (1-300*H)*innovation
            v += 150**2*H*innovation
            th,q,om = th1,q1,om1
        return np.array([th,q,om,e,v,*history]), raw, cmd

    def matrix(self):
        return np.column_stack([self.tick(col)[0] for col in np.eye(self.n)])


def mode(loop):
    roots = np.linalg.eigvals(loop.matrix())
    pole = roots[np.argmax(abs(roots))]
    return abs(pole), math.log(abs(pole))/T, abs(np.angle(pole))/(2*np.pi*T)


def scan(channel):
    if channel not in ("imu","lag"):
        raise ValueError("请选择 imu 或 lag")
    step = 2. if channel == "imu" else .5
    return np.array([(k*step,*mode(Loop(**{channel:k})))
                     for k in range(int(72/step)+1)])


def first(mask):
    indices = np.flatnonzero(mask)
    return int(indices[0]) if len(indices) else None


def modal_trace(loop, seconds=12.):
    """在最慢模态的实平面上起步。复特征向量转相位，使初始角为正峰。"""
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("观察时间应为正且有限")
    A = loop.matrix()
    roots, vectors = np.linalg.eig(A)
    i = np.argmax(abs(roots))
    vec = vectors[:,i]
    if abs(vec[0]) < 1e-14:
        raise ValueError("该模态在角度中不可见")
    state = (.01*DEG*vec/vec[0]).real
    t = T*np.arange(round(seconds/T)+1)
    angles = []
    for _ in t:
        angles.append(state[0]/DEG)
        state = loop.tick(state)[0]
    predicted = .01*roots[i]**np.arange(len(t))
    return t,np.array(angles),predicted


def run_track(degrees=1.45, limited=True, steps=400):
    if not math.isfinite(degrees) or not isinstance(steps,(int,np.integer)) or steps < 0:
        raise ValueError("初始角须有限，推进拍数应为非负整数")
    loop = Loop()
    z = loop.initial(degrees)
    rows = []
    for k in range(steps+1):
        nxt,raw,cmd = loop.tick(z, limited)
        th,q,om = z[:3]
        rows.append([k*T,th,q,om,om-q,th+q/LAM,raw,cmd,z[-1]])
        z = nxt
    return dict(zip("t th q om r xi raw cmd pending".split(),np.array(rows).T))


def events(tr, sign=1):
    """沿既有轨迹找指定一侧的首次触界。窗口末点只作采样。"""
    if sign not in (-1,1):
        raise ValueError("方向取正负一")
    limit = U/G
    sample = first(sign*tr["xi"] >= limit)
    clip = first(tr["raw"] != tr["cmd"])
    crossing = None
    for k,t in enumerate(tr["t"]):
        xi = sign*tr["xi"][k]
        if xi >= limit:
            crossing = t
            break
        if k+1 == len(tr["t"]):
            break
        for duration,u in ((H,tr["pending"][k]), (T-H,tr["cmd"][k])):
            c = sign*u/G
            end = c+(xi-c)*math.exp(LAM*duration)
            if end >= limit:
                crossing = t+math.log((limit-c)/(xi-c))/LAM
                break
            xi,t = end,t+duration
        if crossing is not None:
            break
    return crossing,sample,clip


def zeta(x, model=DEMO):
    g,j,w = model
    th,q,om = x
    return th+(j*q+w*(om-CAP))/math.sqrt(g*(j+w))


def high_speed(model):
    g,j,w = model
    start = (DEG,0.,2700*RPM)
    switch = -math.log1p(-g*DEG/U)/math.sqrt(g/j)
    def rpm(t):
        _,q,om = move(start,U,t,model)
        return (om-q)/RPM
    left,right = 0.,.4
    if rpm(right) < 3000:
        raise ValueError("窗口内未找到触限")
    for _ in range(55):
        mid = (left+right)/2
        if rpm(mid) < 3000:
            left = mid
        else:
            right = mid
    return switch*1000,rpm(switch),right*1000,zeta(move(start,U,.16,model),model)/DEG


def replan(tr, k, wait=H, duration=1.6, sign=1):
    """在 sign 指定的坐标系计算。−1 将原状态与输入同时反号。
    返回生效状态、未限幅需求、双向限幅试算终态和本坐标正满矩的 ζ。
    前三项乘 sign 可转回原方向。ζ 是单侧判据，应在所选坐标解释。
    """
    if (not isinstance(k,(int,np.integer)) or not 0 <= k < len(tr["t"])
            or not 0 <= wait <= H or
            not 0 < duration < math.inf or sign not in (-1,1)):
        raise ValueError("检查控制拍、在途时间、恒矩时长与正负侧")
    x = sign*np.array([tr[key][k] for key in ("th","q","om")])
    start = move(x, sign*tr["pending"][k], wait)
    xi = start[0]+start[1]/LAM
    demand = G*xi/(-math.expm1(-LAM*duration))
    trial = max(-U, min(U, demand))
    end = move(start, trial, duration)
    bound = zeta(move(start,U,duration))
    return start,demand,end,bound


def run():
    print("11A 周数",20*FREQ)
    for gain,tau in [(1,0),(1,.01),(1.1,.01)]:
        P,y,params = synthetic(gain,tau)
        print("增益、τ(s)、P、Y、等效 G、J、还原参数",gain,tau,P,y,params,gain*params)
    y = synthetic()[1]
    shifted = y*np.array([.98,1.02])
    g,j = identify(2*np.pi*FREQ,shifted)
    print("改动 Y 后",shifted,g,j,g/j)
    unit = (DEG,0.,100*RPM)
    states = [move(unit,.7*s,.1,np.array(DEMO)*s,.12*s) for s in (1.,1.2)]
    print("同步缩放前后，0.1 s 状态 SI",states)
    np.testing.assert_allclose(*states,atol=1e-13)

    print("11B 2 Hz 等 10 ms 相角",np.angle(np.exp(-2j*np.pi*2*.01),deg=True))
    print("名义 n、最大模、增长率、频率",Loop().n,*mode(Loop()))
    scans,traces = {},{}
    for key in ("imu","lag"):
        rows = scan(key)
        scans[key] = rows
        i = first(rows[:,2] >= 0)
        if i is None or i == 0:
            raise ValueError("扫描中没有稳定到不稳定的相邻点")
        print(key,"总等待 ms、最大模、增长率、频率\n",rows[i-1:i+1])
        for k in (i-1,i):
            curve = modal_trace(Loop(**{key:k}))
            traces[key,k] = curve
            print("12 s 包络比、逐拍与模态最大差 °",abs(curve[2][-1])/.01,
                  max(abs(curve[1]-curve[2].real)))

    print("11C 虚拟撤矩 ms、该时 rpm、虚拟触限 ms、160 ms 下界 °")
    for name,model in zip(("旧","桥接","后期","演示"),(OLD,BRIDGE,LATE,DEMO)):
        print(name,*high_speed(model))
    free,limited = run_track(limited=False),run_track()
    print("无限幅峰值、0.8 s 两组角度",free["cmd"].max(),free["th"][-1]/DEG,limited["th"][-1]/DEG)
    print("交点 s、首次触界采样拍、首次削顶拍",events(limited))
    for k in (8,9,10,17):
        print("ms、角°、速率°/s、ξ°、rpm、原始、限后、在途",k*2,
              *(limited[n][k]/DEG for n in ("th","q","xi")),limited["r"][k]/RPM,
              *(limited[n][k] for n in ("raw","cmd","pending")))
    for k,wait in ((8,H),(9,H),(9,0.)):
        x,u,end,z = replan(limited,k,wait)
        print("决策和生效 ms、ξ°、候选 N·m、按不超上限推进后角度与 rpm、满矩下界 °",
              k*2,k*2+wait*1000,(x[0]+x[1]/LAM)/DEG,u,end[0]/DEG,(end[2]-end[1])/RPM,z/DEG)
    return scans,traces,free,limited


def check(scans,traces,free,tr):
    close = np.testing.assert_allclose
    for gain in (1.,1.1):
        for tau in (0.,.01):
            close(synthetic(gain,tau)[2]*gain,LATE[:2],rtol=1e-12)
    w = 2*np.pi*FREQ
    y = synthetic()[1]
    close(y,LATE[0]+LATE[1]*w*w)
    close(identify(w,y*[.98,1.02])[1]-LATE[1],.02*y.sum()/np.diff(w*w)[0])
    t = T*np.arange(6000)
    mask = np.arange(len(t))%11 != 0
    signal = np.sin(w[0]*t)+.3*np.cos(w[1]*t)+4+t
    close(phasors(t[mask],signal[mask]),[-1j,.3],atol=1e-12)
    for key,border in (("imu",[64,66]),("lag",[67.5,68])):
        rows = scans[key]
        i = first(rows[:,2]>=0)
        close(rows[i-1:i+1,0],border)
        assert rows[i-1,1] < 1 < rows[i,1]
    for t,angles,predicted in traces.values():
        close(angles,predicted.real,atol=1e-8)
    for model in (DEMO,OLD,BRIDGE,LATE):
        switch,n,hit,z = high_speed(model)
        if model == BRIDGE:
            assert switch < hit and n < 3000
        else:
            assert switch > hit > 160 and z > 0
    cross,sample,clip = events(tr)
    assert (sample,clip)==(10,17)
    close(cross,.018657342,atol=1e-9,rtol=0)
    assert events(run_track(0.,steps=100))==(None,None,None)
    assert events(run_track(steps=9))==(None,None,None)
    assert events(run_track(2.,steps=0))[0]==0.
    close(free["th"][:clip+1],tr["th"][:clip+1])
    mirror = run_track(-1.45)
    close(events(mirror,-1),events(tr))
    for key in tr:
        if key!="t":
            close(mirror[key],-tr[key])
    for k,wait in [(8,H),(9,H),(9,0.)]:
        start,u,end,z = replan(tr,k,wait)
        close(replan(mirror,k,wait,sign=-1)[0],start)
        elapsed = k*T+wait
        assert U*elapsed/W+(1.45*DEG+U/G)*LAM*math.sinh(LAM*elapsed)<35*RPM
        if k==9 and wait==H:
            assert u>U and z>0 and start[0]+start[1]/LAM<U/G
        else:
            assert 0<u<U and start[0]+abs(start[1])/LAM<u/G
            close(end[0]+end[1]/LAM,0.,atol=1e-12)
            assert end[0]>0 and 0<end[2]<end[2]-end[1]<CAP
    # 不借助 move，直接从轮的角动量增量反查实际试算力矩。
    for duration in (1.6, .002):
        for sign in (1, -1):
            a, u, b, bound = replan(tr,9,H,duration,sign)
            c, v, d, other = replan(mirror,9,H,duration,-sign)
            for left,right in zip((a,u,b,bound),(c,v,d,other)):
                close(left,right)
            assert sign*u > U
            close(W*(b[2]-a[2])/duration, sign*U, rtol=1e-12)
        a,u,b,_ = replan(mirror,9,H,duration)
        assert u < -U
        close(W*(b[2]-a[2])/duration, -U, rtol=1e-12)
    for fn,args in [(replan,(tr,-1)),(replan,(tr,len(tr["t"]))),
                    (replan,(tr,8,H,0.)),(replan,(tr,8,H,math.nan)),
                    (replan,(tr,9,H,1.,0)),(replan,(tr,8,H*2)),
                    (run_track,(0.,True,-1)),(modal_trace,(Loop(),0.)),
                    (identify,([1,1],y)),(Loop,(-1,)),(move,([0,0,0],1,-1)),
                    (synthetic,(0,)),(replan,(tr,8,-H)),(phasors,([0,1],[0,0]))]:
        try:
            fn(*args)
        except ValueError:
            continue
        raise AssertionError("异常输入未拒绝")
    print("11A、11B、11C 检查通过")


def scipy_check(tr):
    from scipy.integrate import solve_ivp
    from scipy.linalg import expm
    from scipy.optimize import brentq

    A = np.array([[0,1,0,0],[G/J,0,0,-1/J],[0,0,0,1/W],[0,0,0,0]])
    def flip(t):
        x = np.array([1.45*DEG,0.,0.])
        for k in range(len(tr["t"])):
            for dt,u in [(H,tr["pending"][k]),(T-H,tr["cmd"][k])]:
                x = (expm(A*min(t,dt))@np.r_[x,u])[:3]
                t -= dt
                if t<=0:
                    return x[0]+x[1]/LAM-U/G
        raise ValueError("超出记录")
    crossing = brentq(flip,.018,.020,xtol=1e-14)
    assert abs(crossing-events(tr)[0])<1e-12
    print("矩阵指数与求根，交点 ms",1000*crossing)
    for k,wait in ((8,H),(9,H),(9,0.)):
        start,u,end,_ = replan(tr,k,wait)
        trial = np.clip(u,-U,U)
        test = solve_ivp(lambda t,x: [x[1], (G*x[0]-trial)/J, trial/W],
                         (0.,1.6),start,method="DOP853",atol=1e-14,rtol=1e-12)
        assert test.success
        error = abs(test.y[:,-1]-end)
        print("分段积分终点绝对差 SI",error)
        assert max(error)<1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    for name in ("check","plot","scipy"):
        options.add_argument("--"+name,action="store_true")
    args = parser.parse_args()
    data = run()
    check(*data)
    if args.scipy:
        scipy_check(data[-1])
    elif not args.check:
        import matplotlib
        if args.plot:
            matplotlib.use("Agg")
        from matplotlib import pyplot as plt
        from ch11_figures import draw
        figures = draw(*data)
        if args.plot:
            folder = Path(__file__).resolve().parents[1]/"figures"
            folder.mkdir(exist_ok=True)
            for name,fig in figures.items():
                fig.savefig(folder/(name+".png"),dpi=150)
                plt.close(fig)
                print(name)
        else:
            plt.show()


if __name__=="__main__":
    main()
