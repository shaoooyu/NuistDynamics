"""第5章。默认复算模型，--plot 重绘本章 PNG，使用方法见附录 B。"""
from pathlib import Path
from dataclasses import dataclass, replace
from itertools import product
from tempfile import TemporaryDirectory
import argparse
import math as m
import os
import numpy as np
from numpy.testing import assert_allclose as close

HERE = Path(__file__).resolve().parents[1]
T, H, DT = .002, .0005, .00005
RAD, RPM = m.pi/180, m.pi/30
G0, AJ, AW = 59.9354934, .052483054085, .000143251770164
J0, W0, CAD = G0*AJ, G0*AW, .008352841
GAINS = {
    "172": (.9624025050933873, 4.814332377644679, 1.1485699847787554, .00014253052374603898),
    "J1": (.9624025050933873, 5.295765615409147, 1.3208554824955686, .00014253052374603898),
    "RF2": (.9628702410149612, 5.224317089550924, 1.5048087124904521, .00030365417299043436),
    "D50": (.9654175046545351, 4.8363523031844124, 1.4795050718450469, .0003342611605364439),
}


@dataclass(frozen=True)
class Case:
    law: str = "172"
    wheel: float = 1.
    scale: float = 1.
    slow: float = 0.             # Hz per section, zero for fixed reference
    fast: int = 0                # 0 means absent here, only profiles 2 and 3 used
    learn: bool = False          # linear: continuous learning; hybrid: gated
    imu: int = 1                 # 2 ms samples
    rx: int = 2
    lag: int = 1                 # 0.5 ms samples
    fc: float = 8.
    observer: bool = True
    encoder: bool = True
    rl: tuple = ()               # R, L or instantaneous gain after transport
    emf: bool = False            # speed-dependent q-axis voltage, no voltage clipping
    gain: float = 1.
    G: float = G0
    J: float = J0
    W: float = W0


RL = (.015, 50e-6)
KT = .032                       # assumed peak dq torque constant, Nm/A
KE = 2*KT/3                     # volts per mechanical rad/s
MAIN = {k: Case(k) for k in ("P3", *GAINS)}
J = Case("J1", wheel=1.75)
SLOW = replace(J, slow=.5, learn=True)
BOTH = replace(SLOW, fast=2)
F3 = Case(slow=.4, fast=3, learn=True)
RELEASE = {law: replace(BOTH,law=law,wheel=1.) for law in ('RF2','D50')}
AUDIT = dict(P3=MAIN["P3"], L0=Case(), D50=Case("D50"), fast3=F3,
             **{"D50+F3": replace(F3, law="D50"), "D50x1.5": Case("D50", scale=1.5)})


def ideal(c):
    return replace(c, imu=0, rx=0, lag=0, observer=False, encoder=False, rl=())


def alpha(f):
    return -m.expm1(-2*m.pi*f*T)


def sat(x, lim):
    return max(-lim, min(x, lim))


def guard(raw, r, R, beta, eta, vel, bt, a, fast):
    """Stationary projection with residual rollback; zero trim."""
    def upper(speed):
        return min(1.6, .00835*max(0., 3000*RPM-speed)/.5)
    lo, hi = min(-upper(-r), raw), max(upper(r), raw)

    def move(bias):
        step = sat(sat(beta+bias, RAD)-R, 1.5*RAD*T)
        if fast is None:
            return step, max((raw-hi)/bt, min(step, (raw-lo)/bt))

        def allowed(f):
            v = raw-bt*step*f+(1-a)*(fast(R+step*f)-fast(R))
            return lo <= v <= hi
        if allowed(1.):
            return step, step
        l, h = 0., 1.
        for _ in range(16):
            mid = (l+h)/2
            if allowed(mid):
                l = mid
            else:
                h = mid
        return step, step*l

    trial = sat(eta+T*vel, .04*RAD)
    if abs(beta+trial)>RAD and (beta+trial)*vel>0:
        trial = eta
    ask, ok = move(trial)
    if vel*(ask-ok)>0:
        trial = eta
        ask, ok = move(eta)
    return R+ok, trial, float(ask!=ok)


def flow(c, dt, th, q, w, u, d):
    lam = m.sqrt(c.G/c.J)
    ch, sh = m.cosh(lam*dt), m.sinh(lam*dt)
    drift = th+(d-u)/c.G
    return (th+(ch-1)*drift+sh*q/lam, q*ch+lam*sh*drift, w+dt*u/c.W)


def substep(c):
    """Lift 10 current samples, mechanics with left-held current, and one PLL step."""
    dim = 3+2*c.encoder+3*bool(c.rl)
    assert not c.emf or c.rl
    if c.rl:
        R, L = c.rl
        ar = m.exp(-DT*R/L)
        b1 = -m.expm1(-(DT-3859/170e6)*R/L)/R
        b0 = (1-ar)/R-b1

    def advance(z):
        th, q, w = z[:3]
        old = th
        ref, d = z[-2:]
        if c.rl:
            i, integ, v0 = z[dim-3:dim]
            integral = 0.
            for _ in range(10):
                integral += DT*(w+.5*DT*c.gain*i/c.W)
                err = ref-i
                integ += DT*40*err
                v1 = .060*err+integ+.015*ref
                # i, v0, v1 are all scaled by KT. The EMF acts over BOTH voltage windows.
                emf = KT*KE*(w-q) if c.emf else 0.
                th, q, w = flow(c, DT, th, q, w, c.gain*i, d)
                i, v0 = ar*i+b0*v0+b1*v1-(b0+b1)*emf, v1
            current = [i, integ, v0]
        else:
            th, q, w = flow(c, H, th, q, w, c.gain*ref, d)
            current = []
        pll = []
        if c.encoder:
            e, speed = z[3:5]
            # With current dynamics use the exact integral of the piecewise-linear speed.
            disp = H*(z[2]+w)/2 if not c.rl else integral
            innovation = e+disp-(th-old)-H*speed
            pll = [(1-300*H)*innovation, speed+150**2*H*innovation]
        return [th, q, w, *pll, *current]
    return dim, np.array([advance(z) for z in np.eye(dim+2)]).T


class Loop:
    """Only active coordinates. x is sampled before the controller reads the sensors."""
    def __init__(self, c, hybrid=False):
        self.c, self.hybrid = c, hybrid
        self.n0, self.sub = substep(c)
        self.p3 = c.law=="P3"
        self.obs = not self.p3 and c.observer
        self.filt = not self.p3 and c.fc>0
        assert not c.fast or c.slow and c.fast in (2,3)
        assert not c.learn or c.slow
        assert not self.p3 or not c.slow
        self.n = (self.n0+2*c.imu+c.rx+c.lag+int(self.obs)+2*self.filt+int(not self.p3)
                  +7*bool(c.slow)+6*bool(c.fast)+(c.fast==3)+2*c.learn+int(hybrid and c.learn))
        self.p = self.n0+2*c.imu+c.rx+int(self.obs)+2*self.filt
        if not self.p3:
            a,b,d,w = GAINS[c.law]
            self.K = (1-c.scale*(1-a), c.scale*b, c.scale*d, c.scale*c.wheel*w)

    def speed_taps(self, x):
        """Read-only r, PLL, publication proxy and consumed r for the nominal 2-tick queue."""
        assert self.c.encoder and self.c.rx == 2
        rx = self.n0 + 2*self.c.imu  # oldest first, before the current shift
        return np.array([x[2]-x[1], x[4], x[rx+1], x[rx]])

    def step(self, x, inp=(0.,0.,0.)):
        c, hybrid = self.c, self.hybrid
        inj, noise, ext = inp
        th,q,w = x[:3]
        idx = self.n0
        state = []
        def delay(value, count):
            nonlocal idx
            if not count:
                return value
            idx += count
            state.extend(x[idx-count+1:idx])
            state.append(value)
            return x[idx-count]

        y, qm = delay(th,c.imu), delay(q,c.imu)+noise
        r = delay(x[4] if c.encoder else w-q,c.rx)
        om = r+qm
        obs = y
        if self.obs:
            obs = (1-alpha(.6))*(x[idx]+T*qm)+alpha(.6)*y
            idx += 1
            state.append(obs)
        qf = qm
        if self.filt:
            t = m.tan(m.pi*c.fc*T)
            qf = ((1-t)*x[idx+1]+t*(x[idx]+qm))/(1+t)
            idx += 2
            state.extend((qm,qf))

        def estimate(f):
            nonlocal idx
            l = alpha(f)
            first = x[idx:idx+3]
            second = x[idx+3:idx+6]
            y1 = first+l*(np.array([obs,qm,om])-first)
            change = l*(y1-second)
            y2 = second+change
            state.extend(y1)
            state.extend(y2)
            idx += 6
            return y2[0]-(AJ*change[1]+AW*change[2])/T

        ref = target = blocked = 0.
        if self.p3:
            raw = 8.5*(qm+11.765*(y+.000035*om))
            cmd = sat(raw,1.6) if hybrid else raw
        else:
            a,bt,bq,bw = self.K
            p = x[idx]
            idx += 1
            ip = len(state)
            state.append(0.)
            if c.slow:
                ref = x[idx]
                idx += 1
                state.append(0.)
            fast = None
            if c.fast:
                bf = estimate(2.)
                if c.fast==3:
                    lead = x[idx]+alpha(4)*(bf-x[idx])
                    state.append(lead)
                    idx += 1
                    bf += .5*(bf-lead)
                def fast(R):
                    v = .85*G0*(R-bf)
                    return sat(v,.6) if hybrid else v
                target = fast(ref)
            raw = a*p+bt*(obs-ref)+bq*qf+bw*om+(1-a)*target
            cmd = sat(raw,1.6) if hybrid else raw
            state[ip] = cmd
            if c.slow:
                beta = estimate(c.slow)
                vel = eta = 0.
                if c.learn:
                    lp,eta = x[idx:idx+2]
                    idx += 2
                    lp += alpha(.1)*(om-lp)
                    if hybrid:
                        quiet = min(1000,x[idx]+1)
                        idx += 1
                        if abs(qf)>.3*RAD or abs(obs-ref)>.25*RAD or raw!=cmd:
                            quiet,lp = 0.,om
                    if not hybrid or quiet>=1000:
                        vel = -4.4e-6*lp-.1*eta
                if hybrid:
                    new,eta,blocked = guard(raw,r,ref,beta,eta,vel,bt,a,fast)
                else:
                    eta += T*vel
                    new = beta+eta
                state[ip+1] = new
                if c.learn:
                    state.extend((lp,eta))
                    if hybrid:
                        state.append(quiet)
        total = cmd+inj
        queue = [*x[idx:], total,total,total,total]
        state.extend(queue[4:])
        z = np.empty(self.n0+2)
        z[:self.n0],z[-1] = x[:self.n0],ext
        for j in range(4):
            z[-2] = queue[j]
            z[:self.n0] = self.sub@z
        nxt = np.array([*z[:self.n0],*state])
        assert len(nxt)==self.n
        out = np.array([total,cmd,th,w-q,raw,ref,target,blocked])
        return nxt,out

    def matrices(self):
        assert not self.hybrid
        n = self.n
        col = [np.concatenate(self.step(v[:n],v[n:])) for v in np.eye(n+3)]
        abcd = np.array(col).T
        return abcd[:n,:n],abcd[:n,n:],abcd[n:,:n],abcd[n:,n:]


def poles(c):
    A = Loop(c).matrices()[0]
    z = np.linalg.eigvals(A)
    return z[np.argsort(-abs(z))]


def dominant(c):
    root = poles(c)[0]
    return m.log(abs(root))/T, abs(np.angle(root))/(2*m.pi*T)


def response(c, f):
    A,B,C,D = Loop(c).matrices()
    z = np.exp(2j*m.pi*T*np.atleast_1d(f))
    out = []
    for zz in np.array_split(z, max(1,len(z)//120)):
        x = np.linalg.solve(zz[:,None,None]*np.eye(len(A))-A,np.broadcast_to(B,(len(zz),*B.shape)))
        out.append(np.diagonal(C[:3]@x+D[:3],axis1=1,axis2=2))
    return np.concatenate(out).T


def trajectory(c, hybrid=True, count=14001, load=.32, angle=0.):
    loop = Loop(c,hybrid)
    x = np.zeros(loop.n)
    x[0] = angle*RAD
    if angle:
        assert not c.slow
        x[loop.n0:loop.n0+c.imu] = x[0]
        if loop.obs:
            x[loop.p-2*loop.filt-1] = x[0]
    rows = []
    for k in range(count):
        ext = load if 1000<=k<7000 else 0.
        q = x[1]
        x,y = loop.step(x,(0.,0.,ext))
        rows.append([k*T,*y,q])
    return dict(zip('t total u th r raw R F guard q'.split(),np.array(rows).T))


def stats(tr):
    n = tr['r']/RPM
    sl = slice(1000,7000)
    i = 7000+np.argmax(abs(n[7000:]))
    j = 1000+np.argmax(n[sl])
    return (n[j],tr['t'][j],max(abs(tr['u'][sl])),n[6999],n[i],tr['t'][i],
            max(abs(tr['th'][sl]))/RAD,sum(tr['u']!=tr['raw']),sum(tr['guard']))


def trace_sine(c):
    """Check all complex gains by actual time marching from zero, one port at a time."""
    loop = Loop(c)
    A,B,C,D = loop.matrices()
    errs = []
    for j,f in enumerate([2.,20.,1.]):
        z = np.exp(2j*m.pi*T*f)
        x = np.zeros(loop.n)
        acc = 0j
        for k in range(45000):
            r = np.zeros(3)
            wave = np.exp(2j*m.pi*T*f*k)
            r[j] = wave.real
            nxt,y = loop.step(x,r)
            if k%1001==0:
                close(A@x+B@r,nxt,atol=1e-11)
                close(C@x+D@r,y,atol=1e-11)
            if k>=42500:
                acc += y[j]*wave.conjugate()
            x = nxt
        g = response(c,f)[j,0]
        errs.append(abs(2*acc/2500-g))
        if not loop.p3 and j<2:
            X = np.linalg.solve(z*np.eye(loop.n)-A,B[:,j])
            close(z*X[loop.p]+(j==0),g,atol=1e-10)
    print('direct cosine vs matrix (S, N, D)',errs)
    assert max(errs)<1e-7


def modal(c):
    """Free response from the static loaded equilibrium; project one isolated root only."""
    A,B,C,D = Loop(c).matrices()
    x = np.linalg.solve(np.eye(len(A))-A,B[:,2]*.032)
    close((C@x)[2:4],[-.032/G0,0.],atol=1e-9)
    eig,V = np.linalg.eig(A)
    eig2,U = np.linalg.eig(A.T)
    idx = np.argmax(abs(eig))
    assert abs(eig[idx].imag)<1e-12
    z = eig[idx].real
    gap_z = min(abs(np.delete(eig,idx)-z))
    assert gap_z>1e-5
    v = V[:,idx].real
    u = U[:,np.argmin(abs(eig2-z))].real
    close(u@A,z*u,atol=1e-10)
    close(A@v,z*v,atol=1e-10)
    coeff = (C@v)*(u@x)/(u@v)
    # Independent spectral projection by integrating the resolvent around this root.
    circle = .3*gap_z*np.exp(2j*m.pi*np.arange(32)/32)
    proj = np.mean([h*np.linalg.solve((z+h)*np.eye(len(A))-A,x) for h in circle],axis=0)
    close(C@proj,coeff,rtol=1e-7,atol=1e-10)
    print('isolated mode projection error rpm',abs(C[3]@proj-coeff[3])/RPM)
    y = []
    loaded = np.zeros_like(x)
    xe = x.copy()
    gap = 0.
    load_rpm = []
    for k in range(6001):
        y.append(C@x)
        load_rpm.append((loaded[2]-loaded[1])/RPM)
        gap = max(gap,max(abs(loaded+x-xe)))
        loaded = A@loaded+B[:,2]*.032
        x = A@x
    y = np.array(y)
    t = np.arange(len(y))*T
    n = y[:,3]/RPM
    close(load_rpm,-n,atol=1e-8,rtol=0)
    assert gap<1e-9
    print('mirrored steps',c.law,max(load_rpm),min(n),'state mismatch',gap)
    slow = coeff[3]/RPM*z**np.arange(len(y))
    i = np.argmin(n)
    times = [t[i+np.where(n[i:]>=a*n[i])[0][0]] for a in (.8,.2)]
    close(times[1]-times[0],{'RF2':1.370,'D50':1.138}[c.law],atol=1e-10)
    print('release',c.law,'sigma, slow deg/rpm, min rpm at, 80/20, interval',
          m.log(z)/T,coeff[2]/RAD,coeff[3]/RPM,n[i],t[i],times,times[1]-times[0])
    print('1 2 3 5 s, theta and rpm',np.round(np.c_[y[:,2]/RAD,n][[500,1000,1500,2500]],6))
    return t,y[:,2]/RAD,n,slow


def check_return(c):
    """Independent harmonic balance for nominal slow/fast cases at the command cut."""
    assert (c.imu,c.rx,c.lag,c.rl)==(1,2,1,())
    f = 1.55
    z = np.exp(2j*m.pi*f*T)
    # Prescribe unit m. One old and three new substeps. Solve mechanical modes
    # theta +/- q/lambda and Omega directly with end = z * start.
    lam = m.sqrt(G0/J0)
    cmd = np.array([1/z,1,1,1])
    def part(rate):
        return -m.expm1(rate*H)/G0*(cmd@np.exp(rate*H*np.arange(3,-1,-1)))/(z-m.exp(rate*T))
    pos,neg = part(lam),part(-lam)
    om = H*sum(cmd)/W0/(z-1)
    theta,q = (pos+neg)/2,lam*(pos-neg)/2
    # Sum four position increments through the 2-state PLL.
    feed = np.array([1-300*H,150**2*H])
    pll = np.diag([0.,1.])+np.outer(feed,[1,-H])
    driven = np.zeros(2,complex)
    for u in cmd:
        old = (pos+neg)/2
        pos += m.expm1(lam*H)*(pos-u/G0)
        neg += m.expm1(-lam*H)*(neg-u/G0)
        disp = H*(om+.5*H*u/W0)-((pos+neg)/2-old)
        om += H*u/W0
        driven = pll@driven+feed*disp
    speed = np.linalg.solve(z*np.eye(2)-np.linalg.matrix_power(pll,4),driven)[1]

    # Independent unit errors at the three sensor inputs, after their queues.
    y,gyro,r = np.eye(3)
    rho = m.exp(-2*m.pi*.6*T)
    obs = ((1-rho)*y+rho*T*gyro)/(1-rho/z)
    t = m.tan(m.pi*8*T)
    filt = gyro*t*(1+1/z)/(1+t-(1-t)/z)
    wheel = r+gyro
    def low(hz):
        a = m.exp(-2*m.pi*hz*T)
        return (1-a)/(1-a/z)
    base = obs-(1-1/z)*(AJ*gyro+AW*wheel)/T
    eta = -T*4.4e-6*low(.1)*wheel/(1-(1-.1*T)/z)
    ref = (low(.5)**2*base+eta)/z
    fast = .85*G0*(ref-low(2)**2*base) if c.fast else 0.
    a,bt,bq,bw = GAINS['J1']
    ctrl = (bt*(obs-ref)+bq*filt+1.75*bw*wheel+(1-a)*fast)/(1-a/z)
    li,lg,lr = -ctrl*np.array([theta/z,q/z,speed/z**2])
    for case,ret in [(c,li+lg+lr),(replace(c,imu=2),(li+lg)/z+lr),
                     (replace(c,rx=5),li+lg+lr/z**3),(replace(c,lag=81),(li+lg+lr)/z**20)]:
        close(1/response(case,f)[0,0]-1,ret,rtol=0,atol=1e-9)
    close(response(c,f)[1,0],ctrl[1]/(1+li+lg+lr),atol=1e-9,rtol=0)
    print('1.55 Hz: separate angle, gyro, encoder returns',li,lg,lr)


def scan():
    for c in (SLOW,BOTH):
        check_return(c)
        # Separate the two parallel return paths by shifting just the IMU.
        z = np.exp(2j*m.pi*1.55*T)
        def loop_gain(case):
            return 1/response(case,1.55)[0,0]-1
        L = loop_gain(c)
        Li = (loop_gain(replace(c,imu=2))-L)/(1/z-1)
        Lw = L-Li
        close(Li/z**20+Lw,loop_gain(replace(c,imu=21)),atol=1e-9)
        close(L/z**20,loop_gain(replace(c,lag=81)),atol=1e-9)
        print('1.55 Hz: Li, Lw (mag, degrees), distances extra 40ms',
              abs(Li),np.angle(Li)/RAD,abs(Lw),np.angle(Lw)/RAD,
              abs(1+Li/z**20+Lw),abs(1+L/z**20))
    scans = {}
    for label,c in [('172',Case()),('D50',MAIN['D50']),('慢参考',SLOW),('快慢协同',BOTH)]:
        for key,end,factor in [('imu',36,2.),('lag',150,.5)]:
            sv = np.array([dominant(replace(c,**{key:i})) for i in range(end+1)])
            i = np.where(sv[:,0]>=0)[0][0]
            print(label,key,'last stable/first unstable ms, sigmas, frequency',
                  (i-1)*factor,i*factor,*sv[i-1:i+1,0],sv[i,1])
            scans[label,key] = np.arange(len(sv))*factor,sv[:,0]
    # March a real perturbation on each side of the D50 oscillatory crossing.
    for i in (23,24):
        c = Case("D50",imu=i)
        loop = Loop(c)
        A = loop.matrices()[0]
        eig,V = np.linalg.eig(A)
        p = np.argmax(abs(eig))
        x = V[:,p].real
        for _ in range(5000):
            x = loop.step(x)[0]
        close(x,(V[:,p]*eig[p]**5000).real,atol=1e-8)
        print('D50 common delay ms, envelope ratio at 10 s',2*i,abs(eig[p])**5000)
    return scans


def historical_grid():
    """复建历史扫描，保留原研究的重力取值与成对的重心、车身惯量。"""
    mg = 15.8*9.80665
    bodies = [(.30*mg,2.),(G0,J0),(.45*mg,4.)]
    unstable = {'P3':12,'L0':0,'D50':12,'fast3':0,'D50+F3':5,'D50x1.5':4}
    for name,case in AUDIT.items():
        filters = [8] if name=='P3' else [4,8,12]
        grid = product(bodies,[CAD,.0095],[.75,1.,1.15],[1,3,6],[2,5],filters)
        rates = [dominant(replace(case,G=g,J=j,W=w,gain=gain,imu=imu,rx=rx,fc=fc))[0]
                 for (g,j),w,gain,imu,rx,fc in grid]
        count = np.count_nonzero(np.array(rates)>=0)
        print('historical grid, total, unstable',name,len(rates),count)
        assert len(rates)==108*len(filters) and count==unstable[name]


def local_changes():
    for c in (Case(),Case("D50")):
        corner = replace(c,G=15.8*9.7949*.30,J=2.,W=CAD,imu=6,rx=2,gain=1.15,fc=4)
        for d in (corner,replace(corner,imu=1),replace(corner,fc=8),replace(corner,J=J0)):
            print('corner',c.law,d.imu,d.fc,d.J,dominant(d))
    for name,c in [('172',Case()),('D50',Case("D50")),('both',BOTH)]:
        for key,vals in [('G',[.85*G0,1.15*G0]),('J',[.8*J0,1.2*J0]),('W',[CAD,.0095]),
                         ('gain',[.75,1.15]),('rx',[1,5]),('rl',[RL,(.03,100e-6)])]:
            pairs = []
            for val in vals:
                d = replace(c,**{key:val})
                pairs.extend([dominant(d)[0],max(abs(response(d,FREQ)[0]))])
            print(name,key,'sigma, Ms',np.round(pairs,5))


FREQ = np.geomspace(.002,240,1800)


def channels():
    items = {**MAIN,**{name+' combo':case for name,case in RELEASE.items()},'J×1.75':J,'慢参考':SLOW,'快慢协同':BOTH,'fast3':F3,'D50+F3':AUDIT['D50+F3']}
    curves = {}
    for name,c in items.items():
        s,n,d = abs(response(c,FREQ))
        i = np.argmax(s)
        exact = response(c,[1.,20.])
        print(name,'Ms, Hz, |N20|, |D1|, angle D1, Npeak, Npeak Hz',
              np.round([s[i],FREQ[i],abs(exact[1,1]),abs(exact[2,0]),np.angle(exact[2,0])/RAD,
                        max(n),FREQ[n.argmax()]],7))
        curves[name] = (s,n,d)
    return curves


def load_impulse(tr):
    """Integrate held torque up to (but excluding) the sample at peak relative speed."""
    start = 1000
    peak = start+np.argmax(tr['r'][start:7000])
    cmd = start+np.argmax(abs(tr['u'][start:7000]))
    impulse = T*m.fsum(tr['u'][start:peak])  # synchronous, instantaneous unit delivery only
    omega = tr['r']+tr['q']
    close(impulse,W0*(omega[peak]-omega[start]),rtol=0,atol=1e-13)
    print('synchronous: peak command Nm, time, peak rpm, time, impulse Nm s',
          tr['u'][cmd],cmd*T,tr['r'][peak]/RPM,peak*T,impulse)
    return tr['u'][cmd],impulse


def load_cases():
    traces = []
    synchronous = []
    for c,base in zip((J,SLOW,BOTH),(1082.36955,391.996746,318.417923)):
        cases = [ideal(c),replace(c,encoder=False,rx=0),replace(c,rx=0),c,
                 replace(c,rl=RL),replace(c,rl=RL,imu=6),replace(c,rl=RL,gain=.8)]
        for i,case in enumerate(cases):
            tr = trajectory(case)
            values = stats(tr)
            if i==0:
                close(values[0],base,atol=1e-5)
                if c.slow:
                    synchronous.append(load_impulse(tr))
            if i==4 and c.slow:
                traces.append(tr)
                if c.fast:
                    print('combined 0.2 s (theta deg, R deg, F, u, rpm)',
                          [tr[k][1100]/v for k,v in zip(['th','R','F','u','r'],[RAD,RAD,1,1,RPM])])
            assert values[-1]==values[-2]==0 and max(abs(tr['F']))<.6
            print('load',c.slow,c.fast,i,np.round(values[:7],6))
    change = 100*(np.divide(synchronous[1],synchronous[0])-1)
    close(change,[1.48,-18.77],atol=.005)
    print('command peak and net impulse change %',change)
    return traces


def amps_step(rl, current, ref, speed, integrator, voltage):
    """Independent electrical calculation in A and V, old and new PWM windows."""
    R,L = rl
    wait = 3859/170e6
    err = ref-current
    integrator += 40*DT*err
    new = .060*err+integrator+.015*ref
    for v,h in ((voltage,wait),(new,DT-wait)):
        current += ((v-KE*speed)/R-current)*(-m.expm1(-h*R/L))
    return current,integrator,new


def current_peaks():
    for rl in (RL,(.030,100e-6)):
        current = integral = voltage = 0.
        y = []
        for _ in range(1001):
            y.append(current)
            current,integral,voltage = amps_step(rl,current,1.,0.,integral,voltage)
        # Compare every tenth current sample with the lifted torque-scaled block.
        n,block = substep(Case(rl=rl))
        x = np.zeros(n+2)
        x[-2] = KT
        for sample in y[::10]:
            close(x[n-3]/KT,sample,atol=1e-12)
            x[:n] = block@x
        close(y[-1],1.,atol=1e-8)
        print('current step RL, peak, ms',rl,max(y),1000*DT*np.argmax(y))


def fine_motion(tr, emf):
    """Check the mechanical input of each control interval in physical electrical units.
    Re-anchor mechanical states at each tick, preserving the electrical history.
    """
    c = replace(BOTH,rl=RL,emf=emf)
    rows = []
    i = integ = volt = 0.
    err = np.zeros(3)
    for k in range(1000,7000):
        th,q = tr['th'][k],tr['q'][k]
        om = tr['r'][k]+q
        for j in range(40):
            # One encoder interval of command delay. Load enters the body immediately.
            ref = tr['u'][k-int(j<10)]/KT
            if not emf:
                rows.append((k*T+j*DT,th,q,om,KT*i))
            nxt,integ,volt = amps_step(RL,i,ref,om-q if emf else 0.,integ,volt)
            th,q,om = flow(c,DT,th,q,om,KT*i,.32)
            i = nxt
        err = np.maximum(err, np.abs([th-tr['th'][k+1],q-tr['q'][k+1],
                                      om-q-tr['r'][k+1]]))
    assert max(err)<1e-10
    print('max per-tick errors (theta, q, r), EMF',emf,err)
    if emf:
        return
    t,th,q,om,u = np.array(rows).T
    ext = G0*th+.32
    ir,iw = np.argmax(om-q),np.argmax(om)
    isample = 1000+np.argmax(tr['r'][1000:7000])
    slopes = [a/W0-(ext[ir]-a)/J0 for a in u[ir-1:ir+1]]
    assert slopes[0]>0>slopes[1] and u[iw-1]>0>u[iw]
    # Interior of a held step: r'' = -G*q/J. Check any stationary maxima
    # bracketed by endpoint slopes and bound all intervals with a q zero.
    left = u[:-1]/W0-(ext[:-1]-u[:-1])/J0
    right = u[:-1]/W0-(ext[1:]-u[:-1])/J0
    possible = ((left>0)&(right<0)) | (q[:-1]*q[1:]<=0)
    assert np.all((om-q)[:-1][possible]+DT*(abs(left[possible])+
                  DT*G0/J0*np.max(abs(q))) < (om-q)[ir])
    ih = np.flatnonzero((ext[:-1]>0)&(ext[1:]<=0))[0]
    lo,hi = 0.,DT
    for _ in range(45):
        mid = (lo+hi)/2
        angle = flow(c,mid,th[ih],q[ih],om[ih],u[ih],.32)[0]
        if G0*angle+.32>0:
            lo = mid
        else:
            hi = mid
    print('peak r, sampled r, Omega, first H max (s)',
          t[ir],tr['t'][isample],t[iw],t[ih]+mid)
    print('peak r rpm, one-sided slopes, adjacent torques at Omega peak',
          (om[ir]-q[ir])/RPM,slopes,u[iw-1:iw+1])


def coupling(traces):
    current_peaks()
    for c,base in zip((SLOW,BOTH),traces):
        coupled = trajectory(replace(c,rl=RL,emf=True))
        b,v = stats(base),stats(coupled)
        assert v[-1]==v[-2]==0
        print('emf off/on, rpm, command Nm',c.fast,b[0],v[0],b[2],v[2])
        if c.fast:
            fine_motion(base,False)
            fine_motion(coupled,True)


def last_decision(tr):
    """Replan from the unchanged prefix of Fig. 5-6, including pending torque."""
    lam = m.sqrt(G0/J0)
    steps, cap = 800, 1.6
    for k,wait,possible,expected in (
        (8,H,True,(1.52377489,1.59545597,2848.70)),
        (9,H,False,(1.52916401,1.60109861,2858.49)),
        (9,0.,True,(1.52781232,1.59968333,2857.81)),
    ):
        start = (tr['th'][k],tr['q'][k],tr['r'][k]+tr['q'][k])
        th,q,om = flow(Case(),wait,*start,tr['u'][k-1],0.)
        xi = th+q/lam
        demand = G0*xi/(-m.expm1(-lam*steps*T))
        u = min(demand,cap)
        assert (demand<=cap)==possible and xi<cap/G0
        # Exact solution in the two body modes vs four held substeps per tick.
        a,b = xi-u/G0,th-q/lam-u/G0
        assert max(a,b)<0  # negative body acceleration throughout the hold
        state = th,q,om
        rows = [state]
        for _ in range(steps):
            for _ in range(4):
                state = flow(Case(),H,*state,u,0.)
            rows.append(state)
        t = T*np.arange(steps+1)
        plus,minus = a*np.exp(lam*t),b*np.exp(-lam*t)
        exact = np.column_stack((u/G0+(plus+minus)/2,lam*(plus-minus)/2,om+t*u/W0))
        close(rows,exact,rtol=0,atol=1e-9)
        end,v,w = exact[-1]
        rpm = (w-v)/RPM
        zeta = end+(J0*v+W0*(w-3000*RPM))/m.sqrt(G0*(J0+W0))
        # From release of the support through the queue, bound even intersample r.
        elapsed = k*T+wait
        qbound = (1.45*RAD+cap/G0)*lam*m.sinh(lam*elapsed)
        assert max(abs(tr['u'][:k]))<=cap and cap*elapsed/W0+qbound<35*RPM
        close([xi/RAD,demand],expected[:2],rtol=0,atol=6e-9)
        close(rpm,expected[2],rtol=0,atol=.005)
        assert -3000*RPM<om-q<w-v<3000*RPM
        if possible:
            close(end+v/lam,0.,atol=1e-13)
            assert end>0 and 0<w<w-v  # free decay: r decreases to w
        else:
            assert zeta>0
            close(zeta/RAD,.60202,atol=5e-6)
        print('decision/effective ms, xi deg, held Nm, end theta deg, rpm, zeta deg',
              k*T*1000,elapsed*1000,xi/RAD,u,end/RAD,rpm,zeta/RAD)


def limits():
    trials = [trajectory(Case(),hybrid,401,0.,1.45) for hybrid in (False,True)]
    z = trials[1]
    last_decision(z)
    lam = m.sqrt(G0/J0)
    xi = z['th']+z['q']/lam
    i = np.flatnonzero(xi>=1.6/G0)[0]
    j = np.flatnonzero(z['raw']!=z['u'])[0]
    assert (i,j)==(10,17)
    # Reconstruct the divergent component directly, independently of flow().
    value, crossing = xi[0], None
    for k in range(j):
        close(value,xi[k],rtol=0,atol=1e-14)
        for offset,dt,u in ((0.,H,z['u'][k-1] if k else 0.),(H,T-H,z['u'][k])):
            end = value+m.expm1(lam*dt)*(value-u/G0)
            if value<1.6/G0<=end:
                crossing = k*T+offset+m.log((1.6-u)/(G0*value-u))/lam
            value = end
    close(crossing*1000,18.657342,atol=1e-6)
    close(z['r'][i]/RPM,12.8,atol=.05)
    close(trials[0]['th'][:j+1],z['th'][:j+1])
    print('continuous crossing, first sampled violation, first clipped command (ms)',
          crossing*1000,i*T*1000,j*T*1000)
    for k in (i-1,i,j):
        print('time, angle deg, q deg/s, xi deg, u, rpm',k*T,z['th'][k]/RAD,z['q'][k]/RAD,
              xi[k]/RAD,z['u'][k],z['r'][k]/RPM)
    print('peak unconstrained, theta at .8 s',max(trials[0]['u']),*[t['th'][-1]/RAD for t in trials])
    # Same transport. First 0.5 ms of zero; 350 held ticks followed by zero.
    initial = (1.45*RAD,0.,0.)
    x = flow(Case(),H,*initial,0.,0.)
    amp = G0*(x[0]+x[1]/lam)/(-m.expm1(-lam*.7))
    end = flow(Case(),.7,*x,amp,0.)
    close(end[0]+end[1]/lam,0,atol=1e-13)
    assert amp<1.6 and amp/W0 > (1.6+G0*max(x[0],initial[0]))/J0
    print('alternative amp, end angle deg, rpm, final rpm',amp,end[0]/RAD,
          (end[2]-end[1])/RPM,end[2]/RPM)
    # driver_motor.c: taper the smaller limit, then truncate in units of 2 mA.
    def braking_target(rpm, session):
        return m.trunc(-min(25., session)*sat(rpm/300., 1.)*500)/500
    targets = [braking_target(150, 50), braking_target(150, 10), sat(braking_target(150, 50), 10)]
    close(targets, [-12.5, -5., -10.])
    print('brake 150 rpm: default, lower session, reversed order (A)',targets)
    w = 3000*RPM
    extra = .032*50**2/(2*250)
    energy = .5*CAD*w**2
    print('braking J, extra rpm, new J, capacitance at 24/26V',energy,
          extra/CAD/RPM,.5*CAD*(w+extra/CAD)**2,*[2*energy/(28**2-v**2) for v in (24,26)])
    return trials


def symmetry(gated):
    """Compare step responses, a finite pulse, and a separate gated trajectory."""
    c = replace(BOTH,rl=RL)
    A,B,C,_ = Loop(c).matrices()
    N,K = 6000,4000
    xe = np.linalg.solve(np.eye(len(A))-A,B[:,2]*.32)
    state = np.zeros_like(xe)
    tail = xe.copy()
    load,unload = [],[]
    for _ in range(N+K+1):
        load.append((C[3]@state)/RPM)
        unload.append((C[3]@tail)/RPM)
        state = A@state+B[:,2]*.32
        tail = A@tail
    load,unload = np.array(load),np.array(unload)
    close(load,-unload,atol=1e-8,rtol=0)
    linear = trajectory(c,False,count=1000+N+K+1)
    def events(tr):
        n = tr['r'][1000:]/RPM
        return n[:K+1],n[N:N+K+1]
    rise,fall = events(linear)
    gr,gf = events(gated)
    close(rise,load[:K+1],atol=1e-8,rtol=0)
    close(rise+fall,load[N:],atol=1e-8,rtol=0)
    # Find a nearly zero speed on the return through zero, not the instant of loading.
    n = 2000+np.argmin(abs(load[2000:3001]))
    xn = xe-np.linalg.matrix_power(A,n)@xe
    after = C[3]@np.linalg.matrix_power(A,500)@xn/RPM
    close(after,load[n+500]-load[500],atol=1e-8)
    print('near zero: hold s, rpm, release +1s, asymptotic +1s, difference',
          n*T,load[n],after,unload[500],after-unload[500])
    for name,a,b in [('linear',rise,fall),('gated',gr,gf)]:
        print('12 s',name,'rise/fall peaks, sum at 0/1/3 s',
              max(a),min(b),(a+b)[[0,500,1500]])
    return np.arange(K+1)*T,rise,unload[:K+1],rise+fall,gr+gf


def figures(cache, modes, curves, scans, traces, trials, mirror):
    os.environ['MPLCONFIGDIR'] = cache
    import book_plot as book
    plt = book.setup()
    ink, blue, green, red, violet, gray = book.INK, book.BLUE, book.TEAL, book.RED, book.VIOLET, book.GRAY

    def save(fig,name):
        book.export(fig, "ch05_" + name)

    fig,ax = plt.subplots(2,2,figsize=(11,6.7),layout='constrained')
    for (t,th,n,slow),label,col in zip(modes,('RF2 组合','D50 组合'),(blue,red)):
        for a,y in zip(ax.flat,(th,n,slow,n-slow)):
            a.plot(t,y,color=col,label=label,ls="-" if col==blue else "--")
            a.set_xlim(0,7)
            a.axhline(0,color=gray,lw=.7)
    for a,title in zip(ax.flat,['车身倾角（°）','飞轮相对转速（rpm）','最慢实根的轮速分量（rpm）','其余模态合计（rpm）']):
        a.set_title(title,loc='left')
    for a in ax[1]:
        a.set_xlabel('撤载后时间（s）')
    ax[0,0].legend(loc='lower right')
    save(fig,'modes')

    fig,ax = plt.subplots(3,1,figsize=(10.5,8.7),layout='constrained',sharex=True)
    for name,col,style in zip(('P3','172','D50','慢参考','快慢协同'),(gray,blue,violet,green,red),
                              ('--','-','-.','--','-')):
        for a,y in zip(ax,curves[name]):
            a.loglog(FREQ,y,style,color=col,label='三 P' if name=='P3' else name)
    ax[0].set_xlim(.02,100)
    ax[0].set_ylim(.065,9)
    ax[1].set_ylim(.06,160)
    ax[2].set_ylim(5e-7,.095)
    ax[0].axhline(1,color=gray,lw=.75)
    ax[0].legend(loc='upper right',ncol=2,fontsize=10)
    for a,y in zip(ax,['|S|  （无量纲）','|N|  [N·m/(rad/s)]','|D|  [rad/(N·m)]']):
        a.set_ylabel(y)
    ax[2].set_xlabel('扰动频率（Hz）')
    save(fig,'channels')

    fig,ax = plt.subplots(1,2,figsize=(11.3,4.4),layout='constrained',sharey=True)
    for a,key,title in zip(ax,('imu','lag'),('角度与陀螺共同延迟','命令传输等待')):
        for name,col,ls in zip(('172','D50','慢参考','快慢协同'),(blue,violet,green,red),('-','-.','--','-')):
            t,y = scans[name,key]
            a.plot(t,y,ls,color=col,label=name)
            i = np.flatnonzero(y>=0)[0]
            a.plot(t[i],y[i],'o',ms=5,color=col)
        a.set(xlabel=title+'（ms）',ylim=(-1.55,.72),xlim=(0,t[-1]))
        a.axhspan(0,.72,color='#fbe9de',alpha=.6)
        a.axhline(0,color=gray,lw=.9)
    ax[0].set_ylabel('最大增长率（1/s）')
    ax[0].legend(ncol=2,loc='upper left')
    save(fig,'delay')

    fig,ax = plt.subplots(3,1,figsize=(10.5,7.6),layout='constrained',sharex=True)
    for tr,label,col in zip(traces,('慢参考','快慢协同'),(green,red)):
        t = tr['t']-2
        for a,y in zip(ax,(tr['u'],tr['th']/RAD,tr['r']/RPM)):
            a.plot(t,y,color=col,label=label,ls="-" if col==red else "--")
            a.set_xlim(0,3.5)
    ax[0].legend()
    ax[0].set_ylim(-.23,.79)
    ax[2].set_ylim(-20,445)
    ax[1].axhline(-.32/G0/RAD,color=gray,lw=1,ls='--')
    for a,title in zip(ax,('基础命令（N·m）','倾角（°）','相对转速（rpm）')):
        a.set_ylabel(title)
    ax[-1].set_xlabel('挂载后时间（s）')
    save(fig,'load')

    fig,ax = plt.subplots(1,3,figsize=(11.6,4.7),layout='constrained')
    for tr,col,ls,label in zip(trials,(blue,red),('--','-'),('无限幅','限幅并写回')):
        t = tr['t']*1000
        ax[0].plot(t,tr['th']/RAD,ls,color=col,label=label)
        ax[1].plot(t,tr['u'],ls,color=col)
    ax[0].legend(loc='lower left')
    ax[1].axhline(1.6,color=gray,lw=1,ls=':')
    for a,label,xmax in zip(ax,('倾角（°）','基础命令（N·m）','发散分量（°）'),(800,300,60)):
        a.set(xlim=(0,xmax),xlabel='时间（ms）')
        a.set_title(label,loc='left')
    a = ax[2]
    xi = (tr['th']+tr['q']/m.sqrt(G0/J0))/RAD
    a.plot(t,xi,color=red)
    a.set_ylim(1.44,1.585)
    a.axhline(1.6/G0/RAD,color=gray,lw=1,ls='--')
    cross = np.flatnonzero(xi >= 1.6/G0/RAD)[0]
    clip = np.flatnonzero(tr['u'] != tr['raw'])[0]
    assert (cross,clip)==(10,17)
    for i,txt,xy in [(cross,'已越界',(2,1.565)),(clip,'首次削顶',(19,1.465))]:
        a.plot(t[i],xi[i],'o',color=red)
        a.annotate(f'{t[i]:.0f} ms  {txt}',(t[i],xi[i]),xytext=xy,fontsize=10,arrowprops={'arrowstyle':'->','color':gray})
    save(fig,'capture')

    t,rise,fall,linear_gap,gated_gap = mirror
    fig,ax = plt.subplots(2,1,figsize=(10,6.2),sharex=True,layout='constrained')
    ax[0].plot(t,rise,color=blue,label='从无载平衡点加载')
    ax[0].plot(t,fall,color=red,label='充分持载后撤载')
    ax[0].set_ylabel('相对转速（rpm）')
    ax[0].set_title('固定线性闭环，两个事件从各自的平衡状态开始',loc='left')
    ax[1].plot(t,np.zeros_like(t),'--',color=gray,lw=1.5,label='充分持载，线性')
    ax[1].plot(t,linear_gap,color=blue,label='持载 12 s，线性')
    ax[1].plot(t,gated_gap,color=red,label='持载 12 s，含门控')
    ax[1].set_title('把相同经过时间的两段转速相加，镜像曲线的和为零',loc='left')
    ax[1].set(xlim=(0,8),ylim=(-19,2),ylabel='两段转速之和（rpm）',xlabel='距加载或撤载的时间（s）')
    ax[0].legend(loc='upper right')
    ax[1].legend(loc='lower right')
    save(fig,'symmetry')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plot',action='store_true')
    args = parser.parse_args()
    for c in (replace(ideal(Case()),fc=0),ideal(Case()),*MAIN.values(),J,
              replace(SLOW,learn=False),SLOW,BOTH,replace(BOTH,rl=RL)):
        z = poles(c)
        assert abs(z[0])<1.
        print(c.law,len(z),'leading rates',np.round(np.log(z[:5]+0j)/T,5))
    modes = [modal(c) for c in RELEASE.values()]
    curves = channels()
    for c in (MAIN['P3'],Case(),replace(BOTH,rl=RL)):
        trace_sine(c)
    scans = scan()
    historical_grid()
    local_changes()
    traces = load_cases()
    coupling(traces)
    mirror = symmetry(traces[1])
    trials = limits()
    if args.plot:
        with TemporaryDirectory() as cache:
            figures(cache,modes,curves,scans,traces,trials,mirror)
    print('Chapter 5 checks passed.')


if __name__=='__main__':
    main()
