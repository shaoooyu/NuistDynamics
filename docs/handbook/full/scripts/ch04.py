"""第4章。默认复算模型，--record 核对公开 J1 片段，--plot 重绘本章 PNG，使用方法见附录 B。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import argparse
import math as m
import os
import subprocess
import numpy as np
from numpy.testing import assert_allclose as check

HERE = Path(__file__).resolve().parents[1]
T, DEG, RPM = .002, m.pi/180, m.pi/30
G, A, B = 59.9354934, .052483054085, .000143251770164
J, W = G*A, G*B             # command-equivalent demonstration model
a, bt, bq, bw = .9624025050933873, 5.295765615409147, 1.3208554824955686, .00014253052374603898*1.75
KF, KI, LEAK = .85*G, 4.4e-6, .10
STEP = 1.5*DEG*T
LIMIT = 1.6


def clip(x, lim):
    return max(-lim, min(lim, x))


def alpha(f):
    return -m.expm1(-2*m.pi*f*T)


class Estimate:
    def __init__(self, f):
        self.h = alpha(f)
        self.first = None

    def tick(self, theta, q, omega):
        x = np.array([theta, q, omega])
        if self.first is None:
            self.first, self.second = x.copy(), x.copy()
        self.first += self.h*(x-self.first)
        change = self.h*(self.first-self.second)
        self.second += change
        return self.second[0] - (A*change[1]+B*change[2])/T


def bounds(r):
    def cap(v):
        return min(LIMIT, .00835*max(0.,3000*RPM-v)/.5)
    return -cap(-r), cap(r)


def protect(raw, r, step, offset, fast):
    lo, hi = bounds(r)
    lo, hi = min(lo,raw), max(hi,raw)
    if fast is None:
        return max((raw-hi)/bt, min((raw-lo)/bt,step))

    def allowed(fraction):
        inc = fraction*step
        trial = raw-bt*inc+(1-a)*(fast(offset+inc)-fast(offset))
        return lo <= trial <= hi
    if allowed(1.):
        return step
    left, right = 0., 1.
    for _ in range(16):
        mid = (left+right)/2
        if allowed(mid):
            left = mid
        else:
            right = mid
    return left*step


def advance(raw, r, offset, beta, eta, velocity, fast):
    trial = clip(eta+T*velocity,.04*DEG)
    if (abs(beta+trial)>DEG and (beta+trial)*velocity>0):
        trial = eta

    def move(bias):
        step = clip(clip(beta+bias,DEG)-offset,STEP)
        return step,protect(raw,r,step,offset,fast)

    step, accepted = move(trial)
    rollback = velocity*(step-accepted)>0
    if rollback:
        trial = eta
        step, accepted = move(eta)
    return offset+accepted,trial,step,accepted,rollback


def exercise_guard():
    r = 2700*RPM
    fast = lambda R: clip(KF*(R+.5*DEG),.6)
    upper = bounds(r)[1]
    raw = upper-.00009
    p = (raw-bw*r-(1-a)*fast(0))/a
    offset,eta,step,accepted,back = advance(raw,r,0.,-.3*DEG,0.,-KI*r,fast)
    slope = bt-(1-a)*KF
    assert back and eta==0 and abs(accepted+.00009/slope)<STEP/65536
    print("guard: p, fast, cap, raw, full, step deg, accepted deg, projected",
          p,fast(0),upper,raw,raw-slope*step,step/DEG,accepted/DEG,raw-slope*accepted)
    for direction in (1,-1):
        target = lambda R: direction*fast(direction*R)
        for path in (None,target):
            over = direction*(upper+.1)
            assert protect(over,direction*r,-direction*STEP,0,path)==0.
            assert protect(over,direction*r,direction*STEP,0,path)==direction*STEP
    # A range violation blocks outward learning, but ordinary slew limiting does not.
    for beta, expected in ((-1.1*DEG,0.),(-.3*DEG,-T*KI*r)):
        new,bias,_,_,back = advance(0.,r,0.,beta,0.,-KI*r,fast)
        assert not back and new==-STEP
        check(bias,expected,atol=1e-15)
    return p


def rk4_step(theta,q,om,u,d,h):
    """One independent mechanical step, held command; integrate external impulse too."""
    def rhs(x):
        ext = G*x[0]+d
        return np.array([x[1],(ext-u)/J,u/W,ext])
    x = np.array([theta,q,om,0.])
    k1 = rhs(x)
    k2 = rhs(x+h*k1/2)
    k3 = rhs(x+h*k2/2)
    k4 = rhs(x+h*k3)
    return x+h*(k1+2*k2+2*k3+k4)/6


def simulate(mode, load=.32, *, rk4=False):
    """Stationary J1. Mode 0 fixed, 1 equilibrium, 2 equilibrium + fast profile 2."""
    lam = m.sqrt(G/J)
    c, s = m.cosh(lam*T), m.sinh(lam*T)
    t8 = m.tan(m.pi*8*T)
    eq, quick = Estimate(.5), Estimate(2.)
    theta = q = om = prev = qf = p = off = eta = lp = blend = 0.
    quiet = 0
    series = []
    for k in range(14001):
        d = load if 1000<=k<7000 else 0.
        r = om-q
        qf = (t8*(q+prev)+(1-t8)*qf)/(1+t8) if k else q
        prev = q
        beta_f = quick.tick(theta,q,om) if mode==2 else 0.
        blend = min(1.,blend+2*T)
        fast = (lambda R: blend*clip(KF*(R-beta_f),.6)) if mode==2 else None
        target = fast(off) if fast else 0.
        raw = a*p+bt*(theta-off)+bq*qf+bw*om+(1-a)*target
        u = clip(raw,LIMIT)
        beta = eq.tick(theta,q,om) if mode else 0.
        new, bias, blocked = off, eta, False
        if mode:
            if abs(qf)>.3*DEG or abs(theta-off)>.25*DEG or raw!=u:
                quiet,lp = 0,om
            else:
                quiet = min(2000,quiet+2)
                lp += alpha(.1)*(om-lp)
            v = -KI*lp-LEAK*eta if quiet>=2000 else 0.
            if k:
                new,bias,step,accepted,_ = advance(raw,r,off,beta,eta,v,fast)
                blocked = step!=accepted
        series.append((k*T,d,theta,q,om,r,qf,off,new,beta,beta_f,eta,bias,target,p,raw,u,
                       quiet,blocked))
        p,off,eta = u,new,bias
        if rk4:
            theta,q,om,_ = rk4_step(theta,q,om,u,d,T)
            continue
        # Exact zero-order hold. External torque acts only on the body.
        eq_angle = (u-d)/G
        theta,q,om = (theta+(c-1)*(theta-eq_angle)+s*q/lam,
                      c*q+lam*s*(theta-eq_angle),om+u*T/W)
    z = dict(zip("t d theta q om r qf R next beta bf eta bias fast p raw u quiet guard".split(),
                 np.array(series).T))
    check(z["next"][:-1],z["R"][1:])
    check(np.diff(z["om"]),T*z["u"][:-1]/W,atol=1e-12)
    # Exact within-step area of theta; total momentum changes by external impulse only.
    origin = (z["u"][:-1]-z["d"][:-1])/G
    area = (T*origin + s/lam*(z["theta"][:-1]-origin)
            + (c-1)/lam**2*z["q"][:-1])
    check(np.diff(J*z["q"]+W*z["om"]), G*area+T*z["d"][:-1],atol=2e-13 if rk4 else 2e-15)
    if rk4:
        return z
    assert np.max(abs(z["r"]))<3000*RPM
    print("mode, guard count, clipped count",mode,sum(z["guard"]),sum(z["u"]!=z["raw"]))
    for sl in (slice(1000,7000),slice(7000,None)):
        n = z["r"][sl]/RPM
        idx = np.argmax(abs(n))
        print("rpm peak,time,last; max |tilt deg|, |u|, |fast|",n[idx],z["t"][sl][idx],
              n[-1],max(abs(z["theta"][sl]))/DEG,max(abs(z["u"][sl])),max(abs(z["fast"][sl])))
    return z


def exchange(z):
    """Use the first loading transient. All moments refer to the command-equivalent model."""
    t,th,q,om,r,u,d = (z[n] for n in ('t','theta','q','om','r','u','d'))
    ext = G*th+d
    start = np.flatnonzero((u[1:]<0)&(u[:-1]>0)&(d[1:]>0))[0]+1
    j = np.flatnonzero((ext[:-1]>0)&(ext[1:]<=0)&(d[1:]>0))[0]
    i = slice(1000,7000)
    assert start==1000+np.argmax(om[i])==1000+np.argmax(r[i])
    # The one-sided slopes at the sampled maximum also bracket the continuous peak.
    slopes = [v/W-(ext[start]-v)/J for v in u[start-1:start+1]]
    assert slopes[0]>0>slopes[1]
    lam = m.sqrt(G/J)
    def within(h):
        c,s = m.cosh(lam*h),m.sinh(lam*h)
        z0 = (u[j]-d[j])/G
        return np.array([z0+c*(th[j]-z0)+s*q[j]/lam,
                         c*q[j]+lam*s*(th[j]-z0),om[j]+u[j]*h/W])
    lo,hi = 0.,T
    for _ in range(50):
        mid = (lo+hi)/2
        if G*within(mid)[0]+d[j]>0:
            lo = mid
        else:
            hi = mid
    h = (lo+hi)/2
    theta_b,q_b,om_b = within(h)
    t_b = t[j]+h
    check(theta_b,-d[j]/G,atol=1e-15)
    check([t[start],t_b],[3.024,3.103],rtol=0,atol=.0005)
    assert np.all(q[start:j+2]<0) and np.all(u[start:j+1]<0) and np.all(ext[start:j+1]>0)
    assert np.all(np.diff(th[start:j+2])<0)
    body = J*(q_b-q[start])
    wheel = W*(om_b-om[start])
    impulse = T*u[start:j].sum()+h*u[j]
    check(wheel,impulse,atol=1e-14)
    x = [th[start],q[start],om[start]]
    external = 0.
    for k in range(start,j+1):
        *x,delta = rk4_step(*x,u[k],d[k],T if k<j else h)
        external += delta
    check(x,[theta_b,q_b,om_b],rtol=0,atol=2e-12)
    check([body,wheel,body+wheel],[external-impulse,impulse,external],rtol=0,atol=1e-12)
    assert body>external>0>wheel
    print("switch, crossing s, spacing ms, r slopes",t[start],t_b,1000*(t_b-t[start]),slopes)
    print("delta Jq, W*Omega, H (mN m s)",1000*body,1000*wheel,1000*external)
    print("crossing q deg/s",q_b/DEG)
    for k in [1500,start-1,start,1530,1550,j,j+1]:
        print("s, theta deg, q deg/s, n_rel, n_abs, u, ext, body torque", t[k],
              th[k]/DEG,q[k]/DEG,r[k]/RPM,om[k]/RPM,u[k],ext[k],ext[k]-u[k])
    return start,t_b


def steady_and_memory(z, slow):
    K = bt/bw
    limit = .04*DEG
    fraction = KI*K/(LEAK+KI*K)
    threshold = limit/fraction
    e = .1*DEG
    states = (0.,-fraction*e,-limit)
    speeds = [K*(e+eta)/RPM for eta in states]
    check(speeds,[353.86,182.95,212.32],rtol=0,atol=.005)
    print("residual threshold and free eta deg, equilibrium rpm",threshold/DEG,states[1]/DEG,speeds)
    for error in (-e,-threshold,-e/2,0.,e/2,threshold,e):
        eta = clip(-fraction*error,limit)
        om = K*(error+eta)
        check(clip(eta-T*(KI*om+LEAK*eta),limit),eta,atol=1e-15)
        if abs(error)>threshold:
            assert (KI*om+LEAK*eta)*eta<0

    # Same state/offset history, separate memory from k=0. No mechanical feedback.
    k = 1100
    drive = bt*(z['theta']-z['R'])+bq*z['qf']+bw*z['om']
    contributions = (1-a)*z['fast']
    bypass = np.empty(k+1)
    p = z['p'][0]
    assert z['qf'][k]>.3*DEG and z['quiet'][k]==0 and z['bias'][k]==z['eta'][k]
    angles = [z[key][k]/DEG for key in ('qf','R','next')]
    check(angles,[.433757,-.039804,-.040447],atol=5e-7)
    print("learning held: qf deg/s, applied and next offsets deg",*angles)
    for i in range(k+1):
        p = a*p+drive[i]
        bypass[i] = p
    assert max(abs(bypass))<LIMIT and max(abs(z['raw'][:k+1]))<LIMIT
    old = np.dot(a**np.arange(k,0,-1),contributions[:k])
    direct = contributions[k]
    check(z['u'][k]-bypass[k],old+direct,atol=1e-13)
    check(z['u'][k]-direct,a*z['p'][k]+drive[k])
    print("fast target, direct, earlier, sum, bypass, full, slow, closed-loop difference",
          z['fast'][k],direct,old,old+direct,bypass[k],z['u'][k],slow['u'][k],z['u'][k]-slow['u'][k])


def theory():
    for memory in (a,1-1.2*(1-a),.9628702410149612,.9654175046545351):
        print("memory, 0.60 Nm contribution",memory,(1-memory)*.6)
    print("J1 rpm, coupling, steady reduction (slow, fast+slow)",
          .1*DEG*bt/bw/RPM,bt-(1-a)*KF,
          *[LEAK/(LEAK+KI*x/bw) for x in (bt,bt-(1-a)*KF)])
    n = .32/G*bt/bw/RPM
    print("load angle deg, steady rpm, zero-angle duration s",-.32/G/DEG,n,W*3000*RPM/.32)
    print("positive and negative reserve rpm, unscaled DC gain",3000-n,3000+n,1/(1-a))
    check([n,3000-n,3000+n],[1082.5,1917.5,4082.5],atol=.05)
    for f in (.4,.5,2.):
        h = alpha(f)
        print("LP Hz, alpha, delay s, Nyquist derivative",f,h,2*T*(1-h)/h,2/T*(h/(2-h))**2)
        # The step follows zero priming. A nonzero first sample seeds both stages.
        est = Estimate(f)
        assert est.tick(.01,2.,3.)==.01
        est = Estimate(f)
        est.tick(0.,0.,0.)
        k = np.arange(1,1001)
        step = [est.tick(1.,0.,0.) for _ in k]
        check(step,1-(1+k*h)*(1-h)**k,rtol=0,atol=1e-13)
    # Exact sinusoidal speed mismatch for an isolated torque component.
    w = 2*m.pi*2
    tau = .014
    D = np.exp(-1j*w*T)
    deriv = (1-D)/(1j*w*T)
    leak = .4/G*(1+W/J)*abs(1-np.exp(-1j*w*tau))
    print("delay error deg (unfiltered, 0.5 Hz, 2 Hz)",leak/DEG,
          *[leak/DEG*abs(deriv*(alpha(f)/(1-(1-alpha(f))*D))**2) for f in (.5,2.)])
    print("moving: mean interval, fallback deg",120/20,-4.4e-6*30*501*T/DEG)
    # Torque-only contributions: qdot=-u/J, Omegadot=u/W. Reconstruct
    # Omega from a delayed relative speed and an undelayed body gyro.
    for f in (.5,2.):
        est = Estimate(f)
        sync = Estimate(f)
        samples, cancelled = [], []
        for k in range(6000):
            q = -.4*m.sin(w*k*T)/(J*w)
            r_old = .4*(1/W+1/J)*m.sin(w*(k*T-tau))/w
            samples.append(est.tick(0.,q,r_old+q))
            cancelled.append(sync.tick(0.,q,-J*q/W))
        check(cancelled,0.,atol=1e-14)
        measured = 2*abs(np.fft.rfft(samples[-1000:])[4])/1000
        predicted = leak*abs(deriv*(alpha(f)/(1-(1-alpha(f))*D))**2)
        check(measured,predicted,rtol=1e-9)


# Host-only harness. Compile the unmodified balance kernel in a temporary directory.
HARNESS = r"""
#include <stdio.h>
#include <assert.h>
#include "app_balance.c"
#include "app_moving_bias.h"
// Isolate the stationary learning gates with a nonzero initial residual.
static void check_learning(const app_balance_tuning_t *c){
    enum { BASE, FINAL, MOTION, IDENT, WAIT, ADMIT };
    for(int test=BASE;test<=ADMIT;test++){
        app_balance_configure(c);
        app_balance_input_t in={.reaction_wheel_speed_rad_s=10,
            .previous_final_clipped=test==FINAL,.identification_active=test==IDENT};
        eq_initialized=true;
        eq_candidate=0;
        eq_quiet_ms=test==WAIT ? 1996 : 1998;
        eq_residual=0.0001f;
        eq_wheel_lp=0;
        app_balance_debug.equilibrium=(app_equilibrium_debug_t){.beta_rad=-.003f};
        app_balance_debug.lqr=(app_lqr_debug_t){.flags=test==BASE ? APP_LQR_CLIPPED : 0};
        equilibrium_advance(&in,.002f,10,test==MOTION ? .01f : 0,0);
        assert(eq_quiet_ms==(test==ADMIT ? 2000U : test==WAIT ? 1998U : 0U));
        if(test<WAIT) assert(eq_wheel_lp==10);
        else assert(eq_wheel_lp>0 && eq_wheel_lp<10);
        if(test==ADMIT) assert(eq_residual<.0001f);
        else assert(eq_residual==.0001f);
        if(test==IDENT) assert(eq_candidate==0);
        else assert(eq_candidate<0);
    }
}
int main(void){
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=c.observer.mode=c.filter.mode=c.slow.mode=c.equilibrium.mode=2;
    c.lqr_feedback_profile=1; c.lqr_wheel_scale=1.75f;
    c.equilibrium.cutoff_hz=.5f;
    c.fast_profile=c.fast_mode=c.equilibrium_moving_mode=2;
    app_balance_configure(&c);
    app_balance_input_t in={0};
    float r=2700*RAD_S_PER_RPM;
    in.reaction_wheel_speed_rad_s=r;
    eq_initialized=true; eq_quiet_ms=2000; eq_wheel_lp=r;
    app_balance_debug.equilibrium.beta_rad=-.3f*0.01745329252f;
    fast_blend=1;
    app_balance_debug.fast.beta_rad=-.5f*0.01745329252f;
    app_balance_debug.lqr.raw_nm=.52455597315f;
    equilibrium_advance(&in,.002f,r,0,0);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_TORQUE_GUARD);
    assert(app_balance_debug.equilibrium.flags&APP_EQ_RESIDUAL_HELD);
    assert(eq_residual==0);
    printf("%.10g ",eq_candidate);
    float upper=APP_EQUILIBRIUM_JW_MIN*(c.wheel_limit_rpm*RAD_S_PER_RPM-r)/
                APP_EQUILIBRIUM_RESERVE_HORIZON_S;
    float raw=upper+.10f, step=-c.equilibrium.slew_rad_s*.002f;
    float g=reference_guard(raw,0,step,-1.6f,upper,app_balance_lqr_coefficients(&c).angle);
    float projected=reference_raw(raw,0,g);
    assert(projected==raw && g<=0 && g>=step);
    printf("%.12g %.12g %.12g %.12g ",raw,g,projected,g/step*65536);
    check_learning(&c);
    app_balance_configure(&c);
    in=(app_balance_input_t){.reaction_wheel_speed_rad_s=30,.moving_reference_selected=true,
        .moving_feedback_valid=true};
    for(int k=0;k<1500;k++) app_balance_update(&in,2);
    assert(app_balance_debug.fast.flags&APP_FAST_MOVE_FALLBACK);
    printf("%.10g ",app_balance_debug.slow_next_rad);
    float handoff=app_balance_debug.slow_next_rad;
    in.moving_reference_selected=false;
    app_balance_update(&in,2);
    assert(handoff==app_balance_debug.slow_next_rad);
    app_moving_bias_reset();
    app_moving_bias_input_t b={.rear_enabled=true,.rear_output_enabled=true,.rear_valid=true,
        .target_rpm=20,.rear_rpm=20,.wheel_rad_s=30};
    int count=0;
    do {
        app_moving_bias_update(&b,&c,2);
        count++;
        assert(count<=3600);
    } while(!app_moving_bias_update_allowed());
    printf("%d %.10g\n",count,app_moving_bias_debug.mean_rad_s);
    app_balance_configure(&c);
    in=(app_balance_input_t){0};
    while(scanf("%f %f %f",&in.roll_rad,&in.roll_rate_rad_s,&in.reaction_wheel_speed_rad_s)==3){
        float u=app_balance_update(&in,2);
        printf("%.10g %.10g %.10g %.10g\n",u,app_balance_debug.slow_next_rad,
            app_balance_debug.equilibrium.beta_rad,app_balance_debug.fast.applied_nm);
    }
    return 0;
}
"""


def host(z, root):
    with TemporaryDirectory() as tmp:
        exe = str(Path(tmp)/'tick.exe')
        env = dict(os.environ,TMP=tmp,TEMP=tmp,TMPDIR=tmp)
        subprocess.run(['gcc','-std=c11','-O2','-IUser','-x','c','-','User/app_moving_bias.c',
                        'User/app_observer.c','User/pid.c','-lm','-o',exe],
                       cwd=root,env=env,input=HARNESS,text=True,check=True)
        series = ''.join('%.15g %.15g %.15g\n'%r for r in zip(z['theta'],z['q'],z['r']))
        out = subprocess.run([exe],cwd=tmp,env=env,input=series,stdout=subprocess.PIPE,text=True,check=True)
    top, body = out.stdout.split('\n',1)
    g,raw,tiny,projected,cells,moving,k,mean = np.fromstring(top,sep=' ')
    print("C: projected deg, 3 s fallback deg, first mean time, mean",g/DEG,moving/DEG,k*T,mean)

    print("C: over budget Nm, allowed deg, projected Nm, grid cells",raw,tiny/DEG,projected,cells)
    check(raw,.62464597,atol=1e-7)
    check(tiny/DEG,-.003*cells/65536,atol=1e-12)
    assert cells==int(cells) and projected==raw
    check(g/DEG,-.00152545,atol=2e-6)
    check([moving,k*T,mean],[-KI*30*501*T,7,30],rtol=2e-5)
    firmware = np.fromstring(body,sep=' ').reshape((-1,4))
    replay = np.stack([z[key] for key in ('u','next','beta','fast')],axis=1)
    errors = np.max(abs(firmware-replay),axis=0)
    print("C replay max differences Nm, rad, rad, Nm",errors)
    assert np.all(errors<[1e-4,1e-6,1e-6,1e-4])


def plot(zs, log, events, temp):
    os.environ['MPLCONFIGDIR'] = temp
    import book_plot as book
    plt = book.setup()
    ink, blue, green, red, purple, gray = book.INK, book.BLUE, book.TEAL, book.RED, book.VIOLET, book.GRAY
    def save(fig,key):
        book.export(fig, "ch04_" + key)
    fig,(ax,bx)=plt.subplots(1,2,figsize=(11,3.65),layout='constrained')
    t=T*np.arange(1251)
    f=np.geomspace(.05,30,600)
    w=2*np.pi*f
    D=np.exp(-1j*w*T)
    for cutoff,col in [(.5,blue),(2.,red)]:
        h=alpha(cutoff)
        L=h/(1-(1-h)*D)
        # Step response after k updates, with two serial sections.
        ax.plot(t,1-(1+np.arange(len(t))*h)*(1-h)**np.arange(len(t)),color=col,label=f'{cutoff:g} Hz')
        leak=.4/G*(1+W/J)*abs((1-np.exp(-1j*w*.014))*(1-D)/(1j*w*T)*L**2)/DEG
        bx.semilogx(f,leak,color=col,label=f'{cutoff:g} Hz')
    bx.axvline(2,color=ink,lw=1,ls=':')
    ax.set(title='（a）两级低通的单位阶跃',xlabel='经过时间 / s',ylabel='输出 / 最终值',xlim=(0,2.5))
    bx.set(title='（b）相对轮速晚 14 ms 引入的误差',xlabel='内力矩频率 / Hz',ylabel='估计角附加误差幅值 / °',xlim=(.05,30))
    ax.legend(loc='lower right')
    bx.legend(loc='upper left')
    save(fig,'estimate')

    z=zs[-1]
    t=z['t']
    fig,axes=plt.subplots(4,1,figsize=(10.8,8.1),sharex=True,layout='constrained',
                          gridspec_kw={'height_ratios':[.6,1,1,1]})
    axes[0].step(t,z['d'],color=ink,where='post')
    axes[0].set(ylim=(-.05,.49),yticks=[0,.32])
    axes[0].text(2.2,.37,"挂载",color=ink)
    axes[0].text(14.2,.37,"撤载",color=ink)
    for data,col,style,label in zip(zs,(purple,green,red),(':','--','-'),('固定参考','慢参考','慢参考与快补偿')):
        for ax,key,scale in zip(axes[1:],('theta','r','u'),(DEG,RPM,1)):
            ax.plot(t,data[key]/scale,color=col,ls=style,label=label)
    for ax,lab in zip(axes,('外矩 / N·m','倾角 / °','相对转速 / rpm','命令 / N·m')):
        ax.set(xlim=(0,28),ylabel=lab,xticks=np.arange(0,29,2))
        ax.axvspan(2,14,color=blue,alpha=.04)
    axes[2].legend(loc='upper right')
    axes[-1].set_xlabel('时间 / s')
    save(fig,'compare')

    fig,grid=plt.subplots(3,2,figsize=(11.2,7.3),layout='constrained',sharey='row',sharex='col')
    for j,start in enumerate((2,14)):
        ax,bx,cx=grid[:,j]
        ax.set_title(('（a）挂载','（b）撤载')[j],loc='left')
        for key,lab,col,ls in [('theta','车身',ink,'-'),('bf','快估计',red,'-'),
                               ('beta','慢估计',blue,'-'),('R','已用参考',green,'--')]:
            ax.plot(t-start,z[key]/DEG,color=col,ls=ls,label=lab)
        bx.plot(t-start,z['u'],color=ink,label='基础命令')
        bx.plot(t-start,z['fast'],color=red,label='快补偿目标')
        cx.plot(t-start,z['r']/RPM,color=blue)
        cx.set(xlabel='相对事件时间 / s',xlim=(-.35,5))
        for plot_ax in (ax,bx,cx):
            plot_ax.axvline(0,color=ink,lw=1,ls=':')
    grid[0,0].set(ylabel='角度 / °',ylim=(-.47,.21))
    grid[0,0].legend(loc='upper right',ncol=2)
    grid[1,0].set(ylabel='力矩 / N·m')
    grid[1,0].legend(loc='upper right')
    grid[2,0].set(ylabel='相对转速 / rpm')
    save(fig,'switch')
    start,tb = events
    ta = t[start]
    window = (t>=2.982)&(t<=3.142)
    tt = t[window]
    body = J*(z['q'][window]-z['q'][start])
    wheel = W*(z['om'][window]-z['om'][start])
    u = z['u'][window]
    ext = G*z['theta'][window]+z['d'][window]
    # The torque changes at the sample. Draw both sides of each jump.
    ts = np.repeat(tt,2)[1:-1]
    us = np.repeat(u[:-1],2)
    es = np.repeat(ext,2)[1:-1]
    fig,(ax,bx)=plt.subplots(2,1,figsize=(10,6.1),sharex=True,layout='constrained')
    series = [(es-us,body,blue,'车身'),(us,wheel,red,'飞轮'),(es,body+wheel,green,'整车')]
    for (rate,change,col,label),style in zip(series,('-', '--', '-.')):
        ax.plot(ts,1000*rate,color=col,label=label,ls=style)
        bx.plot(tt,1000*change,color=col,ls=style)
    for panel in (ax,bx):
        panel.axvspan(ta,tb,color='#dcf2eb',alpha=.58,zorder=0)
        panel.axhline(0,color=ink,lw=.85)
        for when in (ta,tb):
            panel.axvline(when,color=ink,ls=':',lw=1.25)
    ax.set(ylabel='角动量变化率 / mN·m',ylim=(-51,56))
    ax.legend(ncol=3,loc='lower left',bbox_to_anchor=(.27,.01))
    ax.text(ta-.002,50,f'净内力矩变号  {ta:.3f} s',ha='right',va='center')
    ax.text(tb-.002,50,f'越过平衡角  {tb:.5f} s',ha='right',va='center')
    bx.set(xlabel='时间 / s',ylabel='角动量增量 / mN·m·s',xlim=(2.984,3.14),
           xticks=np.arange(3.,3.141,.02))
    for v,col in [(body,blue),(wheel,red),(body+wheel,green)]:
        yb = np.interp(tb,tt,v)*1000
        bx.plot(tb,yb,'o',color=col,ms=5)
    save(fig,'exchange')
    if log is not None:
        t,n,theta,R,fast=log
        fig,axes=plt.subplots(3,1,figsize=(10.8,6.4),sharex=True,layout='constrained')
        for ax,y,label,col in [(axes[0],theta,'观测角',ink),(axes[0],R,'已用参考',red),
                                (axes[1],n,'相对转速',blue),(axes[2],fast,'快补偿目标',green)]:
            ax.plot(t,y,'.',ms=2.9,color=col,label=label)
        # 沿用原图的纵轴，不让截取 75 至 165 s 改变各通道的视觉比例。
        bounds = [(-.8383773883,.8093383574),(-830.,722.200012),(-.502966166,.423151225)]
        for ax,lab,(lo,hi) in zip(axes,('角度 / °','转速 / rpm','快补偿目标 / N·m'),bounds):
            pad = .05*(hi-lo)
            ax.set(ylabel=lab,xlim=(75,165),ylim=(lo-pad,hi+pad))
        axes[0].legend(loc='lower right',markerscale=3)
        axes[2].set_xlabel('J1 记录时间 / s')
        save(fig,'record')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ('plot','host','record'):
        parser.add_argument('--'+arg,action='store_true')
    args=parser.parse_args()
    if args.host:
        if len(HERE.parents) < 3:
            parser.error("--host 需要原项目目录。独立复算请去掉该选项。")
        root = HERE.parents[2]
        if args.host and not (root/'User/app_balance.c').is_file():
            parser.error(f"--host 缺少主控源码 {root/'User/app_balance.c'}。请按附录 B 核对目录。")
    theory()
    exercise_guard()
    runs=[simulate(i) for i in range(3)]
    full=runs[-1]
    events=exchange(full)
    steady_and_memory(full,runs[1])
    alternate=simulate(2,rk4=True)
    for key in ('theta','q','om','r','u'):
        check(full[key],alternate[key],rtol=0,atol=2e-9)
    for k in (1100,1500,2000,6999,7100,14000):
        print("t, theta, beta_s, beta_f, R, eta (deg), fast, u (Nm), rpm",full['t'][k],
              *[full[key][k]/DEG for key in ('theta','beta','bf','R','eta')],
              full['fast'][k],full['u'][k],full['r'][k]/RPM)
    assert all(not np.any(z['guard']) and np.all(z['raw']==z['u']) for z in runs)
    check([max(z['r'][:7000])/RPM for z in runs],[1082.37,392.,318.42],atol=.01)
    if args.host:
        try:
            host(runs[2], root)
        except FileNotFoundError as exc:
            parser.error(f"--host 无法启动主机回放，请检查 gcc 和工程路径。{exc}")
    record = None
    if args.record or args.plot:
        record = np.loadtxt(HERE.parent/'public-data/timeseries/J1.csv.gz',
                            delimiter=',',skiprows=1,unpack=True)
        t,n,_,reference,_ = record
        for start,end,count,angle,rpm in ((75,80,50,-.162,-23.4),(130,140,98,-.631,24.8)):
            idx = (t>=start)&(t<end)
            assert idx.sum()==count
            check(reference[idx].mean(),angle,atol=.0005)
            check(n[idx].mean(),rpm,atol=.05)
            print("J1 window s, count, reference deg, rpm",start,end,count,
                  reference[idx].mean(),n[idx].mean())
    if args.plot:
        with TemporaryDirectory() as tmp:
            plot(runs,record,events,tmp)
    print('Chapter 4 checks passed.')
