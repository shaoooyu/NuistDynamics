"""第九章。9A 通信事件，9B 局部电流，9C 桥接对象撤矩。"""
import argparse
import math
from pathlib import Path

import numpy as np

T = .002
H = 2*4250/170e6
TAU = 3859/170e6
RS, LQ = .015, 50e-6       # 教学假设，Ω 和 H
KP, KI, FF = .060, 40., .015
DEG, RPM = math.pi/180, math.pi/30
G, J, W = 31.183756587962346, 3.970101211294012, .008590301063906654
LAM = math.sqrt(G/J)
# 第七章旧中心设计。记忆、倾角、车身速率、绝对轮速。
LAW = np.array([.9624025050933873, 4.814332377644679,
                1.1485699847787554, .00014253052374603898])


def encode(u, sign=1, limit=50000):
    """已进入正常电流运行。复现主控 float 换算，返回有符号整数和 mA。"""
    if (not math.isfinite(u) or sign not in (-1, 1) or
            not isinstance(limit, int) or not 0 < limit <= 50000):
        raise ValueError("检查力矩、方向和会话限流")
    scale = np.float32(31250)
    bound = np.float32(limit)/scale
    torque = np.float32(max(-bound, min(bound, u)))
    current = max(-limit, min(limit, float(torque*scale)*sign))
    word = int(current*.5)
    return word, 2*word


def publish(ready, work):
    """μs。接收事件已就绪，扣除 TIM7 占用，求软件发布时间。"""
    if not (math.isfinite(ready) and ready >= 0 and 0 < work < 1940):
        raise ValueError("时刻须有限非负，处理时间须短于一次空闲段")
    tick = 2000*math.floor(ready/2000)
    start = max(ready, tick+60)
    finish = start+work
    # 至多跨一次入口。恰在入口完成，约定先发布。
    return finish if finish <= tick+2000 else finish+60


def events(first_us=1000, queue_us=0):
    """9A，时间统一用 μs。只追一条有效命令，假定无覆盖、无丢包。"""
    if not all(math.isfinite(x) and x >= 0 for x in (first_us, queue_us)):
        raise ValueError("时刻和排队时间应有限非负")

    def next_tick(t, period, phase=0):
        return phase + period*math.ceil((t-phase)/period)

    end = first_us + 82*10/921600*1e6
    published = publish(end, 20)    # 假定收齐即就绪，20 μs 是 CPU 用时
    read = next_tick(published, 2000)
    tx = read + 40
    received = tx + 120
    adc = next_tick(received, 50, 35)
    applied = adc + 10
    load = adc + TAU*1e6
    shot = next_tick(applied, 1000, 700)
    hardware = shot + queue_us + 120
    mailbox = publish(hardware, 5)
    ack = next_tick(mailbox, 2000, 40)
    return dict(首位=first_us, 收齐=end, 发布=published, 控制=read, 发送=tx,
                目标到达=received, 采样=adc, 应用=applied, 装载=load,
                快照=shot, 反馈收齐=hardware, 邮箱=mailbox,
                确认发布=ack, 使用=ack-40+2000)


def rl(i, v, h, R=RS, L=LQ, emf=0.):
    """恒定净电压 v-emf，h 用秒，可传一组非负时长。"""
    if (not np.isfinite([R, L, i, v, emf]).all() or min(R, L)<=0
            or not np.all(np.isfinite(h)) or np.any(np.asarray(h)<0)):
        raise ValueError("R、L 须为正，时长非负，各量有限")
    return i + ((v-emf)/R-i)*(-np.expm1(-R*np.asarray(h)/L))


def step(falling=False, R=RS, L=LQ, wait=TAU, *, loads=False):
    """静止小信号。默认只返回采样点，loads=True 时插入拍内装载点。"""
    if not 0 <= wait <= H:
        raise ValueError("采样到装载应在一个电流周期内")
    t = np.arange(201)*H
    i = np.zeros(len(t))
    mids = np.empty(len(t)-1)
    i[0] = float(falling)
    target = 1-i[0]
    old = R*i[0]
    S = (R-FF)*i[0]
    for j in range(len(t)-1):
        err = target-i[j]
        S += KI*H*err
        new = KP*err+S+FF*target
        mid = rl(i[j], old, wait, R, L)
        mids[j] = mid
        i[j+1] = rl(mid, new, H-wait, R, L)
        old = new
    if loads and 0 < wait < H:
        # 两段各自单调或恒定，极值只需查端点。
        k = np.arange(1, len(t))
        return np.insert(t, k, t[:-1]+wait), np.insert(i, k, mids)
    return t, i


def settling(t, y, target):
    if (len(t)!=len(y) or not len(t) or np.any(np.diff(t)<=0)
            or not np.all(np.isfinite([t, y])) or not math.isfinite(target)):
        raise ValueError("需要有限、同长的序列和递增时刻")
    bad = np.flatnonzero((y < target-.02) | (y > target+.02))
    k = bad[-1]+1 if len(bad) else 0
    return t[k] if k<len(t) else None


def response(f, R=RS, L=LQ):
    f = np.asarray(f)
    if not np.all((0<=f) & (f<.5/H)) or min(R, L)<=0:
        raise ValueError("限正电阻、电感及半采样率以下的非负频率")
    D = np.exp(-2j*np.pi*f*H)
    a = math.exp(-R*H/L)
    b1 = rl(0., 1., H-TAU, R, L)
    b0 = (1-a)/R-b1
    P = D*(b1+b0*D)/(1-a*D)
    # 分子分母同乘 1-D，让直流也能直接算。
    C = KP*(1-D)+KI*H
    return P*(C+FF*(1-D))/(1-D+P*C)


def voltage(rpm, L=LQ, iq=50.):
    """假设幅值不变的正弦 dq 模型，稳态 id=0。"""
    electrical = 14*np.asarray(rpm)*RPM
    emf = electrical*(.032/(1.5*14))
    d, q = -electrical*L*iq, RS*iq+emf
    return emf, d, q, abs(d)+abs(q), math.sqrt(3)*np.hypot(d, q)


def advance(x, u, dt):
    """恒定命令等效力矩的精确运动。dt 用秒，允许一次查询多个时刻。"""
    dt = np.asarray(dt)
    if not np.all((dt>=0) & np.isfinite(dt)) or not np.isfinite(u):
        raise ValueError("检查力矩及非负分段时长")
    th, q, omega = x
    c, s = np.cosh(LAM*dt), np.sinh(LAM*dt)
    return np.array([u/G+(th-u/G)*c+q*s/LAM,
                     (th-u/G)*LAM*s+q*c, omega+u*dt/W])


def prefix():
    x = np.array([DEG, 0., 2700*RPM])
    p = 0.
    states, commands = [x], []
    for _ in range(75):
        p = float(np.clip(LAW @ np.r_[p, x], -1.6, 1.6))
        x = advance(x, p, T)
        states.append(x)
        commands.append(p)
    return np.array(states), np.array(commands)


def xi(x):
    return x[0]+x[1]/LAM


def describe(x):
    return np.array([x[0]/DEG, x[1]/DEG, (x[2]-x[1])/RPM, xi(x)/DEG])


def plans(states):
    """起止时刻用相对实验起点的 ms，误差只作用于指定环节。"""
    current, past = states[-1], states[-2]
    result = {}
    for name in ("理想", "旧角", "旧速率", "两次晚", "少交付", "仅降晚", "仅撤晚", "仅量化"):
        estimate = current.copy()
        if name=="旧角":
            estimate[0] = past[0]
        if name=="旧速率":
            estimate[1] = past[1]
        request = G*xi(estimate)/(-math.expm1(-LAM*.022))
        delivery = min(1.6, max(-1.6, request))
        if name=="少交付":
            delivery *= .95
        if name=="仅量化":
            delivery = encode(delivery)[1]/31250
        start = 151 if name in ("两次晚", "仅降晚") else 150
        off = 173 if name in ("两次晚", "仅撤晚") else 172
        result[name] = request, delivery, start, off
    return result


def trajectory(pivot, plan, ms):
    """同一时刻查看状态与右侧刚开始的力矩。"""
    _, u, start, off = plan
    t = np.asarray(ms)
    if not 150<=start<off or not np.all((t>=150) & np.isfinite(t)):
        raise ValueError("查询须从 150 ms 开始，撤矩应晚于降矩")
    x = advance(pivot, 1.6, (np.minimum(t, start)-150)*.001)
    x = advance(x, u, np.clip(t-start, 0, off-start)*.001)
    x = advance(x, 0., np.maximum(t-off, 0)*.001)
    return x, np.where(t<start, 1.6, np.where(t<off, u, 0.))


def run():
    print("9A N·m、连续 mA、编码、解码 mA")
    for u in (.032, .32, 1.46852729, 1.590012576, 1.6, -1.6):
        print(u, u*31250, *encode(u))
    for first, queue in ((1000, 0), (1100, 0), (1000, 1300), (1000, 1190)):
        print("事件 μs", events(first, queue))
    print("9B 开环终值、时间常数 ms、1 ms 电流", .15/RS, 1000*LQ/RS, rl(0., .15, .001))
    t, up = step()
    _, down = step(True)
    f = np.arange(50001)*.1
    gain = abs(response(f))
    crossings = np.flatnonzero(gain<=1/math.sqrt(2))
    print("前四个样点", up[:4], down[:4])
    print("采样峰值、峰时 ms、撤流谷值、升降调节 ms、最大增益、首个半功率点 Hz",
          up.max(), t[up.argmax()]*1000, down.min(),
          settling(t, up, 1)*1000, settling(t, down, 0)*1000,
          gain.max(), f[crossings[0]] if crossings.size else None)
    tc, rise = step(loads=True)
    _, fall = step(True, loads=True)
    print("分段平均电压模型连续峰、谷及各自时刻 ms",
          rise.max(), tc[rise.argmax()]*1000, fall.min(), tc[fall.argmin()]*1000)
    for hz in (8, 100, 341.1):
        h = response(hz)
        print("Hz、幅比、相位度", hz, abs(h), np.angle(h, deg=True))
    for L in (20e-6, LQ):
        print("3000 rpm、50 A，L、反电势、d、q、绝对值和、最大跨度", L, *voltage(3000, L))
    print("50 A 名义机械功率、裸轮储能", 1.6*3000*RPM, .5*.008352841*(3000*RPM)**2)
    states, commands = prefix()
    print("9C 148、150 ms，角度、速率、相对 rpm、发散分量（角量用度）")
    print(describe(states[-2]), describe(states[-1]), "旧命令", commands[-1])
    cases = plans(states)
    for name, plan in cases.items():
        x, _ = trajectory(states[-1], plan, [172, plan[-1], 1150])
        print(name, "请求、交付、降、撤", plan)
        print("172 ms、实际撤矩、1.15 s", describe(x).T)
    return states, commands, cases


def check(data):
    close = np.testing.assert_allclose
    states, commands, cases = data
    assert encode(.32)==(5000, 10000) and encode(1.6)==(25000, 50000)
    assert encode(-2.)==encode(2., -1)==(-25000, -50000)
    assert encode(.32, limit=3999)==(1999, 3998)
    assert encode(-1.46852729)[1]==-45890
    for e in (events(), events(1100), events(1000, 1300)):
        assert np.all(np.diff(list(e.values()))>=0)
        close(e["装载"]-e["采样"], TAU*1e6)
    assert events()["使用"]==6000 and events(1100)["使用"]==8000
    assert events(1000, 1300)["使用"]==8000
    close(events(1100)["发布"]-events(1100)["收齐"], 80)
    # 表内为反馈硬件收齐、写完邮箱、电机任务确认。覆盖抢占、取件及退出边界。
    for hw, box, ack in [(3994, 3999, 4040), (3995, 4000, 4040),
                         (3996, 4061, 6040), (4000, 4065, 6040),
                         (4010, 4065, 6040), (4039, 4065, 6040),
                         (4040, 4065, 6040), (4041, 4065, 6040),
                         (4060, 4065, 6040), (4061, 4066, 6040)]:
        e = events(1000, hw-2820)
        assert (e["反馈收齐"], e["邮箱"], e["确认发布"], e["使用"]) == (
            hw, box, ack, ack-40+2000)
    close(rl(0., .15, LQ/RS), 10*(1-math.exp(-1)))
    close(rl(2., .03, H), 2.)
    t, up = step()
    _, down = step(True)
    close(up+down, 1., atol=1e-13)
    tc, rise = step(loads=True)
    _, fall = step(True, loads=True)
    close(rise[::2], up)
    close(rise+fall, 1., atol=1e-13)
    close([up.max(), rise.max()], [1.17909727, 1.17913299], atol=5e-9, rtol=0)
    close([t[up.argmax()], tc[rise.argmax()]], [.00225, .00225+TAU])
    assert down.argmin()==up.argmax() and fall.argmin()==rise.argmax()
    close(response(0), 1.)
    close(settling(t, up, 1), .00565)
    close(settling(t, down, 0), .00565)
    assert settling(t[:2], up[:2], 1) is None
    assert step(wait=H)[1][1]==0 and step(wait=0.)[1][1]>up[1]
    phases = np.arange(3)*2*math.pi/3
    for delta in (0, .4, math.pi/2, 2.1):
        power = np.cos(phases+.3) @ np.cos(phases+.3-delta)
        close(power, 1.5*math.cos(delta), atol=1e-14)
    for n in (-3000, 3000):
        close(1.5*voltage(n)[0]*50, 1.6*n*RPM)
    close(describe(states[-1])[:3], [.87349867, -1.99590619, 2941.57455274],
          rtol=0, atol=1e-7)
    assert commands[-1]==1.6
    for name, plan in cases.items():
        req, u, start, off = plan
        assert 0<u<=req<=1.6
        # 精确指数权重积分，另验增长分量。
        x, _ = trajectory(states[-1], plan, off)
        a, b = (start-150)*.001, (off-150)*.001
        area = 1.6*(1-math.exp(-LAM*a))+u*(math.exp(-LAM*a)-math.exp(-LAM*b))
        close(xi(x), math.exp(LAM*b)*(xi(states[-1])-area/G), atol=1e-14)
        assert describe(x)[2]<3000
        if name=="理想":
            close(xi(x), 0., atol=1e-14)
    quant = cases["仅量化"]
    assert quant[0]==cases["理想"][0] and encode(quant[0])==(22945, 45890)
    x, _ = trajectory(states[-1], quant, [172, 1150])
    close(quant[1], 1.46848)
    residual = (quant[0]-quant[1])*math.expm1(LAM*.022)/G
    close(xi(x[:, 0]), residual, atol=1e-15, rtol=0)
    close(x[0, 1]/DEG, .053333, atol=5e-7, rtol=0)
    for func, args in [(encode,(math.nan,)), (events,(-1,)), (rl,(0,1,-H)),
                       (trajectory,(states[-1],cases["理想"],149))]:
        try:
            func(*args)
        except ValueError:
            continue
        raise AssertionError("异常输入未被拒绝")
    print("第九章检查通过")


def scipy_check(data):
    from scipy.integrate import solve_ivp
    from scipy.optimize import brentq

    def integrate(i, v, h):
        return solve_ivp(lambda t, x: (v-RS*x)/LQ, (0, h), [i],
                         rtol=1e-11, atol=1e-13).y[0, -1]

    print("恒压 10 ms 积分差", abs(rl(0., .15, .01)-integrate(0., .15, .01)))
    for fall in (False, True):
        t, y = step(fall, loads=True)
        i, old, S = y[0], RS*y[0], (RS-FF)*y[0]
        errors = []
        for mid, ref in zip(y[1::2], y[2::2]):
            target = 1-y[0]
            err = target-i
            v = (KP+KI*H)*err+S+FF*target
            S += KI*H*err
            i = integrate(i, old, TAU)
            errors.append(abs(i-mid))
            i = integrate(i, v, H-TAU)
            old = v
            errors.append(abs(i-ref))
        assert max(errors)<1e-9
        print("撤流" if fall else "升流", "最大积分差", max(errors))
    print("半功率点 Hz", brentq(lambda f: abs(response(f))**2-.5, 100, 1000))
    states, commands, cases = data

    def move(x, u, h):
        if h==0:
            return x
        return solve_ivp(lambda t, z: [z[1], (G*z[0]-u)/J, u/W], (0, h), x,
                         rtol=1e-12, atol=1e-14).y[:, -1]

    x = states[0]
    error = 0.
    for u, ref in zip(commands, states[1:]):
        x = move(x, u, T)
        error = max(error, max(abs(x-ref)))
    for plan in cases.values():
        _, u, start, off = plan
        y = move(x, 1.6, (start-150)*.001)
        for end in (172, off, 1150):
            z = move(y, u, (min(off, end)-start)*.001)
            z = move(z, 0., max(0, end-off)*.001)
            error = max(error, max(abs(z-trajectory(states[-1], plan, end)[0])))
    assert error<1e-9
    print("机械分段积分最大分量差（SI）", error)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    flags = parser.add_mutually_exclusive_group()
    for flag in ("check", "plot", "scipy"):
        flags.add_argument("--"+flag, action="store_true")
    args = parser.parse_args()
    np.set_printoptions(precision=10)
    data = run()
    check(data)
    if args.scipy:
        scipy_check(data)
    elif not args.check:
        import matplotlib
        if args.plot:
            matplotlib.use("Agg")
        from matplotlib import pyplot as plt
        from ch09_figures import draw
        figures = draw(*data)
        if args.plot:
            out = Path(__file__).resolve().parents[1]/"figures"
            out.mkdir(exist_ok=True)
            for name, fig in figures.items():
                fig.savefig(out/(name+".png"), dpi=150)
                plt.close(fig)
                print(name)
        else:
            plt.show()
