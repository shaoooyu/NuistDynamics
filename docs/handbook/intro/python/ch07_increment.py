"""第七章。7A 增量和限幅，7B 桥接模型撤矩，7C 换对象。"""
import argparse
import math
from pathlib import Path

import numpy as np


# (G, J, W) 为命令等效量。状态单位 rad、rad/s、rad/s，末项是绝对轮速。
OLD = (56.64955150053123, 3.8913540414534977, 0.008528706672533849)
BRIDGE = (31.183756587962346, 3.970101211294012, 0.008590301063906654)
G0 = 59.9354934
DEMO = (G0, G0*0.052483054085, G0*0.000143251770164)
T = 0.002
DEG = math.pi/180
RPM = math.pi/30
LIMIT, CAP = 1.6, 3000.
SCALE = np.array([.5*DEG, 8*DEG, 1200*RPM])
QX = np.diag(SCALE**-2)
START = np.array([.5*DEG, 0., 0.])
HIGH = np.array([DEG, 0., 2700*RPM])


def discrete(model, h=T):
    """一段保持 h 秒后的状态矩阵和力矩列，也能计算拍内的运动。"""
    g, j, w = model
    if not np.all(np.isfinite([g, j, w, h])) or min(model) <= 0 or h < 0:
        raise ValueError("模型参数须为正，时长须非负")
    lam = math.sqrt(g/j)
    c, s = math.cosh(lam*h), math.sinh(lam*h)
    A = np.array([[c, s/lam, 0.], [lam*s, c, 0.], [0., 0., 1.]])
    B = np.array([[-2*math.sinh(lam*h/2)**2/g], [-lam*s/g], [h/w]])
    return A, B


def augmented(model=OLD, rho=3000.):
    """力矩权为 1。返回增量问题的两张运动矩阵和三项权重。"""
    if not math.isfinite(rho) or rho < 0:
        raise ValueError("增量权重须为有限非负数")
    Ad, Bd = discrete(model)
    A = np.eye(4)
    A[:3, :3] = Ad
    A[:3, 3:] = Bd
    B = np.vstack((Bd, [[1.]]))
    Q = np.diag([*np.diag(QX), 1.])
    N = np.array([[0.], [0.], [0.], [1.]])
    return A, B, Q, 1.+rho, N


def backward(A, B, Q, R, N, P):
    """输入下一拍的 P，返回本拍的价值矩阵和反馈行。"""
    D = R + (B.T @ P @ B).item()
    H = N + A.T @ P @ B
    K = H.T / D
    earlier = Q + A.T @ P @ A - H @ K
    return (earlier + earlier.T)/2, K


def steady(A, B, Q, R, N):
    P = np.zeros_like(Q)
    for count in range(1, 100001):
        earlier, _ = backward(A, B, Q, R, N, P)
        change = np.max(abs(earlier-P)/(1+abs(P)))
        P = earlier
        if change < 1e-14:
            _, K = backward(A, B, Q, R, N, P)
            if max(abs(np.linalg.eigvals(A-B@K))) >= 1:
                raise ArithmeticError("解没有稳定闭环")
            return P, K, count
    raise ArithmeticError("倒推未收敛")


def coefficients(K):
    """按 a、角度、车身速率、飞轮绝对角速度排列。"""
    return np.r_[1-K[0, 3], -K[0, :3]]


def standard():
    A, B = discrete(OLD)
    P, K, _ = steady(A, B, QX, 1., np.zeros_like(B))
    return P, np.r_[0., -K[0]]


def poles(model, law):
    A, B, *_ = augmented(model)
    K = np.array([[-law[1], -law[2], -law[3], 1-law[0]]])
    return np.linalg.eigvals(A-B@K)


def simulate(model, law, limited=True, steps=5000, start=START, past=0., plan=None):
    """plan=(起拍, 拍数, 恒矩)。计划结束即撤矩，全程没有附加激励。"""
    if steps < 1 or not np.all(np.isfinite([*start, *law, past])):
        raise ValueError("请检查时域、系数和初态")
    A, B = discrete(model)
    x = np.zeros((steps+1, 3))
    x[0] = start
    raw = np.zeros(steps)
    p = np.zeros(steps+1)
    p[0] = past
    for k in range(steps):
        if plan is not None and k >= plan[0]:
            raw[k] = plan[2] if k < plan[0]+plan[1] else 0.
        else:
            raw[k] = law[0]*p[k] + law[1:] @ x[k]
        p[k+1] = min(LIMIT, max(-LIMIT, raw[k])) if limited else raw[k]
        x[k+1] = A @ x[k] + B[:, 0]*p[k+1]
    t = T*np.arange(steps+1)
    return t, x, p, raw


def outputs(x):
    theta, q, w = x.T
    return theta/DEG, q/DEG, (w-q)/RPM


def recovery(good):
    """首次连续 251 点覆盖 250 个间隔，返回起点和确认时刻。"""
    count = 0
    for k, ok in enumerate(good):
        count = count+1 if ok else 0
        if count == 251:
            return (k-250)*T, k*T
    return None, None


def metrics(run):
    t, x, p, raw = run
    theta, q, n = outputs(x)
    enter, confirm = recovery((abs(theta)<=.05) & (abs(q)<=.3) & (abs(n)<=100))
    u, du = p[1:], np.diff(p)
    peak = np.argmax(abs(n))
    state = np.sum((x[:-1]/SCALE)**2)
    common = state + u@u
    return (u[0], max(abs(u)), max(abs(du)), int(np.count_nonzero(raw!=u)),
            max(theta), min(theta), max(abs(q)), abs(n[peak]), t[peak],
            enter, confirm, state, u@u, du@du, common, common+3000*(du@du))


def changes(run):
    """两种窗口都沿用同一条运动，只改变从哪里开始计分。"""
    du = np.diff(run[2])
    rest = du[1:]
    return max(abs(du)), max(abs(rest)), du@du, rest@rest


def release_angles(pivot):
    """从同一个 150 ms 状态重走 11 拍，撤矩后自由运动 5 s。"""
    u = required(BRIDGE, pivot, 11)
    angles = []
    for force in (u, round(u, 6)):
        y = pivot
        for _ in range(11):
            y = in_tick(BRIDGE, y, force, T)
        angles.append(in_tick(BRIDGE, y, 0., 5.)[0]/DEG)
    return angles


def required(model, x, ticks):
    """从 x 起连续施矩 ticks 拍，使撤矩时 ξ 为零。"""
    if not isinstance(ticks, int) or ticks <= 0:
        raise ValueError("拍数须为正整数")
    g, j, w = model
    lam = math.sqrt(g/j)
    return -g*(x[0]+x[1]/lam)/math.expm1(-lam*ticks*T)


def in_tick(model, x, u, h):
    A, B = discrete(model, h)
    return A@x + B[:, 0]*u


def increasing_bound(run, stop):
    """仅对从 HIGH 起动的正向分段恒矩求 r 导数的全段下界。"""
    t, x, p, _ = run
    g, j, w = BRIDGE
    lam = math.sqrt(g/j)
    smallest = min(p[1:stop+1])
    assert np.array_equal(x[0], HIGH) and smallest > 0
    lower = smallest*(1/w+1/j) - lam**2*DEG*math.cosh(lam*t[stop])
    assert lower > 0
    return lower


def crossing(run, cap=CAP):
    """7B 桥接模型正向上界。无触限样点只返回空值，不作拍间保证。"""
    t, x, p, _ = run
    n = outputs(x)[2]
    hits = np.flatnonzero(n >= cap)
    if not hits.size:
        return None, None
    first = int(hits[0])
    if first == 0:
        return t[0], 0
    # 从 HIGH 起的正向施矩段，式（7.31）保证拍间严格递增。
    increasing_bound(run, first)
    if n[first] == cap:
        return t[first], first
    k = first-1
    lo, hi = 0., T
    for _ in range(50):
        h = (lo+hi)/2
        y = in_tick(BRIDGE, x[k], p[k+1], h)
        if (y[2]-y[1])/RPM < cap:
            lo = h
        else:
            hi = h
    return t[k]+hi, k+1


def bridge(law):
    g, j, w = BRIDGE
    lam = math.sqrt(g/j)
    print("7B 满矩理想撤矩 ms", -1000*math.log1p(-g*DEG/LIMIT)/lam)
    for length in (74, 75):
        u = required(BRIDGE, HIGH, length)
        y = in_tick(BRIDGE, HIGH, u, length*T)
        print(length, "拍，所需力矩、撤矩状态、渐近 rpm", u, outputs(y), y[2]/RPM)
    plan = (0, 75, required(BRIDGE, HIGH, 75))
    early = simulate(BRIDGE, law, steps=100, start=HIGH, plan=plan)
    keep = simulate(BRIDGE, law, steps=92, start=HIGH)
    pivot = keep[1][75]
    print("150 ms 记忆、各项贡献", keep[2][75], law*np.r_[keep[2][75], pivot])
    u = required(BRIDGE, pivot, 11)
    print("再给 10、11 拍所需", required(BRIDGE, pivot, 10), u)
    switch = simulate(BRIDGE, law, steps=100, start=HIGH, plan=(75, 11, u))
    for run, stop in [(early, 75), (switch, 86), (keep, 92)]:
        print("相对角加速度下界", increasing_bound(run, stop))
        for k in sorted({75, stop-1, stop} | ({86} if stop==92 else set())):
            x = run[1][k]
            print(k, "角、速率、相对 rpm、ξ 度、绝对 rpm", *outputs(x),
                  (x[0]+x[1]/lam)/DEG, x[2]/RPM)
    print("继续反馈，连续触限秒、首个触限或越界采样下标", crossing(keep))
    print("撤矩 5 s 后倾角（度），完整浮点、六位小数", release_angles(pivot))
    return early, switch, keep


def memory(law, mode="base"):
    """固定测量的三拍算术回放。profile 3 正平台，假设其余准入条件满足。"""
    cap, past, active = .60, .56, True
    rows = []
    for angle in (.5, .5, 0.):
        raw = law[0]*past + law[1]*angle*DEG
        base = min(cap, max(-cap, raw))
        # 本例无参考削顶、无速率或转速异常。达到总限值即中止，后拍不再注入。
        if active and (abs(base)>=.8 or abs(base+.01)>=cap):
            active = False
        inj = .01 if active else 0.
        final = min(cap, max(-cap, base+inj))
        rows.append([past, raw, base, inj, final])
        past = {"base": base, "raw": raw, "final": final}[mode]
    return np.array(rows)


def experiments():
    np.set_printoptions(precision=12)
    _, normal = standard()
    P, K, count = steady(*augmented())
    law = coefficients(K)
    print("7A 标准", normal, "172", law, "迭代", count)
    print("直流系数", law[1:]/(1-law[0]), "时间常数 ms", -1000*T/math.log(law[0]))
    runs = []
    print("首矩、峰矩、峰值变化、削顶拍、最大最小角、峰速率、峰 rpm、峰时、进入、确认、状态费、矩费、变化平方和、两种总费")
    for gain in (normal, law):
        for limited in (False, True):
            run = simulate(OLD, gain, limited)
            runs.append(run)
            print(*metrics(run))
    for label, run in zip(("标准限幅", "172 限幅"), runs[1::2]):
        print(label, "最大变化（含首拍、去首拍），平方和（同序）", *changes(run))
    t, x, p, raw = runs[-1]
    print("前三拍，拍号、起点 SI、记忆、四项贡献、输出")
    for k in range(3):
        print(k, x[k], p[k], law*np.r_[p[k], x[k]], p[k+1])
    print("第三拍末", x[3])
    print("一次写回", simulate(OLD, law, steps=1, start=[DEG, 0, 0], past=LIMIT)[3])
    for mode in ("base", "raw", "final"):
        print(mode, "记忆、请求、基础、激励、最终", memory(law, mode))
    plans = bridge(law)
    _, newK, _ = steady(*augmented(DEMO))
    moved = []
    for gain in (law, coefficients(newK)):
        run = simulate(DEMO, gain)
        moved.append(run)
        print("7C 反馈及线性极点", gain, poles(DEMO, gain))
        print(*metrics(run))
    print("旧对象 172 极点", poles(OLD, law))
    return law, runs, plans, moved


def check(law, runs, plans, moved):
    close = np.testing.assert_allclose
    A, B, Q, R, N = augmented()
    P, K, _ = steady(A, B, Q, R, N)
    # 用配方后的普通问题复算，不要只对比图形。
    zero = np.zeros_like(N)
    P2, K2, _ = steady(A-B@N.T/R, B, Q-N@N.T/R, R, zero)
    close(K, K2+N.T/R, rtol=1e-9, atol=1e-12)
    close(P, P2, rtol=1e-9, atol=1e-10)
    print("配方反馈最大差", max(abs(K-K2-N.T/R).ravel()))
    print("故意漏交叉项", coefficients(steady(A, B, Q, R, zero)[1]))
    P0, K0, _ = steady(*augmented(OLD, 0.))
    Ps, normal = standard()
    close(coefficients(K0), normal, atol=1e-11)
    close(P0[:3, :3], Ps, rtol=1e-9)
    close(P0[3], 0., atol=1e-9)
    for run, value, rho in [(runs[0], Ps, 0.), (runs[2], P, 3000.)]:
        t, x, p, raw = run
        z = np.column_stack((x, p)) if rho else x
        total = metrics(run)[-1 if rho else -2]
        close(total+z[-1]@value@z[-1], z[0]@value@z[0], rtol=2e-10)
    close(simulate(OLD, law, steps=20, start=np.zeros(3))[1], 0)
    close(simulate(OLD, law, start=-START)[1], -runs[3][1], atol=1e-12)
    close(runs[2][1], runs[3][1], atol=1e-12)
    assert metrics(runs[1])[3] > 0
    assert all(metrics(run)[3] == 0 for run in moved)
    assert recovery([True]*250)==(None, None)
    assert recovery([True]*251+[False])==(0., .5)
    assert recovery([True]*8+[False]+[True]*251)==(9*T, 259*T)
    test = simulate(OLD, law, steps=1, start=[DEG, 0, 0], past=LIMIT)
    assert test[3][0]>LIMIT and test[2][1]==LIMIT
    rec = memory(law)
    close(rec[1:, 0], rec[:-1, 2])
    assert rec[0, 3] > 0 and rec[1, 1] > .6 and not rec[1:, 3].any()
    early, switch, keep = plans
    close(keep[1][:76], switch[1][:76], atol=0, rtol=0)
    close(keep[2][:76], switch[2][:76], atol=0, rtol=0)
    for run, start, stop in [(early, 0, 75), (switch, 75, 86)]:
        x = run[1]
        y = x[stop]
        lam = math.sqrt(BRIDGE[0]/BRIDGE[1])
        close(y[0]+y[1]/lam, 0., atol=2e-14)
        assert required(BRIDGE, x[start], stop-start-1)>LIMIT
        assert max(outputs(x)[2])<CAP and y[1]<0
    hit, idx = crossing(keep)
    assert keep[0][idx-1]<hit<keep[0][idx]
    assert crossing(switch) == crossing(early) == (None, None)
    assert crossing(simulate(BRIDGE, law, steps=91, start=HIGH)) == (None, None)
    n = outputs(keep[1])[2]
    assert crossing(keep, n[0]) == crossing(keep, n[0]-1) == (0., 0)
    assert crossing(keep, n[75]) == (75*T, 75)
    std, inc = changes(runs[1]), changes(runs[3])
    for run, row in zip(runs[1::2], (std, inc)):
        close(row[2]-row[3], run[2][1]**2)
    assert std[0]>inc[0] and std[1]<inc[1] and std[2]>inc[2] and std[3]<inc[3]
    accurate, rounded = release_angles(keep[1][75])
    assert abs(accurate)<1e-5 and rounded>1e-2
    for bad in (-1., math.inf, math.nan):
        try:
            augmented(OLD, bad)
        except ValueError:
            continue
        raise AssertionError("权重检查失败")


def scipy_check():
    from scipy.linalg import expm, solve_discrete_are
    for model in (OLD, DEMO, BRIDGE):
        g, j, w = model
        block = np.array([[0, 1, 0, 0], [g/j, 0, 0, -1/j],
                          [0, 0, 0, 1/w], [0, 0, 0, 0]])
        exact = expm(T*block)
        np.testing.assert_allclose(exact[:3], np.column_stack(discrete(model)), atol=2e-15)
        for rho in (0., 3000.):
            A, B, Q, R, N = augmented(model, rho)
            P, K, _ = steady(A, B, Q, R, N)
            ref = solve_discrete_are(A, B, Q, np.array([[R]]), s=N)
            gain = (B.T@ref@A + N.T)/(R+B.T@ref@B)
            err = np.linalg.norm(ref-P)/np.linalg.norm(ref)
            diff = np.max(abs(gain-K))
            print(model[0], rho, "P 相对差，K 最大绝对差", err, diff)
            assert err < 2e-8 and diff < 1e-7

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="无图回归")
    group.add_argument("--plot", action="store_true", help="导出本章全部插图")
    group.add_argument("--scipy", action="store_true", help="广义 DARE 与分块指数核验")
    args = parser.parse_args()
    data = experiments()
    check(*data)
    print("第七章检查通过")
    if args.scipy:
        scipy_check()
        return
    if args.check:
        return
    import matplotlib
    if args.plot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from ch07_figures import draw
    figures = draw(*data)
    if args.plot:
        folder = Path(__file__).resolve().parents[1] / "figures"
        folder.mkdir(exist_ok=True)
        for name, fig in figures.items():
            path = folder / (name + ".png")
            fig.savefig(path, dpi=150)
            print(path)
            plt.close(fig)
    else:
        plt.show()


if __name__ == "__main__":
    main()
