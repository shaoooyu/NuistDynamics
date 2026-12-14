"""第2章。默认复算模型，--plot 重绘本章 PNG，使用方法见附录 B。"""
from argparse import ArgumentParser
from pathlib import Path
import math as m

import numpy as np
from numpy.testing import assert_allclose as close

HERE = Path(__file__).resolve().parents[1]
T, RAD, RPM = .002, m.pi / 180, m.pi / 30
OLD = (56.64955150053123, 3.8913540414534977, .008528706672533849)
BRIDGE = (31.183756587962346, 3.970101211294012, .008590301063906654)
WEIGHTS = (.5, 8, 1200, 3000)
G0, KF, FAST_LIMIT = 59.9354934, .85, .60
LIMIT, CAP = 1.6, 3000.
ARCHIVE = np.array([-4.814332377644679, -1.1485699847787554,
                    -.00014253052374603898, .03759749490661267])


def zoh(model, t=T):
    g, j, w = model
    lam = m.sqrt(g/j)
    c, h = m.cosh(lam*t), m.sinh(lam*t)
    cm1 = 2*m.sinh(lam*t/2)**2
    ad = np.array([[c, h/lam, 0], [lam*h, c, 0], [0., 0., 1.]])
    bd = np.array([-cm1/g, -lam*h/g, t/w])
    return ad, bd


def bridge_case(model):
    g, j, w = model
    lam = m.sqrt(g/j)
    print("bridge t* (s)", -m.log1p(-g*RAD/1.6)/lam)
    x0 = np.array([RAD, 0., 2700*RPM])
    ad, bd = zoh(model)
    for n in (74, 75):
        u = -g*RAD/m.expm1(-lam*n*T)
        assert (u <= 1.6) == (n == 75)
        x = x0.copy()
        for _ in range(n):
            x = ad@x + bd*u
        a, b = zoh(model, n*T)
        close(x, a@x0+b*u, rtol=1e-12)
        close(x[0]+x[1]/lam, 0., atol=1e-14)
        print(n, "u, deg, deg/s, peak and final rpm",
              u, x[0]/RAD, x[1]/RAD, (x[2]-x[1])/RPM, x[2]/RPM)
    assert (x[2]-x[1])/RPM < 3000
    print("xi error at 150 ms and 1 s (deg)", .02*np.exp(lam*np.array([.15, 1.])))
    return u


def problem(model, weights):
    ad, bd = zoh(model)
    aa = np.eye(4)
    aa[:3, :3], aa[:3, 3] = ad, bd
    ba = np.r_[bd, 1.]
    theta, rate, wheel, penalty = weights
    scale = np.array([theta*RAD, rate*RAD, wheel*RPM, 1.])
    q = np.diag(scale**-2)
    return aa, ba, q, 1.+penalty, np.array([0., 0., 0., 1.])


def riccati(a, b, q, r, n):
    # b, n are columns stored as vectors; f is a row stored as a vector.
    p = np.zeros_like(q)
    for horizon in range(1, 100001):
        pb = p@b
        h = a.T@pb+n
        d = r+b@pb
        nxt = q+a.T@p@a-np.outer(h, h)/d
        nxt = (nxt+nxt.T)*.5
        if np.array_equal(nxt, p) or np.max(abs(nxt-p)/(1+abs(p))) < 3e-15:
            break
        p = nxt
    else:
        raise ArithmeticError("Riccati iteration did not converge")
    f = h/d
    ac = a-np.outer(b, f)
    stage = q-np.outer(n, f)-np.outer(f, n)+r*np.outer(f, f)
    residual = np.linalg.norm(stage+ac.T@p@ac-p)/np.linalg.norm(p)
    assert residual < 1e-12 and max(abs(np.linalg.eigvals(ac))) < 1.
    return f, p, residual, horizon


def coefficients(f):
    return np.r_[1-f[3], -f[:3]]


def cross_checks(model, abqrn, f, p, use_scipy):
    a, b, q, r, n = abqrn
    # Complete the square in v. The new input is v_bar = v + n.T @ z / r.
    abar = a-np.outer(b, n)/r
    qbar = q-np.outer(n, n)/r
    assert np.linalg.eigvalsh(qbar).min() > 0
    fbar, pbar, *_ = riccati(abar, b, qbar, r, np.zeros_like(n))
    close(fbar+n/r, f, rtol=1e-10)
    close(pbar, p, rtol=1e-10, atol=1e-12)
    print("Completed square: max gain difference", abs(fbar+n/r-f).max())

    # Choose u directly. Dynamics have no previous-input column; (u-past)^2
    # supplies a negative cross term. Zero penalty gives the three-state LQR.
    direct = a.copy()
    direct[:, 3] = 0.
    for penalty in (r-1, 0.):
        cost = q.copy()
        cost[3, 3] = penalty
        fu, pu, *_ = riccati(direct, b, cost, 1+penalty, -penalty*n)
        fv, pv, *_ = riccati(a, b, q, 1+penalty, n)
        close(fu, fv-n, atol=2e-10, rtol=1e-10)
        close(pu, pv, atol=2e-9, rtol=1e-10)
        if penalty == 0:
            fs, *_ = riccati(a[:3, :3], b[:3], q[:3, :3], 1., n[:3])
            close(fv, np.r_[fs, 1.], rtol=1e-10)
    # Identity for arbitrary one-step choices, tested off the optimum as well.
    rng = np.random.default_rng(172)
    for _ in range(50):
        z = rng.normal(size=4)*[RAD, 4*RAD, 500*RPM, .5]
        v = rng.normal()*.1
        zp = a@z+b*v
        ell = z[:3]@q[:3, :3]@z[:3]+(z[3]+v)**2+(r-1)*v**2
        close(ell, z@qbar@z+r*(v+n@z/r)**2, rtol=1e-13)
        close(ell+zp@p@zp-z@p@z, (r+b@p@b)*(v+f@z)**2, atol=2e-10)
        close(zp[3]-v-f@z, coefficients(f)@z[[3, 0, 1, 2]], atol=1e-14)
    if use_scipy:
        from scipy.linalg import expm, solve_discrete_are
        g, j, w = model
        generator = np.array([[0., 1., 0., 0.], [g/j, 0., 0., -1/j],
                              [0., 0., 0., 1/w], [0., 0., 0., 0.]])
        ref = expm(generator*T)
        close(a[:3, :3], ref[:3, :3], rtol=0, atol=1e-15)
        close(b, ref[:, 3], rtol=0, atol=1e-15)
        br = ref[:, 3:]
        pr = solve_discrete_are(ref, br, q, np.array([[r]]), s=n[:, None])
        fr = np.linalg.solve([[r]]+br.T@pr@br, br.T@pr@ref+n).ravel()
        close(pr, p, rtol=1e-9, atol=1e-11)
        close(fr, f, rtol=1e-9, atol=1e-13)
        assert max(abs(np.linalg.eigvals(ref-br@fr[None, :]))) < 1.
        print("SciPy max differences (A_T, B_T, F), relative P difference",
              abs(a[:3, :3]-ref[:3, :3]).max(), abs(b-ref[:, 3]).max(),
              abs(fr-f).max(), np.linalg.norm(pr-p)/np.linalg.norm(p))


def reference_check(base):
    """Compare two effective references at the same tick, with J1, s=1, fast 2."""
    a, angle = base[0], 1.1*base[1]
    step = .1*RAD
    direct = -angle*step
    linear = (1-a)*KF*G0*step
    # R is measured from fixed beta. The inner clamp precedes the blend.
    def fast(r, mode, blend):
        candidate = blend*np.clip(KF*G0*r, -FAST_LIMIT, FAST_LIMIT)
        return candidate if mode == "on" else 0.

    edge = FAST_LIMIT/(KF*G0)
    for mode, blend, start, fraction in (
            ("off", 1., 0., 0.), ("shadow", 1., 0., 0.),
            ("on", 1., 0., 1.), ("on", .5, 0., .5),
            ("on", .5, edge-step/2, .25), ("on", 1., edge+step, 0.)):
        def raw(r):
            return -angle*r+(1-a)*fast(r, mode, blend)
        delta = raw(start+step)-raw(start)
        close(delta, direct+fraction*linear, atol=1e-14, rtol=0)
    # The base-command limiter can hide the entire raw change.
    assert np.clip(1.62+direct+linear, -LIMIT, LIMIT) == LIMIT
    print("J1 reference: direct, fast, raw (mN m)", 1000*np.array([direct, linear, direct+linear]))


def response(model, law, initial, count, limit=np.inf):
    a, b = zoh(model)
    x = np.array(initial, dtype=float)
    prev = 0.
    trajectory, states = [], []
    for k in range(count):
        states.append(x)
        cmd = law(k, prev, x)
        prev = min(limit, max(-limit, cmd))
        trajectory.append([k*T, x[0]/RAD, x[1]/RAD, (x[2]-x[1])/RPM, prev, cmd])
        x = a@x+b*prev
    return np.array(trajectory), np.array(states)


def feedback(g):
    return lambda k, prev, x: g[0]*prev+g[1:]@x


def bridge_trajectories(model, base, u75):
    """Branch before applying command 75. All states stay in SI until plotting."""
    g, j, w = model
    lam = m.sqrt(g/j)
    initial = np.array([RAD, 0., 2700*RPM])
    k0, duration = 75, 11
    stop = k0+duration
    plan, xp = response(model, lambda k, p, x: u75 if k < k0 else 0., initial, 101)
    trial, xt = response(model, feedback(base), initial, 93, LIMIT)
    x0 = xt[k0]
    xi = x0[0]+x0[1]/lam
    terms = base*np.r_[trial[k0-1, 4], x0]
    close(terms.sum(), trial[k0, 5], atol=1e-14)
    assert np.all(trial[k0-1:92, 4] == LIMIT)
    print("150 ms: deg, deg/s, relative rpm, xi deg", *trial[k0, 1:4], xi/RAD)
    print("memory, angle, rate, absolute speed; raw (N m)", terms, terms.sum())

    def needed(n):
        return -g*xi/m.expm1(-lam*n*T)

    u = needed(duration)
    assert needed(duration-1) > LIMIT >= u > 0.
    def alternate(k, prev, x):
        if k < k0:
            return base[0]*prev+base[1:]@x
        return u if k < stop else 0.

    branch, xb = response(model, alternate, initial, 101, LIMIT)
    close(xb[:k0+1], xt[:k0+1], atol=0, rtol=0)
    close(branch[:k0], trial[:k0], atol=0, rtol=0)
    a, b = zoh(model, duration*T)
    close(xb[stop], a@x0+b*u, rtol=1e-13)
    print("10 and 11 ticks: N m", needed(10), u)
    print("172 ms original raw and xi deg", trial[stop, 5],
          (xt[stop, 0]+xt[stop, 1]/lam)/RAD)

    def rising_speed(y, end):
        # Positive torque implies theta(t) <= theta(0) cosh(lambda*t), q(0)=0.
        # Hence the following lower bound on dr/dt holds between samples too.
        cmds = y[:end, 4]
        assert 0 < cmds.min() <= cmds.max() <= LIMIT
        lower = cmds.min()*(1/w+1/j)-lam**2*initial[0]*m.cosh(lam*end*T)
        assert lower > 0 and y[0, 3] > 0
        return lower

    for label, y, x, end in (("plan", plan, xp, k0), ("branch", branch, xb, stop)):
        bound = rising_speed(y, end)
        th, rate, om = x[end]
        residual = th+rate/lam
        close(residual, 0., atol=1e-14)
        assert th > 0 and rate < 0 and np.all(y[end:, 4] == 0)
        # With xi=0 exactly, r=om-rate*exp(-lambda*t) decreases to om.
        peak, final = (om-rate)/RPM, om/RPM
        assert 0 < final < peak < CAP
        tail = np.exp(-lam*T*np.arange(len(y)-end))
        close(y[end:, 3], (om-rate*tail)/RPM, rtol=1e-13)
        print(label, "min dr/dt bound, switch deg, deg/s, xi rad, peak/final rpm",
              bound, th/RAD, rate/RAD, residual, peak, final)

    hit = int(np.flatnonzero(trial[:, 3] >= CAP)[0])
    assert hit == 92
    rising_speed(trial, hit)
    lo, hi = 0., T
    for _ in range(48):
        mid = (lo+hi)/2
        a, b = zoh(model, mid)
        _, rate, om = a@xt[hit-1]+b*trial[hit-1, 4]
        if om-rate < CAP*RPM:
            lo = mid
        else:
            hi = mid
    print("first crossing (ms), bracketing rpm", 1000*((hit-1)*T+hi), trial[hit-1:, 3])
    return [np.column_stack((y, (x[:, 0]+x[:, 1]/lam)/RAD))
            for y, x in ((plan, xp), (trial, xt), (branch, xb))]


def examples(old, bridge, u, f, weights):
    traces = []
    standard = problem(old, (*weights[:3], 0.))
    for gain in (coefficients(riccati(*standard)[0]), coefficients(f)):
        y, _ = response(old, feedback(gain), [.5*RAD, 0., 0.], 5001)
        traces.append(y)
        print("law, first two frames (time, deg, deg/s, rpm, u, raw)", gain, y[:2])
        print("peak sample values, min angle, peak torque change", y.max(axis=0),
              y[:, 1].min(), abs(np.diff(y[:, 4], prepend=0)).max())
        beta = old[0]*y[:, 1]*RAD
        print("first sample with u > G*theta", y[np.argmax(y[:, 4] > beta), 0])
    base = coefficients(f)
    reference_check(base)
    traces.extend(bridge_trajectories(bridge, base, u))
    for s in (1., 1.5):
        ap = 1-s*(1-base[0])
        dc = s*base[1:]/(1-ap)
        close(dc, base[1:]/(1-base[0]))
        print("scale, memory, tau ms, DC, frozen .1 degree output", s, ap,
              -1000*T/m.log(ap), dc, dc[0]*.1*RAD)
    print("rpm at .1 degree reference excess", base[1]/base[3]*.1*RAD/RPM)
    return traces


def figures(traces, f, directory):
    import os
    os.environ["MPLCONFIGDIR"] = directory
    import book_plot as book
    plt = book.setup()
    ink, blue, teal, red = book.INK, book.BLUE, book.TEAL, book.RED

    def panel(ax, title, xlab, ylab, xmax):
        ax.set_title(title, loc="left", fontsize=12, color=ink, pad=12, weight="bold")
        ax.set(xlabel=xlab, ylabel=ylab, xlim=(0, xmax))

    def save(fig, key):
        book.export(fig, "ch02_" + key)

    fig, ax = plt.subplots(1, 3, figsize=(11.8, 4.65), layout="constrained")
    for y, lab, col, ls in zip(traces[:2], ["标准 LQR", "增量 LQR 172"], [blue, red], ["--", "-"]):
        ax[0].step(1000*y[:, 0], y[:, 4], where="post", color=col, ls=ls, label=lab)
        ax[1].plot(y[:, 0], y[:, 1], color=col, ls=ls)
        ax[2].plot(y[:, 0], y[:, 3], color=col, ls=ls)
    panel(ax[0], "（a）命令的建立", "时间 / ms", "力矩 / (N·m)", 350)
    panel(ax[1], "（b）车身回正", "时间 / s", "倾角 / °", 1.6)
    panel(ax[2], "（c）飞轮的加速与回落", "时间 / s", "相对转速 / rpm", 5)
    ax[0].axhline(1.6, color=ink, ls=":", lw=1.3)
    ax[0].text(78, 1.64, "1.6 N·m 仅作对照", fontsize=10)
    ax[0].legend(loc="upper right", bbox_to_anchor=(1., .85))
    ax[1].axhline(0., color=ink, lw=.8)
    ax[1].text(.9, .27, "初始倾角 0.5°", ha="center")
    for y, col in zip(traces[:2], (blue, red)):
        i = np.argmax(y[:, 3])
        x, height = (.29, 68) if col == blue else (.8, y[i, 3]+2)
        ax[2].text(x, height, "%.1f rpm" % y[i, 3], color=col)
        ax[2].plot(y[i, 0], y[i, 3], "o", color=col, ms=4)
    ax[2].set_ylim(0, 310)
    save(fig, "penalty")

    fig, ax = plt.subplots(1, 2, figsize=(10.9, 3.95), layout="constrained")
    k = np.arange(125)
    for s, col, ls in ((1., blue, "-"), (1.5, red, "--")):
        a = 1-s*f[3]
        first = -s*f[0]*.1*RAD
        impulse = first*a**k
        dc = first/(1-a)
        ax[0].step(k*2, np.cumsum(impulse), where="post", color=col, ls=ls,
                   label=rf"$s={s:.1f}$     {(-1000*T/m.log(a)):.2f} ms")
        ax[1].step(k*2, impulse*1000, where="post", color=col, ls=ls)
    ax[0].axhline(dc, color=ink, lw=1.1, ls=":")
    ax[0].text(10, dc+.005, "共同终值 %.4f N·m" % dc, fontsize=10)
    ax[0].set_ylim(0, .255)
    ax[0].legend(loc="lower right")
    panel(ax[0], "（a）角误差恒为 0.1°", "时间 / ms", "命令 / (N·m)", 240)
    panel(ax[1], "（b）仅首拍有 0.1° 角误差", "时间 / ms", "命令 / (mN·m)", 240)
    ax[1].text(85, 8, "首拍较大，随后衰减较快", color=red, fontsize=10)
    save(fig, "memory")

    fig, ax = plt.subplots(1, 3, figsize=(11.9, 5.0), layout="constrained")
    plan, trial, branch = traces[2:]
    for y, label, color, ls in (
            (plan, "75 拍定时", teal, "--"), (trial, "172（限幅）", red, "-"),
            (branch[75:], "150 ms 后重算", blue, "-.")):
        t = 1000*y[:, 0]
        ax[0].step(t, y[:, 4], where="post", color=color, ls=ls, label=label)
        ax[1].plot(t, y[:, 6], color=color, ls=ls)
        ax[2].plot(t, y[:, 3], color=color, ls=ls)
    panel(ax[0], "（a）施矩与撤矩", "时间 / ms", "力矩 / (N·m)", 200)
    panel(ax[1], "（b）发散分量过零", "时间 / ms", r"$\xi$ / °", 194)
    panel(ax[2], "（c）飞轮转速与上限", "时间 / ms", "相对转速 / rpm", 194)
    ax[0].set_ylim(-.09, 1.77)
    ax[0].legend(loc="center", bbox_to_anchor=(.42, .44), fontsize=11)
    ax[0].plot(150, branch[75, 4], "o", color=blue, ms=4)
    for axis in ax[1:]:
        axis.set_xlim(140, 194)
        axis.set_xticks([140, 150, 160, 172, 184, 194])
        for time in (150, 172):
            axis.axvline(time, color=ink, ls=":", lw=1., zorder=1)
    ax[1].set_ylim(-.15, .28)
    ax[1].axhline(0., color=ink, lw=.7, zorder=1)
    ax[1].plot(150, branch[75, 6], "o", color=blue, ms=5)
    ax[1].plot(172, branch[86, 6], "o", color=blue, ms=5)
    ax[1].text(152, .17, "同一状态出发", color=blue, fontsize=10)
    ax[1].text(174, .013, "撤矩", color=blue, fontsize=10)
    ax[2].set_ylim(2915, 3016)
    ax[2].axhline(CAP, color=ink, ls=":", lw=1.25)
    ax[2].plot(1000*trial[-1, 0], trial[-1, 3], "o", color=red, ms=5)
    ax[2].text(152, 3003, "3000 rpm", fontsize=10)
    for y, i, col in ((branch, 86, blue), (plan, 75, teal)):
        ax[2].plot(1000*y[i, 0], y[i, 3], "o", color=col, ms=5)
        ax[2].text(192.5, y[i, 3]+1.8, "%.2f" % y[i, 3], ha="right", color=col, fontsize=10)
    save(fig, "bridge")


def main():
    parser = ArgumentParser(description=__doc__)
    for option in ("plot", "scipy"):
        parser.add_argument("--"+option, action="store_true")
    args = parser.parse_args()
    np.set_printoptions(precision=14)
    old, bridge, weights, ref = (OLD, BRIDGE, WEIGHTS, ARCHIVE)
    u = bridge_case(bridge)
    abqrn = problem(old, weights)
    a, b, q, r, n = abqrn
    f, p, residual, horizon = riccati(*abqrn)
    close(f, ref, rtol=1e-10)
    close(p[3], (r-1)*f, rtol=1e-10)
    print("Aa, Ba, diag Q, R, N", a, b, q.diagonal(), r, n)
    print("horizon, relative residual, P, d", horizon, residual, p, r+b@p@b)
    print("F, error, coefficients, roots", f, max(abs(f-ref)), coefficients(f),
          np.linalg.eigvals(a-np.outer(b, f)))
    cross_checks(old, abqrn, f, p, args.scipy)
    omitted = riccati(a, b, q, r, 0*n)[0]
    close(omitted, riccati(a, b, q, r+1, n)[0], rtol=1e-10)
    print("omitted cross term", coefficients(omitted))
    traces = examples(old, bridge, u, f, weights)
    if args.plot:
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as directory:
            figures(traces, f, directory)
    print("Chapter 2 checks passed.")


if __name__ == "__main__":
    main()
