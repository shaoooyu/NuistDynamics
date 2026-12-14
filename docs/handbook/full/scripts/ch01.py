"""第1章。默认复算模型，--plot 重绘本章 PNG，使用方法见附录 B。"""
from argparse import ArgumentParser
from pathlib import Path
import math as m

import numpy as np

HERE = Path(__file__).resolve().parents[1]
MASS, GRAVITY, CAD = 15.8, 9.7949, 0.008352841
G = 59.9354934
J = G * 0.052483054085
W = G * 0.000143251770164
U, T = 1.6, 0.002
RAD, RPM = m.pi / 180, m.pi / 30
L = m.sqrt(G / J)
MU = m.sqrt(G / (J + W))
CAP, START = 3000 * RPM, 2700 * RPM
ALPHA = U / G
TEST_T = 0.160


# 三个历史模型中心，取前三个动力学参数。
DEMO = (G, J, W)
CENTERS = {
    "old": (56.64955150053123, 3.8913540414534977, 0.008528706672533849),
    "bridge": (31.183756587962346, 3.970101211294012, 0.008590301063906654),
    "p21+p22": (59.93549340390091, 3.145597741926155, 0.0085858655257334),
}


def full(t, theta=RAD, q=0., r=START, *, model=DEMO):
    """Virtual trajectory with +U maintained, even after reaching the speed limit."""
    Ge, Je, We = model
    lam, alpha = m.sqrt(Ge/Je), U/Ge
    c, s = np.cosh(lam*t), np.sinh(lam*t)
    angle = alpha + (theta-alpha)*c + q*s/lam
    rate = lam*(theta-alpha)*s + q*c
    omega = r + q + U*t/We
    return angle, rate, omega


def zeta(theta, q, omega, *, model=DEMO):
    Ge, Je, We = model
    return theta + (Je*q + We*(omega-CAP)) / m.sqrt(Ge*(Je+We))


def hit_time(model=DEMO):
    # Monotone for the chapter's q0=0, 0 < theta0 < U/G and positive full torque.
    lo, hi = 0., (CAP - START)*model[2]/U
    for _ in range(55):
        mid = (lo+hi)/2
        _, q, om = full(mid, model=model)
        if om-q < CAP:
            lo = mid
        else:
            hi = mid
    return hi


def check_integral(model, t, expected):
    """Independent state choice [theta, H, W*Omega], integrated with RK4."""
    Ge, Je, We = model

    def rhs(y):
        angle, total, spin = y
        return np.array([(total-spin)/Je, Ge*angle, U])

    dt = t/256
    y = np.array([RAD, We*START, We*START])
    for _ in range(256):
        a = rhs(y)
        b = rhs(y + dt*a/2)
        c = rhs(y + dt*b/2)
        d = rhs(y + dt*c)
        y += dt*(a + 2*b + 2*c + d)/6
    th, H, Hw = y
    np.testing.assert_allclose([th, (H-Hw)/Je, Hw/We], expected, rtol=1e-10, atol=1e-12)


def check_identification():
    """表 1-2。由给定中心生成两频响应，不依赖历史原始记录。"""
    omega = 2*m.pi*np.array([.55, .70])
    x = omega**2
    design = np.column_stack((np.ones(2), x))
    expected = {"old": 14.56, "bridge": 7.85, "p21+p22": 19.05}
    for name, (Ge, Je, We) in CENTERS.items():
        ratio = Ge/Je
        assert round(ratio, 2) == expected[name]
        assert m.isclose((Ge/1.1)/(Je/1.1), ratio)
        for tau in (0., .01):
            Pq = 1j*omega/((Ge+Je*x)*(1+1j*omega*tau))
            Y = -omega*np.imag(1/Pq)
            np.testing.assert_allclose(np.linalg.solve(design, Y), [Ge, Je])
        print(name, "Ge, Je, We, Ge/Je, Y (from fitted center)", Ge, Je, We, ratio, Y)

    Ge, Je, _ = CENTERS["p21+p22"]
    y = design @ [Ge, Je]
    g, j = np.linalg.solve(design, y*np.array([.98, 1.02]))
    delta = .02*y.sum()/(x[1]-x[0])
    assert m.isclose(j-Je, delta)
    assert [round(v, 2) for v in y] == [97.50, 120.79]
    assert (round(g, 2), round(j, 3), round(delta, 3)) == (50.94, 3.735, .590)
    assert round(g/j, 2) == 13.64
    print("opposite 2% shifts: delta omega^2, Ge, Je, delta Je, Ge/Je", x[1]-x[0], g, j, delta, g/j)


def compare_centers(centers):
    """Table 1-1. A failed switch alone leaves the verdict open."""
    print("Centers: +U from 1 deg, q=0, n=2700 rpm; no lag. Limits: ±3000 rpm.")
    for name, model in centers.items():
        Ge, Je, We = model
        lam = m.sqrt(Ge/Je)
        assert 0 < RAD < U/Ge and 0 <= START < CAP
        switch = -m.log1p(-Ge*RAD/U)/lam
        th, q, om = full(switch, model=model)
        check_integral(model, switch, (th, q, om))
        assert th > 0 and q < 0 and abs(th+q/lam) < 1e-13
        peak = om-q
        hit = hit_time(model)
        _, qh, oh = full(hit, model=model)
        assert abs(oh-qh-CAP) < 1e-10

        # At TEST_T the comparison trajectory is still below the cap.
        probe = full(TEST_T, model=model)
        check_integral(model, TEST_T, probe)
        z = zeta(*probe, model=model)
        assert TEST_T < hit
        # Before switch qdot < 0 so r increases. With u=0 afterwards
        # r = om - q*exp(-lam*dt) decreases to om. Check BOTH endpoints.
        feasible = START < om <= peak <= CAP
        excluded = z > 0
        assert not (feasible and excluded)
        verdict = "feasible" if feasible else "excluded" if excluded else "undetermined"
        print(f"{name}  G,J,W={model}  lambda={lam:.6f}/s  G*theta0={Ge*RAD:.6f} Nm")
        print(f"  full torque (continued): xi=0 at {switch*1000:.4f} ms, n={peak/RPM:.4f} rpm,"
              f" cap at {hit*1000:.4f} ms")
        print(f"  full torque at {TEST_T*1000:.0f} ms: n={(probe[2]-probe[1])/RPM:.3f} rpm,"
              f" zeta={z/RAD:+.6f} deg  {verdict}")
        if feasible:
            print(f"  switch to zero: theta={th/RAD:.6f} deg, q={q/RAD:.6f} deg/s,"
                  f" final n={om/RPM:.4f} rpm, minimum margin={(CAP-peak)/RPM:.4f} rpm")
        assert verdict == {"old": "excluded", "bridge": "feasible", "p21+p22": "excluded"}[name]


def verify():
    h = G / (MASS * GRAVITY)
    print("G,J,W,h,mh²,W/CAD-1", G, J, W, h, MASS*h*h, W/CAD-1)
    print("lambda, tau, doubling, discrete poles", L, 1/L, m.log(2)/L, m.exp(L*T), m.exp(-L*T), 1)
    print("1°, 5° moments; full at 1° in deg/s²", G*m.sin(RAD), G*m.sin(5*RAD),
          (G*m.sin(RAD)-U)/J/RAD)
    print("static linear / nonlinear (deg)", ALPHA/RAD, m.asin(ALPHA)/RAD)
    print("linear rates at 0°, 1°, 1° with 20 ms wait (deg/s)", L*ALPHA/RAD,
          L*(ALPHA/RAD-1), L*(ALPHA*m.exp(-L*.02)/RAD-1))
    for height in (.30, h, .45):
        print("h, G, static deg", height, MASS*GRAVITY*height,
              m.asin(U/(MASS*GRAVITY*height))/RAD)
    print("bare CAD: H, E at 3000, t0, t2700 for 1.6 physical N m",
          CAD*CAP, CAD*CAP**2/2, CAD*CAP/U, CAD*(CAP-START)/U)
    # Fixed frame. Express the bias and inertia on the same command-equivalent scale.
    bias = G*m.sin(.1*RAD)
    hold = (W/G)*CAP/m.sin(.1*RAD)
    assert m.isclose(bias*hold, W*CAP, rel_tol=1e-12)
    print("demo: t2700 at U, bias at 0.1 deg, time from rest to 3000", W*(CAP-START)/U, bias, hold)
    print("reference projection (N m)", .00835*(CAP-START)/.5)
    t0 = -m.log1p(-RAD/ALPHA)/L
    th, q, om = full(t0)
    print("first possible xi zero: t, impulse, angle, rate, relative rpm", t0, U*t0, th/RAD, q/RAD, (om-q)/RPM)
    assert abs(th + q/L) < 1e-14
    hit = hit_time()
    _, qhit, ohit = full(hit)
    assert abs(ohit-qhit-CAP) < 1e-10 and TEST_T < hit < t0
    print("hit time (s), rpm at switch from rest, final rpm", hit, (om-q-START)/RPM, (om-START)/RPM)
    th, q, om = full(TEST_T)
    z = zeta(th, q, om)
    k = m.cosh(L*TEST_T) + MU/L*m.sinh(L*TEST_T)
    bound = RAD - z/k
    print("mu, t, angle, rate, rpm, zeta deg, necessary upper bound deg",
          MU, TEST_T, th/RAD, q/RAD, (om-q)/RPM, z/RAD, bound/RAD)
    assert z > 0 and (om-q) < CAP and abs(zeta(*full(TEST_T, bound))) < 1e-14

    # Exact piecewise-constant propagation, including torque reversals.
    # Check the comparison in (1.30) even on paths continued past the cap.
    rng = np.random.default_rng(172)
    count = 256
    theta = np.full(count, RAD)
    rate = np.zeros(count)
    omega = np.full(count, START)
    c, s = m.cosh(L*T), m.sinh(L*T)
    for i in range(round(TEST_T/T)):
        u = rng.uniform(-U, U, count)
        u[0] = U
        theta, rate = (c*theta+s*rate/L+(1-c)*u/G,
                       L*s*theta+c*rate-L*s*u/G)
        omega += T*u/W
        probe = zeta(theta, rate, omega)
        lower = zeta(*full((i+1)*T))
        assert abs(probe[0]-lower) < 1e-11 and np.min(probe) >= lower - 1e-11
    print("comparison checked on", count, "trajectories at", i+1, "ticks")

    A = np.array([[0, 1, 0], [G/J, 0, 0], [0, 0, 0]])
    B = np.array([0., -1/J, 1/W])
    C = np.column_stack([B, A@B, A@A@B])
    np.testing.assert_allclose(np.linalg.det(C), G/(J**3*W))
    np.testing.assert_allclose(np.sort(np.linalg.eigvals(A)), [-L, 0., L])
    A[1, 0] = 0
    free = np.column_stack([B, A@B, A@A@B])
    assert np.linalg.matrix_rank(free) == 2
    print("rank, det, det at G=0", np.linalg.matrix_rank(C), np.linalg.det(C), np.linalg.det(free))
    # Integrate using relative speed as third state. Also integrate external impulse
    # and mechanical work including the internal couple, independently of full().
    def rhs(x, u, d, nonlinear):
        theta, q, r = x[:3]
        ext = G*(m.sin(theta) if nonlinear else theta) + d
        acc = (ext-u)/J
        return np.array([q, acc, u/W-acc, ext, u*r+d*q])

    def energy(x, nonlinear):
        th, q, r = x[:3]
        return (J*q*q+W*(q+r)**2)/2 + G*(m.cos(th) if nonlinear else 1-th*th/2)

    for nonlinear in (False, True):
        x = np.array([RAD, 0., START, 0., 0.])
        e0 = energy(x, nonlinear)
        dt = .00025
        for i in range(round(TEST_T/dt)):
            u, d = ((-.55, .08) if i % 80 < 40 else (1.2, -.13)) if nonlinear else (U, 0.)
            def f(state):
                return rhs(state, u, d, nonlinear)
            a = f(x)
            b = f(x+dt*a/2)
            c = f(x+dt*b/2)
            x += dt*(a+2*b+2*c+f(x+dt*c))/6
        dh = J*x[1]+W*(x[1]+x[2]-START)-x[3]
        de = energy(x, nonlinear)-e0-x[4]
        print("nonlinear", nonlinear, "momentum, energy residuals", dh, de)
        assert abs(dh) < 1e-10 and abs(de) < 1e-8
        if not nonlinear:
            np.testing.assert_allclose(x[:3], [th, q, om-q], rtol=1e-10)


def plots():
    import os
    import tempfile
    with tempfile.TemporaryDirectory() as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import book_plot as book
        plt = book.setup(grid=False)
        for key, draw in (("mechanics", mechanics), ("capture", capture), ("reserve", reserve)):
            fig = draw(plt)
            book.export(fig, "ch01_" + key)


INK, GREY, BLUE, ORANGE, TEAL = "#172f43", "#50667a", "#195c9c", "#b74219", "#007667"


def arrow(ax, start, end, color, width=2.1, style="-|>"):
    ax.annotate("", xy=end, xytext=start, arrowprops=dict(arrowstyle=style, color=color,
                lw=width, shrinkA=0, shrinkB=0, mutation_scale=16), zorder=6)


def arc(ax, center, radius, a, b, color):
    alpha = np.linspace(a*RAD, b*RAD, 140)
    x, y = center[0]+radius*np.cos(alpha), center[1]+radius*np.sin(alpha)
    ax.plot(x[:-4], y[:-4], lw=2.3, color=color, zorder=4)
    arrow(ax, (x[-6], y[-6]), (x[-1], y[-1]), color)


def mechanics(plt):
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 5.45), gridspec_kw={"wspace": .06})
    for pane in (ax, bx):
        pane.axis("off")
        pane.set_aspect("equal")
        pane.set(xlim=(-2.35, 2.35), ylim=(-.68, 4.06))
    ax.set_title("（a）绕接地线取矩")
    bx.set_title("（b）把轴上的内力偶分开看")
    ax.fill_between([-2.2, 2.2], -.16, 0, color="#e0e7ec")
    ax.plot([-2.2, 2.2], [0, 0], color=GREY)
    ax.plot([0, 0], [0, 3.97], "--", color=GREY)
    v = np.array([m.sin(28*RAD), m.cos(28*RAD)])
    p = np.array([-v[1], v[0]])
    x, y = v*3.3
    ax.plot([0, 3.96*v[0]], [0, 3.96*v[1]], color=INK, lw=7, solid_capstyle="round")
    a, b = -p*.28, 3.3*v-p*.28
    ax.plot([0,a[0]], [0,a[1]], color=GREY, lw=.8)
    ax.plot([x,b[0]], [y,b[1]], color=GREY, lw=.8)
    arrow(ax, a, b, GREY, 1.2, "<->")
    ax.text(1.18, 1.19, "$h$", fontsize=18, bbox={"facecolor":"white", "edgecolor":"none", "pad":.6})
    arc(ax, (0, 0), 1.20, 90, 62, BLUE)
    ax.text(.24, 1.33, r"$\theta$", color=BLUE, fontsize=18)
    ax.plot([x, x], [.25, y], ":", color=GREY)
    ax.plot([0, x], [y+.62, y+.62], lw=.5, color=GREY)
    ax.plot([x, x], [y+.1, y+.74], ":", color=GREY)
    arrow(ax, (0, y+.62), (x, y+.62), GREY, 1.3, "<->")
    ax.text(x/2, y+.74, r"$h\sin\theta$", ha="center", fontsize=16)
    ax.scatter([x], [y], s=115, facecolor=ORANGE, edgecolor="white", zorder=7)
    ax.text(x+.14, y-.08, "$C$", fontsize=16)
    arrow(ax, (x, y), (x, .88), ORANGE, 2.6)
    ax.text(x+.12, 1.58, "$mg$", color=ORANGE, fontsize=17)
    arrow(ax, (0, 0), (-.67, 1.46), TEAL, 2.4)
    ax.text(-.71, 1.56, "接地合力", ha="right", color=TEAL)
    ax.scatter([0], [0], s=80, color=INK, zorder=7)
    ax.text(-.25, -.4, "$O$", ha="center", fontsize=16)
    ax.text(-2.12, 3.14, "沿轴看向车头\n顺时针取正", color=BLUE, linespacing=1.7)
    ax.text(.14, -.44, "接地线的投影", color=GREY)
    center = (0., 2.20)
    for radius, fc, ec, width in [(1.15, "#edf3f8", INK, 2), (.95, "white", GREY, 1),
                                   (.22, "#d8e6ef", INK, 2)]:
        bx.add_patch(plt.Circle(center, radius, facecolor=fc, edgecolor=ec, lw=width))
    arc(bx, center, .73, 185, -20, BLUE)
    arc(bx, center, 1.48, 8, 172, TEAL)
    bx.text(0, 3.82, r"车架受矩  $-u$", color=TEAL, ha="center", fontsize=14)
    bx.text(0, 1.70, r"飞轮  $+u$", ha="center", color=BLUE, fontsize=14)
    bx.text(0, 2.2, r"$\otimes$", ha="center", va="center", fontsize=19)
    bx.plot([.2, 1.35, 2.1], [2.16, 1.6, 1.6], color=GREY, lw=1)
    bx.text(1.74, 1.29, "飞轮轴", ha="center")
    bx.text(0, .45, r"$\Omega=q+r$", ha="center", fontsize=22)
    bx.text(0, -.27, r"$q$  车身对地      $r$  飞轮相对车身", ha="center")
    return fig


def capture(plt):
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.7, 4.6), gridspec_kw={"wspace": .29})
    ax.set_title("（a）力矩受限时的两条边界")
    bx.set_title("（b）同样的角度，允许多快地外倾")
    x = np.linspace(-2.25, 2.25, 200)
    lo, hi = L*(-ALPHA/RAD-x), L*(ALPHA/RAD-x)
    ax.fill_between(x, lo, hi, color="#e1f3ef")
    ax.plot(x, hi, color=ORANGE, lw=2.4)
    ax.plot(x, lo, color=ORANGE, lw=2.4)
    ax.plot(x, -L*x, linestyle="--", color=TEAL, lw=1.7)
    ax.text(-1.86, 4.2, r"$\xi=0$", fontsize=16, color=TEAL)
    ax.text(.33, 8.3, r"$\xi\geq U/G$", color=ORANGE, fontsize=16)
    ax.text(-1.84, -9.4, r"$\xi\leq -U/G$", color=ORANGE, fontsize=16)
    for xx, yy, s, col in [(1, 3.5, "A", ORANGE), (1, -2, "B", INK), (2, -3.7, "C", INK)]:
        ax.scatter([xx], [yy], s=44, color=col, zorder=4)
        ax.text(xx-.22, yy+.47, s, color=col, weight="bold")
    ax.set(xlim=(-2.25, 2.25), ylim=(-11, 11), xticks=[-2,-1,0,1,2],
           ylabel=r"横滚角速度 $q$（°/s）", xlabel=r"横滚角 $\theta$（°）")
    ax.axvline(0, color=GREY, lw=.9)
    th = np.linspace(0, 1.85, 200)
    for d, color, style in [(0, BLUE, "-"), (.02, TEAL, "--"), (.05, ORANGE, "-.")]:
        bx.plot(th, L*(ALPHA/RAD*m.exp(-L*d)-th), color=color, lw=2.5, ls=style,
                label=f"等待 {d*1000:.0f} ms")
    bx.set(xlim=(0, 1.85), ylim=(-3.2, 7.4), xticks=[0,.5,1,1.5],
           xlabel=r"正侧初始倾角 $\theta_0$（°）", ylabel=r"初始速率上界（°/s）")
    bx.vlines(1, -3.2, L*(ALPHA/RAD-1), lw=1.3, color=GREY, linestyle=":")
    bx.scatter([1], [L*(ALPHA/RAD-1)], color=BLUE, zorder=4)
    bx.annotate("2.31°/s", (1, L*(ALPHA/RAD-1)), xytext=(1.21, 3.06),
                color=BLUE, arrowprops={"arrowstyle": "-", "color": BLUE})
    bx.legend(loc="upper right", frameon=False, fontsize=11)
    for pane in (ax, bx):
        pane.axhline(0, color=GREY, lw=.9)
        pane.grid(alpha=.95)
        pane.set_axisbelow(True)
    return fig


def reserve(plt):
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=True, gridspec_kw={"hspace": .19})
    ax, bx = axes
    t = np.linspace(0, .28, 1001)
    th, q, om = full(t)
    t_hit = hit_time()
    t_zero = -m.log1p(-RAD/ALPHA)/L
    for pane in axes:
        pane.set_xlim(0, 280)
        pane.axvspan(1000*t_hit, 280, color="#faf1ec")
        pane.axvline(1000*t_hit, lw=1.35, ls=":", color=ORANGE)
        pane.axvline(1000*t_zero, lw=1.35, ls=":", color=GREY)
        pane.grid(alpha=.95)
        pane.set_axisbelow(True)
    for pane, data, color, label in [(ax, th/RAD, BLUE, r"倾角 $\theta$"),
                                    (ax, (th+q/L)/RAD, TEAL, r"发散分量 $\xi$"),
                                    (bx, (om-q)/RPM, INK, r"相对转速 $n$")]:
        mask = t <= t_hit
        pane.plot(t[mask]*1000, data[mask], color=color, lw=2.7, label=label)
        pane.plot(t[~mask]*1000, data[~mask], color=color, lw=2.4, ls="--")
    ax.axhline(0, color=GREY, lw=1)
    ax.set(ylabel="角度（°）", ylim=(-.34, 1.16))
    ax.legend(loc="lower left", ncol=2, frameon=False)
    ax.text(177, .98, "超过转速上限的假想延拓", color=ORANGE, fontsize=11)
    ax.scatter([t_zero*1000], [0], color=TEAL, zorder=5)
    ax.text(237, -.22, f"{t_zero*1000:.0f} ms", color=TEAL, ha="right")
    bx.axhline(3000, lw=1.45, color=ORANGE)
    bx.text(6, 3018, "相对转速上限 3000 rpm", color=ORANGE)
    bx.scatter([t_hit*1000], [3000], color=ORANGE, zorder=5)
    bx.text(175, 2900, f"{t_hit*1000:.1f} ms", color=ORANGE)
    bx.set(ylabel=r"相对转速 $n$（rpm）", xlabel="从开始施矩起算的时间（ms）",
           ylim=(2650, 3250), xticks=np.arange(0, 281, 40))
    return fig


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    centers = CENTERS
    verify()
    compare_centers(centers)
    check_identification()
    if args.plot:
        plots()
