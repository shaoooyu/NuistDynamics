"""第五章。从恒矩解到离散状态反馈。除 --scipy 外不需 SciPy。"""
import argparse
import math
from pathlib import Path

import numpy as np


G = 59.9354934
J = G * 0.052483054085
W = G * 0.000143251770164
DEG = math.pi / 180
RPM = math.pi / 30
T = 0.002
KP = 11.765 * 8.5
KQ = 8.5
KW = KP * 0.000035


def initial(angle=0.5, rate=0., rpm=0.):
    """输入度、度每秒、相对 rpm，返回 rad 和两个 rad/s。"""
    q = rate * DEG
    return np.array([angle * DEG, q, q + rpm * RPM])

LAWS = {"P": np.array([KP, 0., 0.]), "PD": np.array([KP, KQ, 0.]),
        "三环": np.array([KP, KQ, KW])}


def plant(g=G):
    """三行依次为倾角、横滚角速度、飞轮绝对角速度的导数。"""
    A = np.array([[0., 1., 0.], [g/J, 0., 0.], [0., 0., 0.]])
    B = np.array([[0.], [-1/J], [1/W]])
    E = np.array([[0.], [1/J], [0.]])
    return A, B, E


def discrete(h=T, g=G):
    """一拍 h 秒。用半角式避开 cosh 很接近 1 时的相减。"""
    if not (math.isfinite(h) and h > 0 and math.isfinite(g) and g >= 0):
        raise ValueError("周期须为有限正数，重力矩系数须有限非负")
    if g == 0:
        c, p, b = 1., h, h*h/2
    else:
        lam = math.sqrt(g/J)
        c = math.cosh(lam*h)
        p = math.sinh(lam*h)/lam
        b = 2*(math.sinh(lam*h/2)/lam)**2
    Ad = np.array([[c, p, 0.], [g/J*p, c, 0.], [0., 0., 1.]])
    Bd = np.array([[-b/J], [-p/J], [h/W]])
    Ed = np.array([[b/J], [p/J], [0.]])
    return Ad, Bd, Ed


def scalar(x, u, h, d=0., g=G):
    """将倾角原点平移，再用第二章的两个指数推进。"""
    theta, q, omega = x
    if g == 0:
        a = (d-u)/J
        return np.array([theta+h*q+h*h*a/2, q+h*a, omega+h*u/W])
    lam = math.sqrt(g/J)
    offset = (u-d)/g
    plus = (theta-offset+q/lam)*math.exp(lam*h)/2
    minus = (theta-offset-q/lam)*math.exp(-lam*h)/2
    return np.array([offset+plus+minus, lam*(plus-minus), omega+h*u/W])


def direct(x, u, t):
    """第三章恒矩公式，直接代入全部时长。"""
    a, q, w = x
    lam = math.sqrt(G/J)
    c, s = math.cosh(lam*t), math.sinh(lam*t)
    return np.array([u/G+(a-u/G)*c+q*s/lam, (a-u/G)*lam*s+q*c, w+t*u/W])


def constant(steps, start, u):
    A, B, _ = plant()
    Ad, Bd, _ = discrete()
    xs, xm, xe = start.copy(), start.copy(), start.copy()
    for k in range(steps):
        xs = scalar(xs, u, T)
        xm = Ad @ xm + Bd[:, 0]*u
        xe = xe + T*(A @ xe + B[:, 0]*u)
    return direct(start, u, steps*T), xs, xm, xe


def reach(A, B):
    """比较独立方向。先把每行最大的绝对值缩到 1，打印奇异值供复核。"""
    C = np.column_stack((B, A @ B, A @ A @ B))
    sizes = np.max(abs(C), axis=1, keepdims=True)
    scaled = C / np.where(sizes > 0, sizes, 1.)
    s = np.linalg.svd(scaled, compute_uv=False)
    rank = np.count_nonzero(s > 1e-10*s[0])
    return C, s, rank


def closed(L, h=T):
    Ad, Bd, _ = discrete(h)
    return Ad + Bd @ L.reshape(1, 3)


def residual(h):
    """只在收敛的车身两行求和，避开完整系统的单位极点。"""
    M = closed(LAWS["PD"], h)[:2, :2]
    if max(abs(np.linalg.eigvals(M))) >= 1:
        raise ValueError("车身不收敛")
    total = np.linalg.solve(np.eye(2)-M, initial()[:2])
    return h*(LAWS["PD"][:2] @ total)/(W*RPM)


def trajectory(L, h=T, end=30., start=None):
    Ad, Bd, _ = discrete(h)
    if not (math.isfinite(end) and end >= 0 and abs(round(end/h)*h-end) < 1e-12):
        raise ValueError("请选择整拍终止时间")
    t = np.arange(round(end/h)+1)*h
    x = np.zeros((len(t), 3))
    x[0] = initial() if start is None else start
    for k in range(len(t)-1):
        u = L @ x[k]
        x[k+1] = Ad @ x[k] + Bd[:, 0]*u
    return t, x


def experiments():
    np.set_printoptions(precision=11)
    print("5A 开环特征值", np.linalg.eigvals(plant()[0]))
    print("Ad, Bd, Ed", *discrete())
    for steps in (1, 75):
        print(steps, "拍，倾角 / 度，速率 / (度/s)，相对 rpm")
        for x in constant(steps, initial(1), 1.6):
            print(*np.degrees(x[:2]), (x[2]-x[1])/RPM)
    for g in (G, 0.):
        for A, B, E in (plant(g), discrete(T, g)):
            C, s, rank = reach(A, B)
            print("重力矩系数", g, "可控性矩阵、缩放后奇异值、秩", C, s, rank)
    print("5B 数字反馈的极点及模")
    for h in (T/2, T, 2*T):
        for name, L in LAWS.items():
            z = np.linalg.eigvals(closed(L, h))
            print(h, name, z, abs(z))
        print("PD 渐近 rpm", residual(h))
    traces = {}
    A, B, _ = plant()
    for name, L in LAWS.items():
        s = np.linalg.eigvals(A + B @ L[None, :])
        print(name, "连续闭环每 2 ms 观察一次", np.exp(s*T))
        t, x = trajectory(L)
        n = (x[:, 2]-x[:, 1])/RPM
        print("30 s 末角度、末 rpm、峰值 |rpm|、峰值 |u|",
              x[-1, 0]/DEG, n[-1], max(abs(n)), max(abs(x @ L)))
        traces[name] = t, x
    return (traces,)


def check_proportional():
    """式（5.23）。先看判别式，再决定能否用共同的模。"""
    a = KP/G
    lam = math.sqrt(G/J)
    critical = math.acosh(1+8*(a-1)/(2-a)**2)/lam
    print("纯 P 判别式变号周期（s）", critical)
    for period in (.001, .002, .004, 1.5):
        h = 2*math.sinh(lam*period/2)**2
        trace, det = 2+(2-a)*h, 1+a*h
        delta = (2-a)**2*h**2 + 8*(1-a)*h
        body = closed(LAWS["P"], period)[:2, :2]
        roots = np.linalg.eigvals(body)
        print("周期（s）、判别式、车身极点", period, delta, roots)
        np.testing.assert_allclose([np.trace(body), np.linalg.det(body)],
                                   [trace, det], rtol=1e-10)
        assert (delta < 0) == (period < critical)
        assert np.all(abs(roots)>1)
        if delta < 0:
            np.testing.assert_allclose(abs(roots), math.sqrt(det), rtol=1e-12)
        else:
            assert np.isreal(roots).all()


def check(traces):
    check_proportional()
    close = np.testing.assert_allclose
    for g, rank in ((G, 3), (0., 2)):
        for h in (T/2, T, T*2):
            A, B, E = plant(g)
            Ad, Bd, Ed = discrete(h, g)
            assert reach(A, B)[2] == reach(Ad, Bd)[2] == rank
            x = initial(1., 3., -100)
            y = Ad @ x + Bd[:, 0]*1.6 + Ed[:, 0]*.2
            close(y, scalar(x, 1.6, h, .2, g), atol=1e-14)
            if g == 0:
                close(np.array([0., J, W]) @ (y-x), h*.2, atol=1e-14)
    for rate in (0., 3., -3., -1.):
        for start, u, steps in [(initial(rate=rate), 0., 200), (initial(1), 1.6, 75)]:
            ref, xs, xm, xe = constant(steps, start, u)
            close([xs, xm], [ref, ref], atol=1e-12)
    assert discrete()[1][1, 0] < 0 < discrete()[1][2, 0]
    for name, L in LAWS.items():
        t, x = traces[name]
        z, V = np.linalg.eig(closed(L))
        # 逐拍递推与各方向独立乘倍率相比较。
        coeff = np.linalg.solve(V, initial().astype(complex))
        for k in (1, 75, 500, 10000, len(t)-1):
            close(V @ (coeff*z**k), x[k], atol=1e-8)
        close(trajectory(L, end=.15, start=-initial())[1], -x[:76], atol=1e-13)
        close(trajectory(L, end=.15, start=np.zeros(3))[1], 0)
        if name != "三环":
            assert 1. in z
            body = max(abs(z[z != 1.]))
            assert (body > 1) if name == "P" else (body < 1)
        else:
            assert max(abs(z)) < 1
    for h in (T/2, T):
        t, x = trajectory(LAWS["PD"], h)
        close((x[-1, 2]-x[-1, 1])/RPM, residual(h), atol=1e-8)
    for h in (-1., 0., math.nan, math.inf):
        try:
            discrete(h)
        except ValueError:
            continue
        raise AssertionError("非法周期")


def scipy_check():
    from scipy.linalg import expm
    errors = []
    for g in (G, 0.):
        A, B, E = plant(g)
        block = np.zeros((5, 5))
        block[:3] = np.column_stack((A, B, E))
        for h in (T/2, T, 2*T):
            exact = expm(block*h)[:3]
            errors.append(np.max(abs(exact-np.column_stack(discrete(h, g)))))
        if g == G:
            for steps in (1, 75):
                y = expm(block*steps*T) @ np.array([DEG, 0., 0., 1.6, 0.])
                errors.append(np.max(abs(y[:3]-constant(steps, initial(1), 1.6)[2])))
            for L in LAWS.values():
                analog = expm((A+B @ L[None, :])*T)
                print("连续闭环观察与数字闭环矩阵最大元素差", np.max(abs(analog-closed(L))))
    print("分块指数最大绝对误差", max(errors))
    assert max(errors) < 1e-11

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="无图回归")
    group.add_argument("--plot", action="store_true", help="导出本章全部插图")
    group.add_argument("--scipy", action="store_true", help="分块指数交叉核验")
    args = parser.parse_args()
    data = experiments()
    check(*data)
    print("第五章检查通过")
    if args.scipy:
        scipy_check()
        return
    if args.check:
        return
    import matplotlib
    if args.plot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from ch05_figures import draw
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
