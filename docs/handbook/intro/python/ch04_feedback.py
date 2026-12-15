"""第四章。连续反馈分四次取斜率，数字反馈每拍只取一次命令。"""
import argparse
import math
from pathlib import Path

import numpy as np


# 第三章演示模型。请求和净矩理想相等，采用命令等效尺度。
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


def grid(end, h):
    if not (math.isfinite(h) and math.isfinite(end) and end >= h > 0):
        raise ValueError("请检查时长与正步长")
    count = round(end / h)
    if abs(count*h - end) > 1e-12:
        raise ValueError("请用整步到达终点")
    return h * np.arange(count + 1)


def clip(x, bound):
    return min(bound, max(-bound, x))


def cascade(theta, q, omega, base=0.):
    """保留默认各层限制。返回修正、目标角、目标速率、力矩。"""
    trim = clip(-0.000035 * omega, 3*DEG)
    target = clip(base + trim, 3*DEG)
    requested = clip(11.765 * (target - theta), 0.5)
    return trim, target, requested, clip(8.5 * (q - requested), 1.6)


def hold(theta, q, omega, u, h):
    """第三章恒矩解析解。一整拍内不重算 u。"""
    lam = math.sqrt(G / J)
    c, s = math.cosh(lam*h), math.sinh(lam*h)
    return (c*theta + s/lam*q - 2*math.sinh(lam*h/2)**2*u/G,
            lam*s*(theta-u/G) + c*q, omega + h*u/W)


def continuous(theta, q, omega, kp, kq, h):
    """四阶 Runge-Kutta。四次都按当时姿态算 PD，同时积两种符号的面积。"""
    def slope(a, v):
        u = kp*a + kq*v
        return v, (G*a-u)/J, u

    v1, a1, u1 = slope(theta, q)
    v2, a2, u2 = slope(theta+h*v1/2, q+h*a1/2)
    v3, a3, u3 = slope(theta+h*v2/2, q+h*a2/2)
    v4, a4, u4 = slope(theta+h*v3, q+h*a3)
    theta += h*(v1+2*v2+2*v3+v4)/6
    q += h*(a1+2*a2+2*a3+a4)/6
    omega += h*(u1+2*u2+2*u3+u4)/(6*W)
    pos = h*(max(u1, 0)+2*max(u2, 0)+2*max(u3, 0)+max(u4, 0))/6
    neg = h*(min(u1, 0)+2*min(u2, 0)+2*min(u3, 0)+min(u4, 0))/6
    return theta, q, omega, pos, neg


def run(kp=KP, kq=KQ, kw=0., period=None, end=30., start=None, h=0.001):
    """period 为 None 算连续 PD，此时 h 是积分步长。其余情况精确推进一拍。"""
    if period is None and kw != 0:
        raise ValueError("含轮速的对照使用采样反馈，请指定周期")
    t = grid(end, h if period is None else period)
    x = np.zeros((len(t), 3))
    x[0] = initial() if start is None else start
    if not np.all(np.isfinite([kp, kq, kw, *x[0]])):
        raise ValueError("增益和初态须有限")
    areas = np.zeros((len(t), 2))
    for k in range(len(t)-1):
        theta, q, omega = x[k]
        if period is None:
            a, v, w, pos, neg = continuous(theta, q, omega, kp, kq, h)
            x[k+1] = a, v, w
        else:
            u = kp*theta + kq*q + kw*omega
            x[k+1] = hold(theta, q, omega, u, period)
            pos, neg = period*max(u, 0), period*min(u, 0)
        areas[k+1] = areas[k] + (pos, neg)
    theta, q, omega = x.T
    u = kp*theta + kq*q + kw*omega   # 含末点候选，末点没有对应的面积
    n = (omega-q) / RPM
    return t, x, u, n, areas


def accumulation(limited, dt=T):
    """每个区间使用左端的误差，右端记下积分和受限输出。"""
    t = grid(2., dt)
    mid = round(1/dt)
    if 2*mid != len(t)-1:
        raise ValueError("步长必须对齐误差反向的时刻")
    integral = np.zeros_like(t)
    output = np.zeros_like(t)
    for k in range(len(t)-1):
        error = 1 if k < mid else -1
        value = integral[k] + error*dt
        integral[k+1] = clip(value, 0.5) if limited else value
        output[k+1] = clip(integral[k+1], 0.5)
    zero = mid + np.flatnonzero(integral[mid:] <= 1e-12)[0]
    return t, integral, output, t[zero]


def experiments():
    short = [run(kp, 0., end=0.5, start=initial(rate=q))
             for kp, q in [(G/2, 0), (G, 0), (G, 1), (KP, 0)]]
    print("4A  半秒倾角（度），半 G、G、G 带初速、强 P")
    print([float(a[1][-1, 0]/DEG) for a in short])
    pure = [run(kq=0., end=20., period=p) for p in (None, T)]
    for t, x, u, n, areas in pure:
        print("P 末两秒最大绝对倾角 / 度", max(abs(x[t>=18, 0]))/DEG)
    runs = [run(), run(period=T/2), run(period=T), run(period=T, kw=KW)]
    print("4B  30 s 角度 / 度，速率 / (度/s)，相对 rpm，峰值 |rpm|、|u|，正负面积与净角冲量")
    for name, (t, x, u, n, a) in zip(("连续", "1 ms", "2 ms", "三环"), runs):
        print(name, *[f"{v:.10g}" for v in
                      (*np.degrees(x[-1, :2]), n[-1], max(abs(n)), max(abs(u)),
                       *a[-1], sum(a[-1]))])
    print("连续 PD 渐近 rpm", G*KQ*initial()[0]/(W*(KP-G)*RPM))
    for state in (initial(0.5, 0, 300), np.array([0.05, -0.48, 0.])):
        print("逐级结果与不设限展开", cascade(*state), np.dot([KP, KQ, KW], state))
    wind = [accumulation(flag) for flag in (False, True)]
    for t, integral, output, zero in wind:
        print("4C  1 s 积分、输出，反向后到零 / s", integral[len(t)//2], output[len(t)//2], zero)
    return short, pure, runs, wind


def check(short, pure, runs, wind):
    close = np.testing.assert_allclose
    t, x, *_ = pure[0]
    freq = math.sqrt((KP-G)/J)
    close(x[:, 0], initial()[0]*np.cos(freq*t), atol=2e-11)
    assert max(abs(pure[1][1][-1000:, 0])) > initial()[0]
    close(short[1][1][:, 0], initial()[0])
    close(short[2][1][:, 0], initial()[0]+DEG*short[2][0])
    close(short[0][1][:, 0], initial()[0]*np.cosh(math.sqrt(G/(2*J))*short[0][0]))
    for t, x, u, n, areas in runs:
        close(areas.sum(axis=1), W*(x[:, 2]-x[0, 2]), atol=2e-12)
        assert max(abs(u)) < 1.6 and max(abs(n)) < 3000
        close(x[-1, :2], 0, atol=2e-10)
    close(runs[0][3][-1], G*KQ*initial()[0]/(W*(KP-G)*RPM), atol=1e-8)
    close(run(h=0.0005, end=1.)[1][::2], runs[0][1][:1001], atol=2e-10)
    close(runs[-1][3][-1], 0, atol=2e-6)
    close([cascade(*row)[-1] for row in runs[-1][1]], runs[-1][2], atol=1e-14)
    assert abs(cascade(.05, -.48, 0)[-1]-(KP*.05-KQ*.48)) > 0.5
    close(run(period=T, start=-initial())[1], -runs[2][1], atol=1e-12)
    close(run(start=np.zeros(3), end=1.)[1], 0)
    close(initial(rate=3)[1], initial(rate=3)[2])
    for i, (t, integ, out, zero) in enumerate(wind):
        close([integ[len(t)//2], zero], [1.-i*.5, 2.-i*.5])
        assert max(abs(out)) <= .5
    for dt in (0., -1., .003, math.nan):
        try:
            grid(1., dt)
        except ValueError:
            continue
        raise AssertionError("无效时间网格")

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="无图回归")
    group.add_argument("--plot", action="store_true", help="导出本章全部插图")
    args = parser.parse_args()
    data = experiments()
    check(*data)
    print("第四章检查通过")
    if args.check:
        return
    import matplotlib
    if args.plot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from ch04_figures import draw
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
