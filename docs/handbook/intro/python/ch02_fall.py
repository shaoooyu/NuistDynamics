"""第二章。角度用 rad，角速度用 rad/s，时间用 s。"""
import argparse
import math
from pathlib import Path

import numpy as np


G = 59.9354934
J = G * 0.052483054085
A = G / J
LAM = math.sqrt(A)
DEG = math.pi / 180
THETA0 = 0.5 * DEG
SPEEDS = (0, 3, -3, -1)  # 展示用 °/s


def euler(theta, q, dt):
    theta1 = theta + dt * q
    q1 = q + dt * A * theta
    return theta1, q1


def grid(end, dt):
    """教学算例统一比较整步终点，不能整除时不擅自改变观察时间。"""
    if not math.isfinite(end) or not math.isfinite(dt) or end < 0 or dt <= 0:
        raise ValueError("终点须非负，步长须为正，两者都必须有限")
    n = round(end / dt)
    if not math.isclose(n * dt, end, rel_tol=1e-12):
        raise ValueError("请让观察时间包含整数个步长")
    return np.linspace(0, end, n + 1)


def acceleration(theta, sine):
    return A * (math.sin(theta) if sine else theta)


def rk4(theta, q, dt, sine=False):
    """独立复算用。四个位置的斜率依次取自起点、两次试算的中点、试算的终点。"""
    v1, a1 = q, acceleration(theta, sine)
    v2 = q + dt * a1 / 2
    a2 = acceleration(theta + dt * v1 / 2, sine)
    v3 = q + dt * a2 / 2
    a3 = acceleration(theta + dt * v2 / 2, sine)
    v4 = q + dt * a3
    a4 = acceleration(theta + dt * v3, sine)
    theta1 = theta + dt * (v1 + 2*v2 + 2*v3 + v4) / 6
    q1 = q + dt * (a1 + 2*a2 + 2*a3 + a4) / 6
    return theta1, q1


def integrate(theta0, q0, end, dt, method="euler"):
    t = grid(end, dt)
    theta = np.zeros(len(t))
    q = np.zeros(len(t))
    theta[0], q[0] = theta0, q0
    if method not in ("euler", "rk4", "sine"):
        raise ValueError("可选方法为 euler、rk4 或 sine")
    for k in range(len(t) - 1):
        if method == "euler":
            theta[k+1], q[k+1] = euler(theta[k], q[k], dt)
        else:
            theta[k+1], q[k+1] = rk4(theta[k], q[k], dt, method == "sine")
    return t, theta, q


def coefficients(theta0, q0):
    return (theta0 + q0/LAM)/2, (theta0 - q0/LAM)/2


def exact(theta0, q0, t):
    """一次可以传入一个时刻，也可以传入一列时刻。"""
    plus, minus = coefficients(theta0, q0)
    growing = plus * np.exp(LAM*t)
    fading = minus * np.exp(-LAM*t)
    return growing + fading, LAM*(growing - fading)


def event(theta0, q0, end):
    """找 (0, end] 内第一次转向或过零。正负镜像的事件时间相同。"""
    if not math.isfinite(end) or end < 0:
        raise ValueError("终点须非负且有限")
    plus, minus = coefficients(theta0, q0)
    if plus == 0 or minus == 0:
        return None
    ratio = minus / plus
    time = math.log(abs(ratio)) / (2*LAM)
    if 0 < time <= end:
        return ("转向" if ratio > 0 else "过零"), time
    return None


def clocks():
    return math.log(2)/LAM, math.log(2 + math.sqrt(3))/LAM


def experiment_a():
    print(f"2A  G/J={A:.10f} s⁻²，λ={LAM:.10f} s⁻¹，分界 {-LAM*THETA0/DEG:.9f}°/s")
    for speed in SPEEDS:
        q0 = speed * DEG
        plus, minus = coefficients(THETA0, q0)
        theta, q = exact(THETA0, q0, .4)
        print(f"初速 {speed:+d}°/s，C+ {plus/DEG:+.8f}°，C- {minus/DEG:+.8f}°，"
              f"400 ms 时 θ {theta/DEG:+.9f}°，q {q/DEG:+.9f}°/s")
        found = event(THETA0, q0, .4)
        if found:
            name, time = found
            theta, q = exact(THETA0, q0, time)
            print(f"  {name} {time*1000:.8f} ms，θ {theta/DEG:+.9f}°，q {q/DEG:+.9f}°/s")
    tx, tt = clocks()
    print(f"ξ 翻倍 {1000*tx:.9f} ms，静止释放 θ 翻倍 {1000*tt:.9f} ms")


def experiment_b():
    target = exact(THETA0, 0, .30)[0]/DEG
    print(f"2B  0.30 s 解析值 {target:.10f}°")
    previous = None
    errors = []
    for ms in (4, 2, 1, .5):
        t, theta, q = integrate(THETA0, 0, .30, ms/1000)
        result = theta[-1]/DEG
        error = abs(result-target)
        ratio = "无" if previous is None else f"{previous/error:.7f}"
        print(f"{ms:g} ms，{len(t)-1} 步，{t[-1]:.3f} s，θ {result:.10f}°，"
              f"绝对误差 {error:.10f}°，误差比 {ratio}")
        previous = error
        errors.append(error)
    linear = integrate(5*DEG, 0, .4, .0005, "rk4")
    nonlinear = integrate(5*DEG, 0, .4, .0005, "sine")
    for k in (200, 400, 600, 800):
        t = linear[0][k]
        prediction = exact(5*DEG, 0, t)[0]/DEG
        value = nonlinear[1][k]/DEG
        print(f"{t:.2f} s，线性解析 {prediction:.10f}°，线性 RK4 {linear[1][k]/DEG:.10f}°，"
              f"正弦 RK4 {value:.10f}°，模型角差 {prediction-value:.10f}°")
    return np.array(errors), linear, nonlinear


def check(errors, linear, nonlinear):
    close = np.testing.assert_allclose
    close(180*DEG, math.pi)
    close(A, 1/.052483054085)
    for end, dt in [(-1, .1), (1, 0), (1, -.1), (.1, .03),
                    (math.inf, .1), (.2, math.nan)]:
        with np.testing.assert_raises(ValueError):
            grid(end, dt)
    close(grid(0, .1), [0])
    for method in ("euler", "rk4", "sine"):
        close(integrate(0, 0, .4, .002, method)[1:], 0, atol=0)
        positive = integrate(THETA0, DEG, .4, .002, method)
        negative = integrate(-THETA0, -DEG, .4, .002, method)
        close(positive[1:], -np.array(negative[1:]), atol=1e-15)
    critical = -LAM*THETA0
    times = grid(.4, .0005)
    close(exact(THETA0, critical, times)[0], THETA0*np.exp(-LAM*times), atol=1e-15)
    np.testing.assert_equal(event(THETA0, critical, .4), None)
    tx, tt = clocks()
    th, q = exact(THETA0, 0, tx)
    close(th + q/LAM, 2*THETA0, atol=1e-15, rtol=0)
    close(th, 1.25*THETA0)
    close(exact(THETA0, 0, tt)[0], 2*THETA0, atol=1e-15, rtol=0)
    for speed in SPEEDS:
        q0 = speed*DEG
        t, theta, q = integrate(THETA0, q0, .4, .0005, "rk4")
        x, v = exact(THETA0, q0, t)
        close([x[0], v[0]], [THETA0, q0], atol=1e-15)
        close([theta, q], [x, v], atol=2e-12, rtol=0)
        # 用中心差分对解析结果求导，避开两个端点。
        close((x[2:]-x[:-2])/.001, v[1:-1], rtol=1e-6, atol=1e-12)
        close((v[2:]-v[:-2])/.001, A*x[1:-1], rtol=1e-6, atol=1e-12)
        print(f"  初速 {speed:+d}，RK4 最大角差 {max(abs(theta-x))/DEG:.3e}°")
        found = event(THETA0, q0, .4)
        if speed >= 0:
            np.testing.assert_equal(found, None)
            continue
        name, time = found
        np.testing.assert_equal(name, "转向" if speed == -1 else "过零")
        np.testing.assert_equal(event(-THETA0, -q0, .4), found)
        np.testing.assert_equal(event(THETA0, q0, time/2), None)
        np.testing.assert_equal(event(THETA0, q0, time), found)
        index = 1 if name == "转向" else 0
        values = (q if index else theta)
        k = np.flatnonzero(values[1:]*values[:-1] <= 0)[0]
        # 不取最近一拍。在 RK4 跨越零点的那一步内重新积分并对半缩小区间。
        lo, hi = 0., t[k+1]-t[k]
        for _ in range(45):
            mid = (lo+hi)/2
            point = rk4(theta[k], q[k], mid)
            if point[index]*values[k] > 0:
                lo = mid
            else:
                hi = mid
        close(t[k]+mid, time, rtol=0, atol=2e-12)
        close(point, exact(THETA0, q0, time), rtol=0, atol=2e-12)
        print(f"  {name}时刻差 {abs(t[k]+mid-time):.3e} s")
    for ms, count, error in zip((4, 2, 1, .5), (75, 150, 300, 600), errors):
        dt = ms/1000
        t = grid(.30, dt)
        np.testing.assert_equal([len(t)-1, t[-1]], [count, .30])
        close(np.diff(t), dt, atol=1e-15)
        # 离散的两个分量逐步乘以 1 ± λdt，独立复核欧拉循环。
        end = THETA0*((1+LAM*dt)**count + (1-LAM*dt)**count)/2
        close(error, abs(end - THETA0*math.cosh(.3*LAM))/DEG, atol=1e-12, rtol=0)
    close(errors[:-1]/errors[1:], 2, atol=.03, rtol=0)
    fine = integrate(5*DEG, 0, .4, .00025, "sine")
    close(fine[1][::2], nonlinear[1], rtol=0, atol=2e-12)
    close(fine[2][::2], nonlinear[2], rtol=0, atol=2e-12)
    close(linear[1:], exact(5*DEG, 0, linear[0]), rtol=0, atol=3e-12)
    print(f"正弦 RK4 减半步长最大角差 {max(abs(fine[1][::2]-nonlinear[1]))/DEG:.3e}°")
    print("2A、2B 检查通过。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="无界面复算与自检")
    parser.add_argument("--plot", action="store_true", help="导出第二章正式插图")
    args = parser.parse_args()
    experiment_a()
    results = experiment_b()
    if args.check:
        check(*results)
    if args.plot or not args.check:
        if args.plot:
            import matplotlib
            matplotlib.use("Agg")
        import ch02_figures
        folder = Path(__file__).resolve().parents[1]/"figures" if args.plot else None
        ch02_figures.draw(*results, folder)


if __name__ == "__main__":
    main()
