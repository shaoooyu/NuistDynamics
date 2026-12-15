"""第三章的三个实验。直接运行看图，--check 只复算，--plot 导出书中插图。"""
import argparse
import math
from pathlib import Path

import numpy as np


# 演示模型：所有力矩、惯量、角动量、功和能量均取命令等效尺度。
G = 59.9354934
J = G * 0.052483054085
W = G * 0.000143251770164
DEG = math.pi / 180       # 每度对应的弧度
RPM = math.pi / 30        # 每 rpm 对应的 rad/s
LAM = math.sqrt(G / J)
U = 1.6
LIMIT = 3000.0
DT = 0.002                # 输出网格间距，也是中点法的最大步长，单位 s


def initial(n0=0.0):
    theta = 1.0 * DEG
    q = 0.0
    omega = q + n0 * RPM
    return theta, q, omega


def rpm(q, omega):
    return (omega - q) / RPM


def midpoint(state, h, u, d=0.0, g=G):
    """预测半步，再用中点处的斜率走完整步。g 表示重力矩系数。"""
    theta, q, omega = state
    alpha = (g * theta + d - u) / J
    q_mid = q + 0.5 * h * alpha
    theta_mid = theta + 0.5 * h * q
    theta_new = theta + h * q_mid
    q_new = q + h * (g * theta_mid + d - u) / J
    omega_new = omega + h * u / W
    return theta_new, q_new, omega_new


def exact_step(state, h, u, d=0.0, g=G):
    """恒矩段解析解。两个指数分别推进增长分量和衰减分量。"""
    theta, q, omega = state
    if g == 0:
        return midpoint(state, h, u, d, g)   # 恒加速度时中点法精确
    lam = math.sqrt(g / J)
    center = (u - d) / g
    up = (theta - center + q / lam) * math.exp(lam * h)
    down = (theta - center - q / lam) * math.exp(-lam * h)
    return center + (up + down) / 2, lam * (up - down) / 2, omega + h * u / W


def pulse(u, off, end, dt=DT, numerical=False, g=G):
    """从零轮速起步。把撤矩时刻插入时间表，任何一步都不跨过开关。"""
    if not math.isfinite(off) or off < 0:
        raise ValueError("撤矩时间必须是非负有限数")
    if not (math.isfinite(end) and end > 0 and math.isfinite(dt) and dt > 0):
        raise ValueError("终点和步长必须是正有限数")
    grid = np.arange(0.0, end, dt)
    edges = [off, end] if 0 < off < end else [end]
    times = np.unique(np.append(grid[grid < end], edges))
    state = initial()
    rows = [state]
    for left, right in zip(times[:-1], times[1:]):
        torque = u if left < off else 0.0
        h = right - left
        if numerical:
            state = midpoint(state, h, torque, g=g)
        elif left < off:
            state = exact_step(initial(), right, u, g=g)
        else:
            release = exact_step(initial(), off, u, g=g)
            state = exact_step(release, right - off, 0.0, g=g)
        rows.append(state)
    theta, q, omega = np.array(rows).T
    return times, theta, q, omega


def release_time():
    theta, q, omega = initial()
    xi0 = theta + q / LAM
    return -math.log1p(-G * xi0 / U) / LAM


def limit_time():
    """3B 的 n(t) 严格递增。先找跨界区间，再在段内二分。"""
    start = initial(2700.0)
    # 忽略车身回转得到的估时略长，恰可作本题的上界。
    lo = 0.0
    hi = (LIMIT - 2700.0) * RPM * W / U
    for _ in range(50):
        mid = (lo + hi) / 2
        theta, q, omega = exact_step(start, mid, U)
        if rpm(q, omega) < LIMIT:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def high_speed(t0, t1):
    """3B 分别生成约束内和假想延拓两段，端点取连续时刻。"""
    times = np.linspace(t0, t1, 201)
    rows = [exact_step(initial(2700.0), t, U) for t in times]
    theta, q, omega = np.array(rows).T
    return times, rpm(q, omega), (theta + q / LAM) / DEG


def report():
    print("命令等效演示模型，时间用 ms，角度用度，角动量用 N·m·s")
    print(f"G={G}, J={J:.14f}, W={W:.15f}, lambda={LAM:.9f}")
    print("3A  150 ms 撤矩瞬间（解析值）")
    print("u/Nm   alpha0/deg/s²  theta/deg  q/deg/s   Omega/rad/s   n/rpm"
          "     Jq         WΩ         H")
    for u in (0.0, 1.0, U):
        theta, q, omega = exact_step(initial(), 0.15, u)
        a0 = (G * DEG - u) / J
        print(f"{u:4.1f} {a0/DEG:13.6f} {theta/DEG:10.6f} {q/DEG:10.6f}"
              f" {omega:12.6f} {rpm(q, omega):11.6f} {J*q:10.6f}"
              f" {W*omega:10.6f} {J*q+W*omega:10.6f}")
    print("3A  中点法前两步及 150 ms（1.6 N·m）")
    t, theta, q, omega = pulse(U, 0.15, 0.4, numerical=True)
    for i in (1, 2, 75):
        print(f"{t[i]*1000:6.1f} ms  {theta[i]/DEG:.8f}°  {q[i]/DEG:.8f}°/s"
              f"  {omega[i]:.8f} rad/s  {rpm(q[i], omega[i]):.8f} rpm")
    _, q0, om0 = exact_step(initial(), 0.15, U, g=0)
    print(f"3A  无外矩  Jq={J*q0:.6f}  WΩ={W*om0:.6f}  H={J*q0+W*om0:.6f}")
    hit = limit_time()
    star = release_time()
    theta, q, omega = exact_step(initial(2700.0), hit, U)
    print(f"3B  触限 {hit*1000:.8f} ms  n={rpm(q, omega):.6f} rpm"
          f"  ξ={(theta+q/LAM)/DEG:.7f}°")
    _, q, omega = exact_step(initial(2700.0), star, U)
    print(f"    假想延拓至 ξ=0  {star*1000:.8f} ms  n={rpm(q, omega):.6f} rpm")
    print("3C  初速重新置零。撤矩 t/ms、θ/deg、q/deg/s、n/rpm、ξ/deg、900 ms 倾角/deg")
    for off in (star - 0.010, star, star + 0.010):
        state = exact_step(initial(), off, U)
        theta, q, omega = state
        final = exact_step(state, 0.9 - off, 0.0)
        print(f"{off*1000:10.6f} {theta/DEG:10.6f} {q/DEG:10.6f}"
              f" {rpm(q, omega):12.6f} {(theta+q/LAM)/DEG:+12.8f} {final[0]/DEG:11.6f}")


def check():
    close = np.testing.assert_allclose
    close(rpm(1.0, 1.0 + 60 * RPM), 60.0)
    close(G * DEG, 1.04607170)
    close((G * DEG - U) / J / DEG, -10.08957802)
    close([(G * DEG - 1) / J / DEG, 1 / W], [0.839177, 116.470494], atol=5e-7)

    for off in (0.0, 0.10, 0.15, 0.0335, 0.04):
        for numerical in (False, True):
            t, th, q, om = pulse(U, off, 0.10, numerical=numerical)
            if t[0] != 0 or t[-1] != 0.10 or not np.all(np.diff(t) > 0):
                raise AssertionError("时间表越界或有重复点")
            if off <= 0.10 and off not in t:
                raise AssertionError("漏掉撤矩时刻")
            close(om, U * np.minimum(t, off) / W, atol=1e-13)
            stop = min(off, 0.10)
            release = exact_step(initial(), stop, U)
            ref = exact_step(release, 0.10 - stop, 0)
            close([th[-1], q[-1], om[-1]], ref, rtol=0,
                  atol=1e-6 if numerical else 1e-13)
    for index in range(3):
        for bad in (-1, math.inf, math.nan, 0):
            if index == 0 and bad == 0:
                continue
            args = [0.15, 0.10, DT]
            args[index] = bad
            with np.testing.assert_raises(ValueError):
                pulse(U, *args)

    # 无外矩和有外矩两组。积分检验使用各恒矩段内独立采样的辛普森公式。
    for g, d in [(0, 0), (G, 0.12)]:
        start = (DEG, -0.03, 5.0)
        t = np.linspace(0, 0.15, 301)
        rows = [exact_step(start, s, U, d, g) for s in t]
        theta, q, omega = np.array(rows).T
        H = J * q + W * omega
        # 线性重力矩的势能，略去常数 G。
        E = (J * q**2 + W * omega**2 - g * theta**2) / 2
        for rate, value in [(g * theta + d, H), (d * q + U * (omega - q), E)]:
            area = (t[2] - t[0]) * (rate[:-2:2] + 4*rate[1::2] + rate[2::2]) / 6
            close(np.diff(value[::2]), area, rtol=0, atol=2e-13)
        mirror = exact_step(tuple(-v for v in start), t[-1], -U, -d, g)
        close(mirror, -np.array(rows[-1]), atol=1e-14)
        if g == 0:
            close(H, H[0], atol=1e-14)

    # 锁止件须提供约束矩。自由轴 u=0，轴心随车动，轮的绝对角速度不变。
    locked_alpha = G * DEG / (J + W)
    constraint = W * locked_alpha
    close((G * DEG - constraint) / J, constraint / W)
    free = exact_step(initial(), 0.15, 0.0)
    close(free[2], 0.0)
    if not (free[1] > 0 and G * DEG / J > locked_alpha > 0):
        raise AssertionError("锁止与自由轴检查失败")

    # 不提前取整。用 2、1、0.5 ms 检查三种非整步撤矩，另查实验 3A。
    star = release_time()
    hit = limit_time()
    close([hit, star], [0.168409209568, 0.243003093142], rtol=0, atol=1e-11)
    t, n, xi = high_speed(0, hit)
    close(n[-1], LIMIT)
    if not (np.all(np.diff(n) > 0) and xi[-1] > 0 and hit < star):
        raise AssertionError("触限顺序错误")
    for shift, sign in [(-0.01, 1), (0, 0), (0.01, -1)]:
        off = star + shift
        theta, q, omega = exact_step(initial(), off, U)
        xi = theta + q / LAM
        if sign == 0:
            close(xi, 0, atol=1e-14)
        elif sign * xi <= 0:
            raise AssertionError("撤矩时增长分量符号错误")
    for u, off in [(0, 0.15), (1, 0.15), (U, 0.15),
                   (U, star-0.01), (U, star), (U, star+0.01)]:
        errors = []
        end = 0.4 if off == 0.15 else 0.9
        for dt in (DT, DT/2, DT/4):
            times, th, q, om = pulse(u, off, end, dt, numerical=True)
            _, ref, q_ref, om_ref = pulse(u, off, end, dt)
            close(om, om_ref, atol=2e-12)
            close(q, q_ref, atol=5e-5)
            errors.append(max(abs(th - ref)) / DEG)
        print(f"u={u:.1f}，撤矩 {off*1000:.6f} ms，最大倾角误差（度）",
              " ".join(f"{e:.3e}" for e in errors))
        close(np.array(errors[:-1]) / errors[1:], 4, rtol=0.04)
    print("第三章全部检查通过。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="复算并检查，无需图形界面")
    mode.add_argument("--plot", action="store_true", help="导出 PNG 到本章 figures 目录")
    args = parser.parse_args()
    report()
    if args.check:
        check()
        return
    import sys
    import ch03_figures
    folder = Path(__file__).resolve().parents[1] / "figures" if args.plot else None
    ch03_figures.draw(sys.modules[__name__], folder)


if __name__ == "__main__":
    main()
