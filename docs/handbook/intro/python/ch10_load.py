"""第十章。只用 NumPy 完成三项实验，绘图和公开记录按需加载。"""
import argparse
import math
from pathlib import Path

import numpy as np


T = 0.002
DEG, RPM = math.pi / 180, math.pi / 30
G = 59.9354934                        # 演示模型，命令等效尺度
AB, AW = 0.052483054085, 0.000143251770164
J, W = G * AB, G * AW
LAM = math.sqrt(G / J)
A = 0.9624025050933873                # 历史 J1 的命令记忆
BT, BQ = 5.295765615409147, 1.3208554824955686
BW = 0.00014253052374603898 * 1.75
KF, KI, LEAK = 0.85 * G, 4.4e-6, 0.10
STEP, LIMIT = 1.5 * DEG * T, 1.6
LOAD = 0.32
NAMES = ("固定参考", "仅慢参考", "快慢组合")
DATA = Path(__file__).resolve().parent.parent.parent / "public-data" / "timeseries"


def clip(value, limit):
    return max(-limit, min(limit, value))


def mechanical(state, u, d, h=T):
    """恒矩段内可取任意 h。d 只直接作用在车身。"""
    theta, q, omega = state
    center = (u - d) / G
    c = math.cosh(LAM * h)
    s = math.sinh(LAM * h)
    theta1 = center + (theta - center) * c + q * s / LAM
    q1 = (theta - center) * LAM * s + q * c
    return theta1, q1, omega + h * u / W


def alpha(f):
    return -math.expm1(-2 * math.pi * f * T)


def smooth(x, first, second, gain):
    first += gain * (x - first)
    delta = gain * (first - second)
    second += delta
    return first, second, delta


def estimate(measured, filters, gain):
    # 三条同构通道，每条保存两个低通状态。首拍两级都从当前读数起步。
    if not filters:
        filters.extend((x, x) for x in measured)
    changes = []
    for i, x in enumerate(measured):
        first, second, delta = smooth(x, *filters[i], gain)
        filters[i] = (first, second)
        changes.append(delta)
    return filters[0][1] - AB * changes[1] / T - AW * changes[2] / T


def fast_target(R, beta_f, blend):
    return blend * clip(KF * (R - beta_f), 0.60)


def command(p, theta, qf, omega, R, target):
    raw = A*p + BT*(theta - R) + BQ*qf + BW*omega + (1 - A)*target
    return raw, clip(raw, LIMIT)


def learning(quiet_ms, mean, omega, eta, allowed):
    if not allowed:
        return 0, omega, 0.0
    quiet_ms = min(2000, quiet_ms + 2)
    mean += alpha(0.1) * (omega - mean)
    velocity = -KI*mean - LEAK*eta if quiet_ms >= 2000 else 0.0
    return quiet_ms, mean, velocity


def budget(r):
    # 用相对轮速估计两侧预算，0.00835 是保护系数。
    upper = 0.00835 * max(0, 3000*RPM - r) / 0.5
    lower = -0.00835 * max(0, 3000*RPM + r) / 0.5
    return max(-LIMIT, lower), min(LIMIT, upper)


def projected(raw, R, step, beta_f, blend):
    change = fast_target(R + step, beta_f, blend) - fast_target(R, beta_f, blend)
    return raw - BT*step + (1 - A)*change


def guard(raw, r, R, step, beta_f, blend):
    lo, hi = budget(r)
    lo, hi = min(lo, raw), max(hi, raw)
    if blend == 0:
        return min((raw-lo)/BT, max((raw-hi)/BT, step))
    if lo <= projected(raw, R, step, beta_f, blend) <= hi:
        return step
    good, bad = 0.0, 1.0
    for _ in range(16):
        ratio = (good + bad) / 2
        test = projected(raw, R, ratio*step, beta_f, blend)
        if lo <= test <= hi:
            good = ratio
        else:
            bad = ratio
    return step * good


def reference(raw, r, R, beta_s, eta, velocity, beta_f, blend):
    """静止接管，手工零点取零，总参考范围容纳 ±1° 的偏移。"""
    trial = clip(eta + T*velocity, 0.04*DEG)
    goal = beta_s + trial
    if abs(goal) > DEG and goal*velocity > 0:
        trial = eta
    step = clip(clip(beta_s + trial, DEG) - R, STEP)
    accepted = guard(raw, r, R, step, beta_f, blend)
    rollback = (step - accepted)*velocity > 0
    if rollback:
        trial = eta
        step = clip(clip(beta_s + eta, DEG) - R, STEP)
        accepted = guard(raw, r, R, step, beta_f, blend)
    return R + accepted, trial, step, accepted, rollback


def simulate(mode, load=LOAD, rk=False):
    """10A。0 固定，1 仅慢，2 慢加快。每行先记拍初状态，末行只读不推进。"""
    state = (0.0, 0.0, 0.0)
    R = eta = mean = p = qf = prev_q = blend = 0.0
    quiet = 0
    slow_filters, fast_filters = [], []
    b = math.tan(math.pi * 8 * T)
    rows = []
    for k in range(14001):
        theta, q, omega = state
        d = load if 1000 <= k < 7000 else 0.0
        r = omega - q
        qf = ((1-b)*qf + b*(q+prev_q))/(1+b) if k else q
        prev_q = q

        beta_f = 0.0
        if mode == 2:
            beta_f = estimate(state, fast_filters, alpha(2))
            blend = min(1.0, blend + 2*T)
        target = fast_target(R, beta_f, blend)
        raw, u = command(p, theta, qf, omega, R, target)

        beta_s = velocity = step = accepted = 0.0
        R_next, eta_next, rollback = R, eta, False
        if mode:
            beta_s = estimate(state, slow_filters, alpha(0.5))
            allowed = abs(qf) <= 0.3*DEG and abs(theta-R) <= 0.25*DEG and raw == u
            quiet, mean, velocity = learning(quiet, mean, omega, eta, allowed)
            if k > 0:
                R_next, eta_next, step, accepted, rollback = reference(
                    raw, r, R, beta_s, eta, velocity, beta_f, blend)

        rows.append((k*T, d, theta, q, omega, r, qf, R, R_next, beta_s, beta_f,
                     eta, eta_next, target, p, raw, u, quiet, step != accepted,
                     mean, velocity, blend, rollback))
        p, R, eta = u, R_next, eta_next
        if k < 14000:
            state = rk4(state, u, d)[0] if rk else mechanical(state, u, d)
    fields = ("t d theta q om r qf R next beta bf eta bias fast p raw u quiet "
              "guard mean velocity blend rollback")
    return dict(zip(fields.split(), np.array(rows).T))


def rk4(state, u, d, h=T):
    """独立积分三项状态和本段外角冲量，四个斜率都取该段的 u、d。"""
    def rate(y):
        external = G*y[0] + d
        return np.array([y[1], (external-u)/J, u/W, external])

    y = np.array([*state, 0.0])
    k1 = rate(y)
    k2 = rate(y + h*k1/2)
    k3 = rate(y + h*k2/2)
    k4 = rate(y + h*k3)
    y += h*(k1 + 2*k2 + 2*k3 + k4)/6
    return tuple(y[:3]), y[3]


def impulse(theta, q, u, d, h):
    """将解析角度对时间积分。参数可以是一拍的标量，也可以是整列样本。"""
    center = (u-d)/G
    area = h*center + (theta-center)*math.sinh(LAM*h)/LAM
    area += q*2*math.sinh(LAM*h/2)**2/LAM**2
    return G*area + d*h


def exchange(z, rk=False):
    """10B。找挂载后的第一次净矩变号和随后合外矩过零。"""
    u, d, t = z["u"], z["d"], z["t"]
    external = G*z["theta"] + d
    i = 1 + np.flatnonzero((u[:-1] > 0) & (u[1:] < 0) & (d[1:] > 0))[0]
    j = i + np.flatnonzero((external[i:-1] > 0) & (external[i+1:] <= 0)
                           & (d[i+1:] > 0))[0]

    def state(k):
        return z["theta"][k], z["q"][k], z["om"][k]

    left, right = 0.0, T
    for _ in range(45):
        mid = (left + right)/2
        if rk:
            point, _ = rk4(state(j), u[j], d[j], mid)
        else:
            point = mechanical(state(j), u[j], d[j], mid)
        if G*point[0] + d[j] > 0:
            left = mid
        else:
            right = mid
    h = (left + right)/2
    if rk:
        end, area = rk4(state(j), u[j], d[j], h)
        for k in range(i, j):
            area += rk4(state(k), u[k], d[k])[1]
    else:
        end = mechanical(state(j), u[j], d[j], h)
        areas = impulse(z["theta"], z["q"], u, d, T)
        area = sum(areas[i:j]) + impulse(*state(j)[:2], u[j], d[j], h)
    body = J * (end[1] - z["q"][i])
    wheel = W * (end[2] - z["om"][i])
    np.testing.assert_allclose(body + wheel, area, atol=2e-12, rtol=0)
    if not (wheel < 0 < area < body):
        raise AssertionError("角动量交换方向错误")
    return t[i], t[j] + h, body, wheel, area


def estimator_demo(z):
    """同一运动重放。只将编码器相对轮速延后 7 拍，陀螺仍用当前值。"""
    theta, q, om, u = z["theta"], z["q"], z["om"], z["u"]
    dq = (G*theta + z["d"] - u)/J
    dom = u/W
    sync = theta - AB*dq - AW*dom
    delay = 7
    old = np.maximum(np.arange(len(q)) - delay, 0)
    shifted = theta - AB*dq - AW*(dq + (dom-dq)[old])
    np.testing.assert_allclose(sync, -z["d"]/G, atol=1e-15, rtol=0)
    dr = dom - dq
    np.testing.assert_allclose(shifted - sync, AW*(dr - dr[old]), atol=1e-15, rtol=0)
    print(f"10B 同步误差 {max(abs(sync+z['d']/G))/DEG:.3e}°，"
          f"错时最大附加误差 {max(abs(shifted-sync))/DEG:.7f}°")
    curves = []
    for f, key in [(0.5, "beta"), (2.0, "bf")]:
        filters = []
        shifted_om = q + z["r"][old]
        values = [estimate(row, filters, alpha(f)) for row in zip(theta, q, shifted_om)]
        delta = (np.array(values) - z[key])/DEG
        curves.append(delta)
        print(f"  {f:g} Hz，低频群延迟 {2000*T*(1-alpha(f))/alpha(f):.3f} ms，"
              f"滤后最大附加误差 {max(abs(delta)):.7f}°")
    if not 0 < max(abs(curves[0])) < max(abs(curves[1])) < max(abs(shifted-sync))/DEG:
        raise AssertionError("检查本次重放的轮速时刻及两级低通")
    return curves


def guard_case():
    """10C。构造上界内侧的一个请求，再作反射和越界检查。"""
    r, bf, bs = 2700*RPM, -0.5*DEG, -0.3*DEG
    upper = budget(r)[1]
    raw = upper - 0.00009
    f0 = fast_target(0, bf, 1)
    p = (raw - BW*r - (1-A)*f0)/A
    np.testing.assert_allclose(command(p, 0, 0, r, 0, f0)[0], raw)
    new, eta, step, part, back = reference(raw, r, 0, bs, 0, -KI*r, bf, 1)
    full = projected(raw, 0, step, bf, 1)
    final = projected(raw, 0, part, bf, 1)
    if not (back and eta == 0 and new == part and final <= upper < full):
        raise AssertionError("保护和回滚不一致")
    slope = BT - (1-A)*KF
    np.testing.assert_allclose(part, -(upper-raw)/slope, rtol=0, atol=STEP/65536)
    for sign in (1, -1):
        mirrored = reference(sign*raw, sign*r, 0, sign*bs, 0, -sign*KI*r, sign*bf, 1)
        np.testing.assert_allclose(mirrored[:4], [sign*part, 0, sign*step, sign*part])
        np.testing.assert_equal(mirrored[4], True)
        for blend in (0, 1):
            over = sign*(upper+0.10)
            if guard(over, sign*r, 0, -sign*STEP, sign*bf, blend) != 0:
                raise AssertionError("已越界时仍向外推进")
            np.testing.assert_equal(guard(over, sign*r, 0, sign*STEP, sign*bf, blend), sign*STEP)
    for goal, expected in ((-1.1*DEG, 0), (bs, -T*KI*r)):
        out = reference(0, r, 0, goal, 0, -KI*r, bf, 1)
        np.testing.assert_allclose(out[:2], [-STEP, expected], atol=1e-15)
        np.testing.assert_equal(out[4], False)
    direct = -BT*0.1*DEG
    added = (1-A)*fast_target(.1*DEG, 0, 1)
    print(f"参考 +0.1°：直接 {direct*1000:.6f}，快项 {added*1000:.6f}，"
          f"合计 {(direct+added)*1000:.6f} mN·m")
    print(f"10C  p={p:.10f}，F={f0:.10f}，上界 {upper:.10f}，原值 {raw:.10f}，"
          f"整步 {full:.10f}，接受后 {final:.10f} N·m")
    print(f"  提议 {step/DEG:.8f}°，接受 {part/DEG:.10f}°，回滚 {back}")
    return raw, full, final, upper, step, part


def records(folder):
    """只读两份公开片段。查找事件全部采用整数拍，窗口左闭右开。"""
    j1 = np.genfromtxt(folder/"J1.csv.gz", delimiter=",", names=True)
    rf = np.genfromtxt(folder/"RF2.csv.gz", delimiter=",", names=True,
                       usecols=("k", "n_rpm", "ref_deg", "u_nm"))
    k = rf["k"].astype(int)
    if not np.all(np.diff(k) > 0):
        raise ValueError("RF2 拍号须严格递增")
    onsets = []
    for a, b in [(80, 95), (138, 150)]:
        found = (k >= 500*a) & (k < 500*b) & (abs(rf["u_nm"]) > 0.12)
        start = np.flatnonzero(found)[0]
        onsets.append(k[start])
        ticks = k - k[start]
        window = rf[(ticks >= -1000) & (ticks < 4000)]
        peak = window[np.nanargmax(abs(window["n_rpm"]))]
        print(f"RF2 起点 {k[start]/500:.3f} s，轮速 {rf['n_rpm'][start]:.3f} rpm，"
              f"首次幅值峰 {peak['n_rpm']:.3f} rpm @ {peak['k']/500:.3f} s")
        for left, right in [(-12, -2), (15, 25), (35, 45)]:
            block = rf[(ticks >= left*500) & (ticks < right*500)]
            means = []
            for field in ("n_rpm", "ref_deg"):
                visible = block[field][np.isfinite(block[field])]
                means.append(visible.mean())
                print(f"  [{left},{right}) {field} {len(visible)} 点，均值 {means[-1]:.8f}")
            if left == 15:
                agreement = [16.31272, -.880512] if a == 80 else [-16.08710, -.341089]
                np.testing.assert_allclose(means, agreement, atol=1e-5)
        expected = [83.064, 15.1, 642.4, 84.338] if a == 80 else [143.026, 23.4, -604.1, 143.972]
        np.testing.assert_allclose([k[start]/500, rf["n_rpm"][start], peak["n_rpm"],
                                    peak["k"]/500], expected, atol=5e-5, rtol=0)
    for a, b, count in [(75, 80, 50), (130, 140, 98)]:
        block = j1[(j1["t_s"] >= a) & (j1["t_s"] < b)]
        np.testing.assert_equal(len(block), count)
        print(f"J1 [{a},{b}) s，{len(block)} 点，参考 {block['ref_deg'].mean():.7f}°，"
              f"轮速 {block['n_rpm'].mean():.6f} rpm，快目标 {block['fast_nm'].mean():.8f} N·m")
        np.testing.assert_allclose(block["n_rpm"].mean(), -23.4 if a == 75 else 24.8, atol=.05)
        np.testing.assert_allclose(block["ref_deg"].mean(), -.162 if a == 75 else -.631, atol=.0005)
    return j1, rf, onsets


def checks(runs, event):
    close = np.testing.assert_allclose
    for mode, z in enumerate(runs):
        alt = simulate(mode, rk=True)
        mirror = simulate(mode, load=-LOAD)
        for name in ("theta", "q", "om", "r", "R", "next", "u", "eta", "fast", "qf"):
            close(alt[name], z[name], atol=1e-8, rtol=0)
            close(mirror[name], -z[name], atol=2e-13, rtol=0)
        close(z["p"][1:], z["u"][:-1], rtol=0, atol=0)
        close(z["R"][1:], z["next"][:-1], rtol=0, atol=0)
        close(z["bias"][:-1], z["eta"][1:], rtol=0, atol=0)
        close(np.diff(z["om"])*W, z["u"][:-1]*T, atol=1e-15)
        area = impulse(z["theta"], z["q"], z["u"], z["d"], T)
        error = np.diff(J*z["q"] + W*z["om"]) - area[:-1]
        close(error, 0, atol=2e-15)
        # 两种积分用同一拍初状态，单独检查每段外角冲量。
        samples = zip(z["theta"], z["q"], z["om"], z["u"][:-1], z["d"])
        numeric = np.array([rk4((th, q, om), u, d)[1] for th, q, om, u, d in samples])
        close(numeric, area[:-1], atol=2e-13, rtol=0)
        print(f"{NAMES[mode]} 逐段解析与 RK4 外角冲量最大差 "
              f"{max(abs(numeric - area[:-1])):.3e} N·m·s")
        print(f"{NAMES[mode]} 逐拍外角冲量最大差 {max(abs(error)):.3e} N·m·s，"
              f"RK4 最大差 θ {max(abs(alt['theta']-z['theta'])):.3e} rad，"
              f"n {max(abs(alt['r']-z['r']))/RPM:.3e} rpm，"
              f"u {max(abs(alt['u']-z['u'])):.3e} N·m")
        close(max(z["r"][1000:7000])/RPM, [1082.4, 392.0, 318.4][mode], atol=.05)
        close(max(abs(z["u"][1000:7000])), [.638, .696, .706][mode], atol=.0005)
        if mode:
            close(min(z["r"][7000:])/RPM, [-410.8, -330.1][mode-1], atol=.05)
    twin = exchange(alt, rk=True)
    print("10B RK4 与解析事件和三项增量的绝对差（s、N·m·s）",
          abs(np.array(twin) - event))
    close(twin, event, atol=1e-9, rtol=0)
    close(event[:2], [3.024, 3.10261], atol=.000005, rtol=0)
    np.testing.assert_equal(learning(2000, 3, 5, .01, False), (0, 5, 0))
    np.testing.assert_equal(learning(1996, 0, 0, .0001, True)[2], 0)
    close(learning(1998, 0, 0, .0001, True)[2], -.0001*LEAK)
    close(learning(2000, 30, 30, 0, True)[2], -KI*30)
    close(fast_target(DEG, 0, .5), .30)
    close(command(0, 0, 0, 0, 0, .6)[0], (1-A)*.6)
    close(command(0, DEG, 0, 0, 0, 0)[0], BT*DEG)
    close(command(1, .5, 0, 0, 0, 0)[1], LIMIT)
    close(estimate((.01, .1, 1), [], alpha(2)), .01)
    close(z["blend"][[0, 249]], [.004, 1])
    np.testing.assert_equal(z["quiet"][1100], 0)
    if z["next"][1100] == z["R"][1100] or not np.any(z["velocity"][1101:7000]):
        raise AssertionError("参考推进或恢复学习异常")
    print("10A、10B、10C 检查通过。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="无界面核验，包括 RK4 和反向偏载")
    parser.add_argument("--record", action="store_true", help="核验公开 J1、RF2 序列")
    parser.add_argument("--plot", action="store_true", help="写入上一级 figures 目录")
    args = parser.parse_args()
    show = not (args.check or args.record or args.plot)
    logs = records(DATA) if args.record or args.plot or show else None
    if args.record and not (args.plot or args.check):
        return
    print(f"10A 强制直立 {W*3000*RPM/LOAD:.8f} s，线性平衡角 {-LOAD/G/DEG:.8f}°，"
          f"正弦模型 {-math.asin(LOAD/G)/DEG:.8f}°，固定参考稳态 {BT*LOAD/G/BW/RPM:.5f} rpm")
    runs = [simulate(mode) for mode in range(3)]
    for name, z in zip(NAMES, runs):
        n = z["r"]/RPM
        print(name, "削顶", np.count_nonzero(z["raw"] != z["u"]), "投影", int(sum(z["guard"])))
        for window in (slice(1000, 7000), slice(7000, None)):
            peak = window.start + np.argmax(abs(n[window]))
            print(f"  幅值峰处 {n[peak]:.6f} rpm @ {peak*T:.3f} s，末值 {n[window][-1]:.6f}，"
                  f"命令峰幅 {max(abs(z['u'][window])):.7f} N·m")
    event = exchange(runs[2])
    print(f"10B {event[0]:.6f} 至 {event[1]:.10f} s，间隔 {(event[1]-event[0])*1000:.6f} ms")
    print("车身、飞轮、总增量（mN·m·s）", np.array(event[2:])*1000)
    curves = estimator_demo(runs[2])
    case = guard_case()
    if args.check:
        checks(runs, event)
    if show or args.plot:
        import ch10_figures
        folder = Path(__file__).resolve().parents[1]/"figures" if args.plot else None
        ch10_figures.draw(runs, event, curves, case, logs, folder)


if __name__ == "__main__":
    main()
