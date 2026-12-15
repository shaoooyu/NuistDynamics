"""第六章。默认打印实验并显示插图，--check 复算，--scipy 互核，--plot 导图。"""
import argparse
import math
from pathlib import Path

import numpy as np


def scalar(N, terminal):
    """6A。先从终点往回算，再从 x[0] = 1 往前走。"""
    P = np.zeros(N + 1)
    K = np.zeros(N)
    P[N] = terminal
    for k in range(N - 1, -1, -1):
        p = P[k + 1]
        K[k] = p / (1 + p)
        P[k] = 1 + p - p**2 / (1 + p)

    x = np.zeros(N + 1)
    u = np.zeros(N)
    x[0] = 1.0
    total = 0.0
    for k in range(N):
        u[k] = -K[k] * x[k]
        total += x[k]**2 + u[k]**2
        x[k + 1] = x[k] + u[k]
    total += terminal * x[N]**2
    return P, K, x, u, total


def experiment_a():
    print("6A  标量系统，按时间先后列出 P、K、状态和动作")
    for N in (1, 2):
        for s in (0, 1):
            P, K, x, u, total = scalar(N, s)
            # 直接对整个动作序列求导，解驻点方程，独立于倒推。
            if N == 1:
                direct = [-s / (1 + s)]
            else:
                H = np.array([[2+s, s], [s, 1+s]])
                direct = np.linalg.solve(H, [-1-s, -s])
            print(f"N={N}  终端权={s}  P={P}  K={K}  x={x}  u={u}  代价={total:g}")
            np.testing.assert_allclose(u, direct, atol=1e-15)
            np.testing.assert_allclose(total, P[0] * x[0]**2, rtol=1e-14)


# 6B。旧辨识中心，三项均为命令等效量。
G = 56.64955150053123
J = 3.8913540414534977
W = 0.008528706672533849
T = 0.002
DEG = math.pi / 180
RPM = math.pi / 30
SCALE = np.array([0.5 * DEG, 8 * DEG, 1200 * RPM])
Q = np.diag(1 / SCALE**2)
X0 = np.array([0.5 * DEG, 0.0, 0.0])
LIMIT = 1.6
STEPS = 5000
WEIGHTS = (0.5, 1.0, 2.0)


def discrete():
    lam = math.sqrt(G / J)
    c = math.cosh(lam * T)
    s = math.sinh(lam * T)
    cm1 = 2 * math.sinh(lam * T / 2)**2
    A = np.array([[c, s / lam, 0], [lam * s, c, 0], [0, 0, 1]])
    B = np.array([[-cm1 / G], [-lam * s / G], [T / W]])
    return A, B


def backward(A, B, Q, R, P):
    """P 是下一拍的价值矩阵。D 是数，K 保留一行，B 保留一列。"""
    D = R + (B.T @ P @ B).item()
    K = (B.T @ P @ A) / D
    earlier = Q + A.T @ P @ A - D * (K.T @ K)
    return (earlier + earlier.T) / 2, K


def steady(A, B, Q, R):
    P = np.zeros_like(Q)
    for i in range(1, 100001):
        new, K = backward(A, B, Q, R, P)
        change = np.max(np.abs(new - P) / (1 + np.abs(P)))
        P = new
        if change < 1e-14:
            _, K = backward(A, B, Q, R, P)
            return P, K, i
    raise ArithmeticError("未收敛，请检查模型和权重")


def horizons(A, B, terminal):
    """记录同一终端权下，剩余 N 拍时的首个反馈和 P 的固定点残差。"""
    P = terminal.copy()
    rows = []
    for N in range(1, 20001):
        P, K = backward(A, B, Q, 1.0, P)
        if N <= 1200 or N % 20 == 0:
            extra, _ = backward(A, B, Q, 1.0, P)
            residual = np.linalg.norm(extra - P) / np.linalg.norm(P)
            rows.append([N, *K[0], residual])
    return np.array(rows)


def simulate(A, B, K, limited):
    x = np.zeros((STEPS + 1, 3))
    request = np.zeros(STEPS)
    u = np.zeros(STEPS)
    x[0] = X0
    for k in range(STEPS):
        request[k] = -(K @ x[k]).item()
        u[k] = np.clip(request[k], -LIMIT, LIMIT) if limited else request[k]
        x[k + 1] = A @ x[k] + B[:, 0] * u[k]
    return x, request, u


def outputs(x):
    theta, q, omega = x.T
    return theta / DEG, q / DEG, (omega - q) / RPM


def events(theta, q, n):
    """初态为正倾角。联合恢复需跨过 250 个完整间隔，即 251 个点。"""
    crossings = np.flatnonzero(theta <= 0)
    zero = crossings[0] * T if crossings.size else None
    good = (abs(theta) <= 0.05) & (abs(q) <= 0.3) & (abs(n) <= 100)
    count = 0
    for k, ok in enumerate(good):
        count = count + 1 if ok else 0
        if count == 251:
            return zero, (k - 250) * T, k * T
    return zero, None, None


def settled(y, bound):
    """从哪个采样点开始一直合格到记录末尾。与首次确认分开统计。"""
    bad = np.flatnonzero(~(abs(y) <= bound))
    start = bad[-1] + 1 if bad.size else 0
    return start * T if start < len(y) else None


def check_events():
    # 三个信号都在边界上。第 251 个点才跨满 250 个间隔。
    for length in (250, 251):
        z = np.ones(length)
        result = events(.05*z, -.3*z, 100*z)
        expected = (None, 0.0, .5) if length == 251 else (None, None, None)
        np.testing.assert_equal(result, expected)
    for j in range(3):
        signals = np.zeros((3, 377))
        signals[j, 125] = -101
        np.testing.assert_equal(events(*signals[:, :-1])[1:], (None, None))
        np.testing.assert_equal(events(*signals)[1:], (126*T, 376*T))
    n = np.zeros(300)
    n[251] = 101
    np.testing.assert_equal(events(n*0, n*0, n), (0, 0, .5))
    np.testing.assert_equal(settled(n, 100), 252*T)
    np.testing.assert_equal(settled(n[:252], 100), None)


def time_text(value):
    return "未发生" if value is None else f"{value:.3f}"


def score(run, P, R):
    x, request, u = run
    theta, q, n = outputs(x)
    peak = np.argmax(abs(n))
    zero, enter, confirmed = events(theta, q, n)
    final = [settled(y, b) for y, b in zip((theta, q, n), (.05, .3, 100))]
    print("  持续达标至窗末 θ/q/n（s）", " / ".join(map(time_text, final)))
    np.testing.assert_equal(enter, final[2])  # 只对本章六条轨迹成立
    state_cost = np.sum((x[:-1] / SCALE)**2)
    effort = u @ u
    common = state_cost + effort
    own = state_cost + R * effort
    tail = x[-1] @ P @ x[-1]
    print(f"  首拍请求/输出 {request[0]:.9f}/{u[0]:.9f} N·m，"
          f"削顶 {np.count_nonzero(request != u)} 拍，输出峰值 {max(abs(u)):.6f} N·m")
    print(f"  幅值峰 θ={max(abs(theta)):.6f}°，q={max(abs(q)):.6f}°/s，"
          f"n={abs(n[peak]):.6f} rpm @ {peak*T:.3f} s，最小角 {min(theta):.6f}°")
    print(f"  首次回零/联合进入/确认（s） {time_text(zero)} / "
          f"{time_text(enter)} / {time_text(confirmed)}")
    print(f"  状态 {state_cost:.8f}，输入平方和 {effort:.8f}，统一评分 {common:.8f}，"
          f"本档窗内 {own:.8f}，无约束续接 {tail:.9g}，合计 {own+tail:.9f}")
    return own + tail


def verify(A, B, R, P, K, runs, scipy):
    close = np.testing.assert_allclose
    if (A.shape, B.shape, P.shape, Q.shape, K.shape) != (
            (3, 3), (3, 1), (3, 3), (3, 3), (1, 3)):
        raise AssertionError("请检查矩阵行列数")
    for M in (P, Q):
        close(M, M.T, atol=1e-13, rtol=0)
        np.linalg.cholesky(M)
    D = R + (B.T @ P @ B).item()
    F = A - B @ K
    eig = np.linalg.eigvals(F)
    norm = np.linalg.norm
    dare = Q + A.T @ P @ A - (A.T @ P @ B) @ (B.T @ P @ A) / D - P
    lyap = Q + R * (K.T @ K) + F.T @ P @ F - P
    rd, rl = norm(dare) / norm(P), norm(lyap) / norm(P)
    reach = np.hstack([B, A @ B, A @ A @ B])
    print(f"  D={D:.12f}，极点 {eig}，谱半径 {max(abs(eig)):.10f}")
    print(f"  相对残差 DARE {rd:.3e}，Lyapunov {rl:.3e}，对称差 {norm(P-P.T):.2e}")
    if not (D >= R > 0 and max(abs(eig)) < 1 and max(rd, rl) < 1e-10
            and np.linalg.matrix_rank(reach) == 3):
        raise AssertionError("未通过稳定解检查")
    for limited, run in enumerate(runs):
        x, request, u = run
        print("  ±1.6 限幅" if limited else "  无限制")
        total = score(run, P, R)
        v = np.sum((x @ P) * x, axis=1)
        stage = np.sum((x[:-1] / SCALE)**2, axis=1) + R * u**2
        # 削顶时偏离最优动作，右端多出非负的平方项。
        close(stage + np.diff(v), D * (u - request)**2, atol=2e-10, rtol=1e-10)
        close(total, v[0] + D * np.sum((u-request)**2), rtol=1e-10)
        if limited:
            close(u, np.clip(request, -LIMIT, LIMIT))
        elif not np.all(np.diff(v) < 0):
            raise AssertionError("无约束轨迹上的价值未严格下降")
    if scipy:
        from scipy.linalg import expm, solve_discrete_are
        # 把一拍内不变的 u 作为第四个变量，最后一行导数为零。
        M = np.array([[0, 1, 0, 0], [G/J, 0, 0, -1/J],
                      [0, 0, 0, 1/W], [0, 0, 0, 0]])
        E = expm(M * T)
        a, b = E[:3, :3], E[:3, 3:]
        p = solve_discrete_are(a, b, Q, np.array([[R]]))
        k = np.linalg.solve(R + b.T @ p @ b, b.T @ p @ a)
        print(f"  SciPy 最大绝对差 A {abs(A-a).max():.3e}，B {abs(B-b).max():.3e}，"
              f"K {abs(K-k).max():.3e}，P 相对差 {norm(P-p)/norm(p):.3e}")
        close(A, a, atol=1e-15, rtol=1e-13)
        close(B, b, atol=1e-16, rtol=1e-13)
        close(K, k, atol=1e-13, rtol=1e-10)
        close(P, p, atol=1e-13, rtol=1e-9)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="无界面复算")
    parser.add_argument("--scipy", action="store_true", help="无界面交叉核验")
    parser.add_argument("--plot", action="store_true", help="导出七幅 PNG")
    args = parser.parse_args()
    np.set_printoptions(precision=12, linewidth=100)
    check_events()
    experiment_a()
    A, B = discrete()
    print("6B  旧辨识中心，T=2 ms，同步状态，即时交付，5000 拍")
    print("A =", A, "\nB =", B, "\nQ =", Q)
    history = [horizons(A, B, S) for S in (np.zeros_like(Q), Q)]
    print("首拍 Kθ 与相对残差，终端权分别为 0 和 Q")
    for left, right in zip(*history):
        if left[0] in (1, 2, 50, 200, 500, 1000, 5000, 10000, 20000):
            print(f"{left[0]:5.0f}  {left[1]:12.6f} {left[4]:.3e}"
                  f"  {right[1]:12.6f} {right[4]:.3e}")
    results = {}
    for R in WEIGHTS:
        P, K, i = steady(A, B, Q, R)
        print(f"\nR={R:g}，迭代 {i} 次，K={K[0]}，初始价值 {X0 @ P @ X0:.10f}")
        results[R] = [simulate(A, B, K, limited) for limited in (False, True)]
        verify(A, B, R, P, K, results[R], args.scipy)
        if R == 1:
            print("基准 P =", P)
            for h in history:
                np.testing.assert_allclose(h[-1, 1:4], K[0], rtol=1e-9)
            # 只在求解结束后检查公开算例，设计过程不读这些数。
            for pair, clips, peak in zip(results[R], [0, 7], [204.06180, 204.55425]):
                x, request, u = pair
                np.testing.assert_equal(np.count_nonzero(request != u), clips)
                np.testing.assert_allclose(request[0], 1.74625443, rtol=0, atol=1e-8)
                np.testing.assert_allclose(max(abs(outputs(x)[2])), peak, rtol=0, atol=1e-5)
    np.testing.assert_equal(events(np.ones(300), np.zeros(300), np.zeros(300)),
                            (None, None, None))
    print("第六章检查通过。")
    if args.plot or not (args.check or args.scipy):
        import ch06_figures
        folder = Path(__file__).resolve().parents[1] / "figures" if args.plot else None
        ch06_figures.draw(history, results, outputs, T, LIMIT, folder)


if __name__ == "__main__":
    main()
