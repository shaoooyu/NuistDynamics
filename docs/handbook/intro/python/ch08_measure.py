"""第八章。8A 观测角，8B 速率低通，8C 位置测速。"""
import argparse
import csv
import gzip
import hashlib
import math
from pathlib import Path

import numpy as np

T = .002                       # 主控周期，秒
H = .0005                      # 编码器标称周期，秒
CPR = 8192                     # 每机械转计数
ROOT = Path(__file__).resolve().parents[2]


def read_j2(folder=ROOT/"public-data"):
    name = "timeseries/J2.csv.gz"
    source = folder/name
    manifest = folder/"manifest.csv"
    for path in (source, manifest):
        if not path.is_file():
            raise FileNotFoundError(f"请补齐公开数据文件 {path}")
    with manifest.open(encoding="utf-8-sig", newline="") as file:
        entry = next((r for r in csv.DictReader(file) if r.get("file")==name), None)
    if not entry or not {"rows", "sha256"} <= entry.keys():
        raise ValueError("清单缺少 J2 条目、行数或摘要")
    fields = ["t_s", "module_delta_deg", "estimate_delta_deg", "warning"]
    with gzip.open(source, "rt", encoding="utf-8-sig", newline="") as file:
        rows = csv.reader(file)
        if next(rows, None) != fields:
            raise ValueError(f"J2 表头应为 {fields}")
        data = np.array(list(rows), dtype=float)
    if data.shape != (int(entry["rows"]), 4) or not np.isfinite(data).all():
        raise ValueError("J2 行数、列数或有限值检查失败")
    t, y, est, warn = data.T
    ticks = np.rint(t/T).astype(int)
    if (np.any(np.diff(ticks)<=0) or np.max(abs(t-ticks*T))>1e-9
            or t[0]!=20 or t[-1]!=45):
        raise ValueError("J2 时间应在 20 至 45 s 的 2 ms 网格上严格递增")
    if not np.isin(warn, (0, 1)).all() or y[0]!=0:
        raise ValueError("J2 警告位或零点有误")
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    if digest != entry["sha256"]:
        raise ValueError("J2 压缩文件 SHA-256 与清单不符")
    print("J2 SHA-256", digest)
    return t, y, est, warn


def clip(x, bound):
    return min(max(x, -bound), bound)


def correct(prediction, raw, cutoff, slew):
    """教学计算统一用度、度每秒和秒。先限创新，再限校正步幅。"""
    error = clip(raw-prediction, .5)
    alpha = -math.expm1(-2*math.pi*cutoff*T)
    return prediction + clip(alpha*error, slew*T)


class Observer:
    """观测器接管时的教学路径。固定基值和 2 ms，不模拟上层故障处理。"""
    def __init__(self, ki=0.):
        self.ki = ki
        self.seq = None
        self.raw = self.angle = self.bias = 0.
        self.hold = self.quiet = self.learn = self.uncertain = 0  # 拍数
        self.warning = self.fault = False

    def update(self, seq, raw, q, identify=False, clipped=False):
        self.fresh = self.seq != seq
        self.changed = self.fresh and (self.seq is None or raw != self.raw)
        self.weak = False
        if self.seq is None:
            self.seq, self.raw, self.angle = seq, raw, raw
            return raw
        if self.fresh:
            self.seq, self.raw = seq, raw
        quiet = abs(q)<=.3 and not identify and not clipped
        self.hold = 0 if self.changed else min(4000, self.hold+1)
        self.quiet = min(1000, self.quiet+1) if quiet and not self.changed else 0
        pred = self.angle + (q-self.bias)*T
        err = self.raw-pred
        if self.changed:
            self.angle = correct(pred, self.raw, .6, .35)
        elif self.fresh and self.hold>=4000 and self.quiet>=1000:
            self.weak = True
            self.angle = correct(pred, self.raw, .02, .003)
        else:
            self.angle = pred
        gap = abs(self.angle-self.raw)
        evidence = (self.changed and abs(err)<=.5) or gap<=.02
        self.uncertain = 0 if evidence else min(4000, self.uncertain+1)
        self.warning |= self.uncertain>=4000
        self.fault |= gap>1
        if quiet and self.changed and abs(err)<.125 and not self.warning and not self.fault:
            self.learn += 1
            if self.learn>=1000:
                self.bias = clip(self.bias-self.ki*err*T, .05)
        else:
            self.learn = 0
        return math.nan if self.fault else self.angle


def drift():
    """前两列人为发校正事件，第三列用序号和数值实判，最后一列只积分。"""
    t = np.arange(10001)*T
    y = np.zeros((len(t), 4))
    observer = Observer()
    observer.update(0, 0., .0016)
    for k in range(1, len(t)):
        y[k] = y[k-1]+.0016*T
        for col, stride in enumerate((1, 10)):
            if k % stride == 0:
                y[k, col] = correct(y[k, col], 0., .6, .35)
        y[k, 2] = observer.update(k, 0., .0016)
    return t, y


def coefficients(fc=8.):
    if not 0 < fc < .5/T:
        raise ValueError("请把截止频率放在 0 和 250 Hz 之间")
    d = math.tan(math.pi*fc*T)
    return d/(1+d), (1-d)/(1+d)


def lowpass(x, fc=8.):
    b, a = coefficients(fc)
    y = np.empty(len(x))
    y[0] = x[0]
    for k in range(1, len(x)):
        y[k] = b*(x[k]+x[k-1]) + a*y[k-1]
    return y


def response(freq, fc=8.):
    f = np.asarray(freq)
    if not np.all((f>=0) & (f<.5/T)):
        raise ValueError("频率须位于 0 至 250 Hz 的左闭右开区间")
    b, a = coefficients(fc)
    D = np.exp(-2j*np.pi*f*T)
    return b*(1+D)/(1-a*D)


def group(freq, fc=8.):
    w = np.pi*np.asarray(freq)*T
    d = math.tan(math.pi*fc*T)
    return T*d/(2*(d*d*np.cos(w)**2 + np.sin(w)**2))


def fit(t, y, f):
    """以正弦为基准。实部是正弦系数，虚部是余弦系数。"""
    w = 2*np.pi*f*t
    X = np.column_stack((np.sin(w), np.cos(w), np.ones(len(w))))
    s, c, offset = np.linalg.lstsq(X, y, rcond=None)[0]
    return s+1j*c


def waves():
    t = T*np.arange(1500)
    signals = {}
    for f in (2, 8, 20):
        x = np.sin(2*np.pi*f*t)
        y = lowpass(x)
        use = t>=1
        ratio = fit(t[use], y[use], f)/fit(t[use], x[use], f)
        signals[f] = t, x, y, ratio
    return signals


def unwrap(counts):
    """默认每次位移严格小于半圈，整数读数在一圈内回绕。"""
    if np.ma.is_masked(counts):
        raise ValueError("编码器序列有缺失读数")
    # 保留列表里每一项的原类型，避免布尔值或字符串先被混合转换。
    raw = np.asarray(counts, dtype=object)
    if raw.ndim != 1 or not len(raw):
        raise ValueError("需要非空的一维编码器计数序列")
    for x in raw:
        if isinstance(x, (bool, np.bool_)) or not isinstance(x, (int, float, np.integer, np.floating)):
            raise ValueError("计数须为实数，不能使用布尔值、文本或空值")
        if isinstance(x, (float, np.floating)) and (not np.isfinite(x) or x % 1):
            raise ValueError("编码器读数必须是有限整数")
        if not 0 <= x < CPR:
            raise ValueError(f"单圈计数应在 0 至 {CPR-1} 之间")
    c = raw.astype(np.int64)
    step = (np.diff(c)+CPR//2) % CPR - CPR//2
    if np.any(step == -CPR//2):
        raise ValueError("恰好半圈时仅凭两次位置不能判方向")
    return np.r_[c[0], c[0]+np.cumsum(step)]


def pll(position, B):
    """展开后的位置，单位为计数。直接保存校正位置，便于与预测比较。"""
    if not 0 < 2*B*H < 1:
        raise ValueError("教学模型要求 0 < 2Bh < 1")
    pred = np.empty(len(position))
    pred[0] = estimate = position[0]
    speed = np.zeros(len(position))
    idle = 0
    for j in range(1, len(position)):
        pred[j] = estimate + H*speed[j-1]
        error = position[j]-pred[j]
        estimate = pred[j] + 2*B*H*error
        speed[j] = speed[j-1] + B*B*H*error
        idle = idle+1 if position[j]==position[j-1] else 0
        if idle>=200:  # 标称 100 ms 无变化
            estimate, speed[j] = position[j], 0.
    return pred, speed*60/CPR


def encoder():
    """0.1 s 开始以 4 rpm 运动，0.5 s 起叠加 8 Hz 正弦。位置由积分求出。"""
    t = np.arange(4001)*H
    s = np.maximum(t-.5, 0.)
    w = 2*np.pi*8
    instant = 4.*(t>=.1)+2*np.sin(w*s)
    position = (4*np.maximum(t-.1, 0.)+2*(1-np.cos(w*s))/w)*CPR/60
    integer = unwrap(np.floor(position).astype(int) % CPR)
    results = []
    for c in (position, integer):
        diff = np.r_[0., np.diff(c)*60/(H*CPR)]
        results.append((c, diff, pll(c, 150), pll(c, 400)))
    return t, instant, results


def mismatch():
    """演示对象 +1° 静止，轮静止，前 150 ms 施加 1.6 N·m，随后只算请求。"""
    t = np.arange(76)*T
    g = 59.9354934
    lam = 1/math.sqrt(.052483054085)
    u = 1.6
    delta = math.radians(1)-u/g
    theta = u/g+delta*np.cosh(lam*t)
    q = delta*lam*np.sinh(lam*t)
    r = u*t/(g*.000143251770164)-q
    # 固定角度真值、参考为零、上一拍记忆为 1.6。只替换指定读数。
    rows = []
    for q_used in (q[-1], lowpass(q)[-1]):
        for relative in (r[-1], r[-3]):
            omega = relative + q[-1]
            request = (.9624025050933873*u + 4.814332377644679*theta[-1]
                       + 1.1485699847787554*q_used + .00014253052374603898*omega)
            rows.append([np.degrees(theta[-1]), np.degrees(q_used),
                         relative*30/np.pi, omega, request])
    return np.array(rows)



def warning_window(log):
    t, raw, angle, warn = log
    hits = np.flatnonzero(warn)
    if not hits.size:
        return None
    end = hits[0]
    near = np.flatnonzero(abs(angle[:end]-raw[:end]) <= .02)
    if not near.size:
        return None
    start = near[-1]
    intervals = round((t[end]-t[start])/T)
    visible = int(end-start)  # 左开右闭
    return t[start], t[end], intervals, visible, intervals-visible


def check_precision():
    # 人工边界。只模拟字段存储与换算的舍入，主实验仍用双精度度数。
    x = np.float32(.24)
    a = np.nextafter(x, np.float32(1))
    pair = np.array([a, np.nextafter(a, np.float32(1))])
    rad = pair*np.float32(math.pi/180)
    assert pair[0]!=pair[1] and rad[0]==rad[1]
    original, rounded = Observer(), Observer()
    for k in range(4001):
        original.update(k, float(pair[k%2]), 0.)
        rounded.update(k, math.degrees(float(rad[k%2])), 0.)
    assert original.changed and not original.weak
    assert not rounded.changed and rounded.weak
    print("人工相邻度数与单精度弧度", pair.tolist(), rad.tolist())


def check_observer():
    o = Observer()
    o.update(0, 0., 0.)
    for k in range(1, 4000):
        o.update(k, 0., .0016)
        assert o.fresh and not o.changed and not o.weak
    o.update(3999, 0., .0016)
    assert not o.weak and not o.fresh and o.hold==4000
    o.update(4001, 0., .0016)
    assert o.weak
    for q, ident, clipped in ((.31, False, False), (0, True, False), (0, False, True)):
        o.update(o.seq+1, 0., q, ident, clipped)
        assert not o.weak and not o.quiet and o.hold==4000
        for _ in range(999):
            o.update(o.seq+1, 0., 0.)
            assert not o.weak
        o.update(o.seq+1, 0., 0.)
        assert o.weak
    o.update(o.seq+1, .6, 0.)
    assert o.changed and not o.weak and not o.hold
    o = Observer(.1)
    o.update(0, 0., 0.)
    for k in range(1, 1001):
        o.update(k, -.00001*k, 0.)
        if k<1000:
            assert o.bias==0
    assert o.bias>0
    o = Observer()
    o.update(0, 0., 0.)
    np.testing.assert_allclose(o.update(1, .7, 0.), .35*T)
    for k in range(2, 4000):
        o.update(k, .7, 0.)
    assert not o.warning
    o.update(4000, .7, 0.)
    assert o.warning and not o.weak
    o.update(4001, .7, 0.)
    assert o.warning and o.weak
    assert math.isnan(o.update(4002, 2., 0.))


def check(log, synthetic, signals, enc, rows):
    close = np.testing.assert_allclose
    check_observer()
    check_precision()
    window = warning_window(log)
    print("警告前最后可见近点、首次警告、间隔、可见、缺拍", window)
    close(window, [26.864, 34.864, 4000, 3818, 182], rtol=0, atol=1e-12)
    angles = np.unwrap(np.angle(response([7.9, 8.1])))
    estimate = -np.diff(np.degrees(angles))[0]/(360*.2)
    print("相角（度）和差商群延迟（ms）", np.degrees(angles), estimate*1000)
    close(estimate, group(8), rtol=3e-5)
    t, y, est, warn = log
    assert not y.any() and warn.any()
    t, paths = synthetic
    close(paths[:, 3], t*.0016, atol=1e-14)
    # 每 m 拍加 m 份偏置再缩小一次，等比级数给出整组末值。
    for i, m in enumerate((1, 10)):
        r = math.exp(-2*math.pi*.6*T)
        close(paths[-1, i], m*.0016*T*r*(1-r**(10000//m))/(1-r))
    r = math.exp(-2*math.pi*.02*T)
    close(paths[-1, 2], paths[3999, 3]*r**6001+.0016*T*r*(1-r**6001)/(1-r))
    close(response(0), 1.)
    close(lowpass([3.]*20), 3.)
    close(response(8), .5-.5j)
    for f, (_, _, _, ratio) in signals.items():
        close(ratio, response(f), atol=2e-13, rtol=0)
        for df in (.001, .0005):
            phase = np.unwrap(np.angle(response(np.array([f-df, f+df]))))
            close(-(phase[1]-phase[0])/(4*np.pi*df), group(f), rtol=1e-7)
    close(unwrap([8191, 0, 1, 0, 8191]), [8191, 8192, 8193, 8192, 8191])
    close(unwrap([8191., 1.]), [8191, 8193])
    close(unwrap([1, 8191]), [1, -1])
    close(unwrap([7, 7, 7]), [7, 7, 7])
    for bad in ([], [[0, 1]], [0, .5], [-1], [CPR], [True, 1], ["1"], [1j],
                [0, np.inf], [0, -np.inf], np.array([8191., np.nan, 1.]),
                [8191, None, 1], np.ma.array([0, 1], mask=[0, 1])):
        try:
            unwrap(bad)
        except ValueError:
            continue
        raise AssertionError("非法编码器计数未被拒绝")
    try:
        unwrap([0, CPR//2])
    except ValueError:
        pass
    else:
        raise AssertionError("半圈歧义未被拦截")
    t, instant, pairs = enc
    for pos, diff, slow, fast in pairs:
        for B, (_, speed) in zip((150, 400), (slow, fast)):
            close(pll(-pos, B)[1], -speed, atol=1e-11)
            assert pll(np.r_[0., np.ones(201)], B)[1][-1]==0
            c = B*H
            alt = np.zeros(len(pos))
            for j in range(1, len(pos)):
                alt[j] = c*c*diff[j]+(2-2*c-c*c)*alt[j-1]-(1-2*c)*alt[j-2]
            close(speed, alt, atol=1e-9, rtol=0)
    close(pairs[0][2][1][900], 4., atol=1e-9)
    close(rows[1, -1]-rows[0, -1], rows[3, -1]-rows[2, -1], atol=1e-14)
    close(rows[0, 3], 1.6*.15/(59.9354934*.000143251770164))


def experiments():
    log, synthetic = read_j2(), drift()
    t, y, est, warn = log
    steps = np.rint(np.diff(t)/T).astype(int)
    print("8A 行数、跳段、缺拍、首次可见警告、最大角差和时刻",
          len(t), sum(steps>1), sum(steps-1), t[np.flatnonzero(warn)[0]],
          max(abs(est-y)), t[np.argmax(abs(est-y))])
    for k in (3999, 4000, 10000):
        print("时刻、每拍、每十拍、弱回靠、积分（度）", k*T, synthetic[1][k])
    signals = waves()
    print("8B b、a、直流群延迟 ms", *coefficients(), group(0)*1000)
    for f, (_, _, _, ratio) in signals.items():
        print("Hz、幅比、相位度、相位/群延迟 ms、拟合差", f, abs(ratio),
              np.angle(ratio, deg=True), -1000*np.angle(ratio)/(2*np.pi*f),
              group(f)*1000, abs(ratio-response(f)))
    enc = encoder()
    t, instant, pairs = enc
    print("8C 单计数差分 rpm", 60/(H*CPR))
    for B in (150, 400):
        print("B、低频相对均速、相对端点 ms", B, (2/B-H)*1000, (2/B-H/2)*1000)
    steady = (t>=.3) & (t<.5)
    use = (t>=1) & (t<2)
    for label, (_, diff, slow, fast) in zip(("连续", "量化"), pairs):
        for name, speed in zip(("差分", "150", "400"), (diff, slow[1], fast[1])):
            ref = fit(t[use]-.5, instant[use], 8)
            ratio = fit(t[use]-.5, speed[use], 8)/ref
            print(label, name, "恒速均值/标准差、8 Hz 幅比/相位度、端点均方根误差",
                  speed[steady].mean(), speed[steady].std(), abs(ratio),
                  np.angle(ratio, deg=True), np.sqrt(np.mean((speed[use]-instant[use])**2)))
    rows = mismatch()
    print("150 ms 角度、反馈速率、相对 rpm、合成 rad/s、原始 N·m\n", rows)
    return log, synthetic, signals, enc, rows


def scipy_check(signals, enc):
    from scipy.signal import freqz, group_delay, lfilter
    b, a = coefficients()
    for f, (_, x, y, _) in signals.items():
        w = [2*np.pi*f*T]
        np.testing.assert_allclose(freqz([b,b], [1,-a], worN=w)[1][0], response(f))
        np.testing.assert_allclose(group_delay(([b,b], [1,-a]), w=w)[1][0]*T, group(f))
        np.testing.assert_allclose(lfilter([b,b], [1,-a], x), y, atol=1e-14)
    for _, diff, slow, fast in enc[2]:
        for B, (_, speed) in zip((150, 400), (slow, fast)):
            c = B*H
            ref = lfilter([c*c], [1, -(2-2*c-c*c), 1-2*c], diff)
            np.testing.assert_allclose(ref, speed, atol=1e-9, rtol=0)
    print("SciPy 频响、群延迟和 PLL 二阶递推通过")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    for option in ("check", "plot", "scipy"):
        group.add_argument("--"+option, action="store_true")
    args = parser.parse_args()
    np.set_printoptions(precision=11)
    data = experiments()
    check(*data)
    print("第八章检查通过")
    if args.scipy:
        scipy_check(data[2], data[3])
        return
    if args.check:
        return
    import matplotlib
    if args.plot:
        matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from ch08_figures import draw
    figures = draw(*data)
    if args.plot:
        folder = Path(__file__).resolve().parents[1]/"figures"
        folder.mkdir(exist_ok=True)
        for name, fig in figures.items():
            fig.savefig(folder/(name+".png"), dpi=150)
            plt.close(fig)
            print(name)
    else:
        plt.show()


if __name__=="__main__":
    main()
