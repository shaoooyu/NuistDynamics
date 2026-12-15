"""第十二章。先算原始片段，--check 最后才读取五张公开结果表。"""
import argparse
from bisect import bisect_left
import csv
import gzip
import hashlib
import math
from fractions import Fraction
from itertools import permutations, product
from pathlib import Path

import numpy as np
from ch11_robustness import DEG, G, J, W, H, RPM, T, move

DATA = Path(__file__).resolve().parents[2] / "public-data"
NAMES = ("RF2", "D50a", "D50b")
EVENT = ("一载", "一撤", "二载", "二撤")
HZ = 500
U = np.float32(1.6)
MAIN = "k n_rpm theta_deg ref_deg u_nm iq_a q_deg_s qf_deg_s err_deg clip raw_nm prev_nm prev_rpm10"
EQ = "k valid held updating guard residual_rad"
PUSH = "event anchor_k offset_ticks qf_deg_s n_rpm u_nm clip"
SCHEMA = {"J1": "t_s n_rpm theta_deg ref_deg fast_nm",
          "J2": "t_s module_delta_deg estimate_delta_deg warning",
          "Dynamic": PUSH, "172": PUSH}
for name in NAMES:
    SCHEMA[name] = MAIN
    SCHEMA[name+"_eq"] = EQ


def read_data(folder=DATA):
    """摘要针对压缩字节。只接受清单声明的十个相对文件名。"""
    folder = Path(folder)
    with (folder/"manifest.csv").open(encoding="utf-8-sig", newline="") as f:
        manifest = list(csv.DictReader(f))
    paths = {f"timeseries/{s}.csv.gz": s for s in SCHEMA}
    if len(manifest) != len(paths) or {r["file"] for r in manifest} != set(paths):
        raise ValueError("清单与预期文件不符")
    data = {}
    for item in manifest:
        name = paths[item["file"]]
        path = folder/item["file"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != item["sha256"]:
            raise ValueError(f"{name} 压缩摘要不符")
        with gzip.open(path, "rt", encoding="utf-8-sig") as f:
            fields = next(csv.reader(f))
            values = np.loadtxt(f, delimiter=",", ndmin=2)
        if (fields != SCHEMA[name].split() or
                values.shape != (int(item["rows"]), len(fields))):
            raise ValueError(f"{name} 字段或行数不符")
        a = dict(zip(fields, values.T))
        for key in ("k", "anchor_k", "offset_ticks", "event"):
            if key in a:
                if not np.isfinite(a[key]).all() or np.any(a[key] % 1):
                    raise ValueError(f"{name} 非整数拍号或事件号")
                a[key] = a[key].astype(int)
        if "k" in a and np.any(a["k"][1:] <= a["k"][:-1]):
            raise ValueError(f"{name} 拍号次序")
        if "t_s" in a:
            ticks = a["t_s"]*HZ
            if np.any(np.diff(ticks) <= 0) or not np.allclose(ticks, ticks.round(), rtol=0, atol=1e-8):
                raise ValueError("J1/J2 原计数时标")
        data[name] = a
        print(name, len(values), len(fields), "摘要、行列通过")
    return data


def _seconds(value):
    """先脱离 NumPy 标量的位宽，整数保留精度，浮点按 Python float 比较。"""
    if type(value) is int or (isinstance(value, np.integer) and value.dtype.kind in "iu"):
        return int(value)
    if isinstance(value, (float, np.floating)):
        seconds = float(value)
        if math.isfinite(seconds):
            return seconds
    raise ValueError("时间须为有限的整数或浮点秒数")


def first_tick(seconds):
    """第一个时刻不早于给定秒数的相对拍号。"""
    seconds = _seconds(seconds)
    if isinstance(seconds, int):
        return seconds*HZ
    # 先用整数求拍号下界，避免浮点乘法把整拍推过边界。
    # 再用与输出相同的 k/HZ 秒值比较，保留恰好落在拍上的输入。
    num, den = seconds.as_integer_ratio()
    k = num*HZ // den
    return k+1 if k/HZ < seconds else k


def window(k, origin, left, right):
    left, right = _seconds(left), _seconds(right)
    if left >= right:
        raise ValueError("空窗或逆序")
    # 窗口端点可能落在拍号数组的表示范围以外。
    i = bisect_left(k, int(origin)+first_tick(left), key=int)
    j = bisect_left(k, int(origin)+first_tick(right), key=int)
    return slice(i, j)


def origins(a, name, level=.12):
    if name not in NAMES or not np.isfinite(level) or level <= 0:
        raise ValueError("记录或起点门槛")
    ranges = ([(64,75),(122,135),(182,197),(244,258)] if name == "D50b"
              else [(80,95),(138,150),(198,212),(258,275)])
    times = []
    for lo, hi in ranges:
        w = window(a["k"], 0, lo, hi)
        hits = a["k"][w][abs(a["u_nm"][w]) > level]
        if not len(hits):
            raise ValueError(f"{name} {lo} s 起未找到可见越限")
        times.append(int(hits[0]))
    return times


def dwell(k, ok, hold, gap=25):
    """拍号严格递增，ok 仅接受布尔或有限的 0/1，返回段首和确认点行号。"""
    if np.ma.is_masked(k) or np.ma.is_masked(ok):
        raise ValueError("拍号和判据不能含掩码缺失值")
    k, ok = np.asarray(k), np.asarray(ok)
    if (k.ndim != 1 or k.shape != ok.shape or k.dtype.kind not in "iuf"
            or (k.dtype.kind == "f" and
                (not np.isfinite(k).all() or np.any(k % 1) or
                 np.any(abs(k) >= 2**(np.finfo(k.dtype).nmant+1))))
            or np.any(k[1:] <= k[:-1])
            or any(not isinstance(n,(int,np.integer)) or isinstance(n,bool) or n<1
                   for n in (hold,gap))):
        raise ValueError("拍号应为递增整数，驻留和间隔应为正整数拍数")
    if ok.dtype.kind not in "biuf" or not np.all((ok==0)|(ok==1)):
        raise ValueError("每一拍必须明确合格或不合格，判据只接受布尔或 0、1")
    hold, gap = int(hold), int(gap)
    start = None
    for i, good in enumerate(ok):
        if not good:
            start = None
            continue
        # 先把两个端点分别变成 Python 整数，避免差值在原类型里溢出。
        now = int(k[i])
        if start is None or now-int(k[i-1]) > gap:
            start = i
        if now-int(k[start]) >= hold:
            return start, i
    return None, None


def joint(a, o, rpm=100, angle=.05, rate=.3, raw=False, hold=5, gap=25):
    w = window(a["k"], o, 0, 30)
    k = a["k"][w]
    tests = {"rpm": abs(a["n_rpm"][w]) <= rpm,
             "angle": abs(a["err_deg"][w]) <= angle,
             "rate": abs(a["q_deg_s" if raw else "qf_deg_s"][w]) <= rate}
    i,j = dwell(k, np.all(list(tests.values()), axis=0), first_tick(hold), gap)
    if i is None:
        return np.nan, np.nan, 0, 0, "none"
    last = "+".join(key for key, test in tests.items() if i and not test[i-1])
    first, end = int(k[i]), int(k[j])
    return (first-int(o))/HZ, (end-int(o))/HZ, j-i+1, end-first-(j-i), last


def decay(k, n, o, tail=(15,25)):
    """返回尾均值、峰时、峰幅和两对起点、确认点。时间均相对响应起点。"""
    w = window(k,o,*tail)
    b = np.mean(n[w]) if w.stop > w.start else np.nan
    top = window(k,o,0,8)
    if not np.isfinite(b) or top.stop == top.start or not np.isfinite(n[top]).all():
        return (b,)+(np.nan,)*6
    p = top.start+np.argmax(abs(n[top]-b))
    peak = abs(n[p]-b)
    o = int(o)
    times = [b,(int(k[p])-o)/HZ,peak]
    if peak == 0:
        return (*times, *([np.nan]*4))
    z = slice(p, window(k,o,0,15).stop)
    for frac in (.8,.2):
        pair = dwell(k[z], abs(n[z]-b) <= frac*peak, 100)
        times.extend(np.nan if i is None else (int(k[p+i])-o)/HZ for i in pair)
    return tuple(times)


def memory(a,o):
    """铺开峰窗。只从可见后继回读一格，削顶标志永远不补。"""
    off = np.arange(-1000,4000)
    value = np.full(len(off), np.nan, dtype=np.float32)
    seen = np.zeros(len(off), bool)
    flags = np.zeros(len(off), bool)
    for i in range(*window(a["k"],o,-2,8.002).indices(len(a["k"]))):
        j = int(a["k"][i])-int(o)+1000
        if j and not seen[j-1]:
            value[j-1] = a["prev_nm"][i]
        if j < len(off):
            seen[j] = True
            value[j] = a["u_nm"][i]
            flags[j] = a["clip"][i] == 1
    if np.any(abs(value)>U) or not np.isfinite(value[seen]).all():
        raise ValueError("基础命令范围或可见列不符")
    full = np.sum(~seen & (abs(value)==U))
    inside = np.sum(~seen & (abs(value)<U))
    unknown = np.sum(np.isnan(value))
    hits = flags.sum()
    stats = dict(clip_seen_ticks=hits, missing_interior=inside, missing_at_limit=full,
                 missing_unknown=unknown, clip_lower_ms=2*hits,
                 clip_flag_upper_ms=2*(hits+np.sum(~seen)),
                 clip_memory_upper_ms=2*(hits+full+unknown))
    return stats, off, value, seen, flags


def plateaus(off, values):
    marks = np.diff(np.r_[0,values==U,0])
    return [(off[i]*2,off[j-1]*2,(off[j-1]+1)*2,j-i)
            for i,j in zip(np.flatnonzero(marks==1),np.flatnonzero(marks==-1))]


def max_gap_ms(k):
    return 2*max((int(b)-int(a) for a,b in zip(k,k[1:])), default=0)


def event_row(a,name,j,starts):
    o = starts[.12][j]
    k,n = a["k"],a["n_rpm"]
    pre,w,tail,late = [window(k,o,*p) for p in [(-12,-2),(-2,8),(15,25),(35,45)]]
    peak = n[w][np.argmax(abs(n[w]))]
    b,tp,_,t8,_,t2,_ = decay(k,n,o)
    rec,_,rows,lost,bad = joint(a,o)
    row = dict(record=name,event=EVENT[j],origin_s=o/HZ,peak_rpm=peak,
               n_pre=n[pre].mean(),tail_rpm=b,late_rpm=n[late].mean(),
               theta_tail_deg=a["theta_deg"][tail].mean(),peak_t_s=tp,
               decay_s=t2-t8,t80_s=t8,t20_s=t2,rec_s=rec,
               rpm_only_s=joint(a,o,angle=np.inf,rate=np.inf)[0],
               hold_rows=rows,hold_missing=lost,last_bad=bad,
               rec_raw_s=joint(a,o,raw=True)[0],rec_10s=joint(a,o,hold=10)[0],
               no_gap_s=joint(a,o,gap=1)[0],missing=5000-len(k[w]),
               gap_ms=max_gap_ms(k[w]),clip_ms=2*a["clip"][w].sum(),
               reserve_rpm=3000-abs(peak),tail_p95=np.percentile(abs(n[tail]),95),
               drift_rpm=n[late].mean()-b)
    for label,s in zip(("pre","tail","late"),(pre,tail,late)):
        row[f"ref_{label}_deg"] = a["ref_deg"][s].mean()
    for key in ("raw_nm","u_nm","iq_a","err_deg","qf_deg_s","q_deg_s"):
        row[{"u_nm":"cmd_nm","err_deg":"ref_err_deg"}.get(key,key)] = max(abs(a[key][w]))
    for r,m in product((75,100,125),(40,50,60)):
        row[f"joint_{r}rpm_{m}mdeg"] = joint(a,o,r,m/1000)[0]
    bases = [decay(k,n,o,t) for t in [(10,20),(15,25),(25,35),(35,45)]]
    times = [joint(a,s[j])[0] for s in starts.values()]
    for key,v in [("baseline",[d[5]-d[3] for d in bases]),("onset",times)]:
        row[key+"_min_s"],row[key+"_max_s"] = np.min(v),np.max(v)
    row.update(memory(a,o)[0])
    return row


def grid(data,starts):
    result = []
    for j,level,rpm,mdeg in product((1,3),(.08,.12,.16),(75,100,125),(40,50,60)):
        o = {s:starts[s][level][j] for s in NAMES}
        t = {s:joint(data[s],o[s],rpm,mdeg/1000)[0] for s in NAMES}
        for s in NAMES[1:]:
            result.append(dict(record=s,event=EVENT[j],onset_nm=level,wheel_rpm=rpm,
                angle_deg=mdeg/1000,rate_filtered_deg_s=.3,dwell_s=5,
                rf2_origin_s=o["RF2"]/HZ,d50_origin_s=o[s]/HZ,
                rf2_joint_s=t["RF2"],d50_joint_s=t[s],advance_s=t["RF2"]-t[s]))
    return result


def release(a,e,name,j,o):
    o = int(o)
    k,n = a["k"],a["n_rpm"]
    b,_,_,p,_,q,end = decay(k,n,o)
    lo,hi,stop = [o+first_tick(x) for x in (p,q,end)]
    t,held = e["k"], e["held"]==1
    valid = e["valid"]==1
    sets = {"mid":(lo<=t)&(t<=hi), "stay":(hi<t)&(t<=stop),
            "tail":(o+7500<=t)&(t<o+12500)}
    # 固件静稳重置的充分证据。与联合恢复的角度门槛不同。
    reset = (abs(a["qf_deg_s"])>.300000012) | (abs(a["err_deg"])>.25)
    witness = int(k[(k>=o)&(k<lo)&reset][-1])
    unheld = int(t[(t>hi)&(t<o+7500)&valid&~held][0])
    last = int(t[(t>=o)&(t<unheld)&valid&held][-1])

    # 轮速单列再算。相邻后继可在 25 s 端点，其他信号一律不填。
    wheel = np.full(25*HZ,np.nan)
    direct = window(k,o,0,25)
    wheel[[int(tick)-o for tick in k[direct]]] = n[direct]
    before = np.isnan(wheel).sum()
    for i in np.flatnonzero((k>o)&(k<=o+25*HZ)&np.isfinite(a["prev_rpm10"])):
        pos = int(k[i])-1-o
        if np.isnan(wheel[pos]):
            wheel[pos] = a["prev_rpm10"][i]/10
    good = np.flatnonzero(np.isfinite(wheel))
    b2,_,_,p2,_,q2,_ = decay(good,wheel[good],0)
    row = dict(record=name,event=EVENT[j],origin_s=o/HZ,witness_s=(witness-o)/HZ,
               t80_s=p,t20_s=q,confirmed_s=end,quiet_upper_ms=2*(stop-witness),
               last_held_seen_s=(last-o)/HZ,first_unheld_seen_s=(unheld-o)/HZ,
               missing=before,remaining=len(wheel)-len(good),base_rpm=b,checked_base_rpm=b2,
               checked_t80_s=p2,checked_t20_s=q2,original_s=q-p,checked_s=q2-p2)
    for key,mask in sets.items():
        take = valid & mask
        row[key+"_valid"] = take.sum()
        row[key+"_held"] = (take&held).sum()
        row[key+"_shared"] = np.isin(t[take],k).sum()
        row[key+"_max_gap_ms"] = max_gap_ms(t[take])
        assert np.all(e["updating"][take]==1) and not e["guard"][take].any()
    assert np.ptp(e["residual_rad"][(sets["mid"]|sets["stay"])&valid])==0
    assert np.ptp(e["residual_rad"][sets["tail"]&valid])>0
    return row


def push_rows(a,name):
    rows = []
    for num in np.unique(a["event"]):
        part = {s:v[a["event"]==num] for s,v in a.items()}
        d = part["offset_ticks"]
        if np.any(d[1:]<=d[:-1]) or np.any(part["anchor_k"]!=part["anchor_k"][0]) or np.sum(d==0)!=1:
            raise ValueError("检查短推锚点")
        pre,obs,win = [window(d,0,*p) for p in [(-3,-1),(0,3),(-.5,8)]]
        v = part["qf_deg_s"]
        q0 = np.median(v[pre])
        q = v[d==0].item()
        amp = abs(q-q0)
        if not (amp>0 and np.isfinite(amp)):
            raise ValueError("无有效幅值")
        i,_ = dwell(d[obs],abs(v[obs]-q0)<=.3,1000,17)
        peak = max(abs(part["u_nm"][win]))
        base = np.median(part["n_rpm"][pre])
        rows.append(dict(record=name,event=int(num),anchor=part["anchor_k"][0]/HZ,
                         sign=int(np.sign(q)),amp=amp,rec=np.nan if i is None else d[obs][i]/HZ,
                         cmd=peak,cost=peak/amp,clip_ms=2*sum(part["clip"][win]),
                         pre=base,travel=max(abs(part["n_rpm"][win]-base))/amp))
    return rows


def by_event(rows):
    """事件号只在本组内唯一，不用列表位置代替身份。"""
    index = {}
    for row in rows:
        num = row.get("event")
        if (not isinstance(num,(int,np.integer)) or isinstance(num,bool)
                or num<=0 or num in index):
            raise ValueError("事件号必须是组内唯一的正整数")
        if row["sign"] not in (-1,1) or not (0 < row["amp"] < math.inf):
            raise ValueError("方向或幅值无效")
        index[int(num)] = row
    if not index:
        raise ValueError("事件组为空")
    return index


def matching(old,new,verbose=True):
    source, target = by_event(old), by_event(new)
    old = [source[i] for i in sorted(source)]
    new = [target[i] for i in sorted(target)]
    # 不放回。逐对较大幅值除以较小幅值，连乘与绝对对数和同序。
    scores = {}
    for trial in permutations(new,len(old)):
        if any(x["sign"]!=y["sign"] for x,y in zip(old,trial)):
            continue
        ratios = [Fraction(float(x["amp"]))/Fraction(float(y["amp"])) for x,y in zip(old,trial)]
        scores[tuple(y["event"] for y in trial)] = (
            math.prod(max(r,1/r) for r in ratios),
            math.fsum(abs(math.log(float(r))) for r in ratios))
    if not scores:
        raise ValueError("没有同向配对")
    best = min(x[0] for x in scores.values())
    result = []
    for ids,(value,score) in sorted(scores.items()):
        if value != best:
            continue
        # figure 是技术版图 6-2 的选图信息，不参与优化。
        pictured = sorted(source)==list(range(1,7)) and ids==(5,4,7,6,3,8)
        row = dict(figure=int(pictured),cost_log=score)
        for i,num in zip(sorted(source),ids):
            row[f"Dynamic_{i}_to_172"] = num
        for key in ("rec","cost","travel"):
            diff = [100*(target[num][key]/x[key]-1) for x,num in zip(old,ids)]
            for label,stat in zip(("min","median","max"),(min,np.median,max)):
                row[f"{key}_{label}_pct"] = stat(diff)
        result.append(row)
    if verbose:
        print("实验 12D 可行数、最小及下一代价", len(scores),math.log(float(best)),
              min((d for v,d in scores.values() if v>best),default=np.nan))
    return result


def compute(data):
    starts = {s:{h:origins(data[s],s,h) for h in (.08,.12,.16)} for s in NAMES}
    events = [event_row(data[s],s,j,starts[s]) for s in NAMES for j in range(4)]
    checks = [release(data[s],data[s+"_eq"],s,j,starts[s][.12][j])
              for s in NAMES for j in (1,3)]
    old,new = [push_rows(data[s],s) for s in ("Dynamic","172")]
    return dict(events=events,joint_grid=grid(data,starts),release_checks=checks,
                push=old+new,matches=matching(old,new))


# 12C。固定第十一章的测量与等待，只展开静止快慢组合。
GAINS = {"RF2": (.9628702410149612,5.224317089550924,1.5048087124904521,.00030365417299043436),
         "D50": (.9654175046545351,4.8363523031844124,1.4795050718450469,.0003342611605364439)}


def alpha(f):
    return -math.expm1(-2*math.pi*f*T)


def tick(z,law,learn,load):
    th,q,om,e,v,y,qm,used,pub,estimate,prev,filt,cmd,ref = z[:14]
    estimate += T*qm
    estimate += alpha(.6)*(y-estimate)
    c = math.tan(math.pi*8*T)
    filt = ((1-c)*filt+c*(qm+prev))/(1+c)
    absolute = used+qm
    inputs = np.array([estimate,qm,absolute])

    def branch(index,f):
        x,y2 = z[index:index+3], z[index+3:index+6]
        x1 = x+alpha(f)*(inputs-x)
        change = alpha(f)*(x1-y2)
        x2 = y2+change
        beta = x2[0]-(J*change[1]+W*change[2])/(G*T)
        return beta,[*x1,*x2]

    fast,fast_state = branch(14,2.)
    slow,slow_state = branch(20,.5)
    a,bt,bq,bw = GAINS[law]
    cmd = (a*cmd+bt*(estimate-ref)+bq*filt+bw*absolute
           +(1-a)*.85*G*(ref-fast))
    learn_state = []
    eta = 0.
    if learn:
        lp,eta = z[26:28]
        lp += alpha(.1)*(absolute-lp)
        eta += T*(-4.4e-6*lp-.1*eta)
        learn_state = [lp,eta]
    history = [th,q,pub,v,estimate,qm,filt,cmd,slow+eta]
    for u in (z[-1],cmd,cmd,cmd):
        x = move((th,q,om),u,H,d=load)
        ds = H*(om+x[2])/2-(x[0]-th)
        error = e+ds-H*v
        v += 150**2*H*error
        e = (1-300*H)*error
        th,q,om = x
    return np.array([th,q,om,e,v,*history,*fast_state,*slow_state,*learn_state,cmd])


def model(law,learn=True,pulse=None):
    """pulse 秒。None 表示稳态撤载。有限脉冲也只用局部线性模型。"""
    if pulse is not None:
        pulse = _seconds(pulse)
        steps = first_tick(pulse)
        if pulse <= 0 or steps/HZ != pulse:
            raise ValueError("载荷时长须为正且取整拍")
    size = 29 if learn else 27
    A = np.column_stack([tick(x,law,learn,0.) for x in np.eye(size)])
    b = tick(np.zeros(size),law,learn,.032)
    steady = np.linalg.solve(np.eye(size)-A,b)
    if pulse is None:
        x = steady
    else:
        x = np.zeros(size)
        for _ in range(steps):
            x = A@x+b
        np.testing.assert_allclose(x, steady-np.linalg.matrix_power(A,steps)@steady,
                                   rtol=1e-8,atol=2e-10)
    k = np.arange(30*HZ)
    speeds = np.empty((4,len(k)))
    for i in k:
        speeds[:,i] = np.array([x[2]-x[1],x[4],x[8],x[7]])/RPM
        x = A@x
    np.testing.assert_allclose(speeds[2:,1:],speeds[1:3,:-1],atol=1e-10)
    curves = np.array([decay(k,n,0) for n in speeds])
    root = max(np.linalg.eigvals(A),key=abs)
    print("实验 12C 控制律、持续学习、持载秒数（None 表示从稳态撤载）",law,learn,pulse,"增长率",math.log(abs(root))/T,
          "峰时",curves[:,1],"中段",curves[:,5]-curves[:,3])
    return k,speeds,curves


def verify(results,folder):
    """逐格按公开 CSV 的 9 位有效数字核对。空白仅接受缺失值。"""
    for name,rows in results.items():
        with (Path(folder)/f"ch06_{name}.csv").open(encoding="utf-8-sig",newline="") as f:
            expected = list(csv.DictReader(f))
        if len(rows)!=len(expected):
            raise ValueError(name+" 行数")
        worst = blanks = 0
        for i,(row,ref) in enumerate(zip(rows,expected),1):
            if row.keys()!=ref.keys():
                raise ValueError((name,"列名",row.keys() ^ ref.keys()))
            for key,x in row.items():
                if isinstance(x,str):
                    printed = x
                elif np.isnan(x):
                    printed = ""
                    blanks += 1
                else:
                    printed = format(x,".9g")
                    if ref[key]:
                        worst = max(worst,abs(x-float(ref[key])))
                if printed!=ref[key]:
                    raise AssertionError((name,i,key,x,ref[key]))
        print(name,len(rows),len(rows[0]),"空值",blanks,"最大舍入差",worst)


def boundary_tests(results):
    k = np.arange(-4, 8)
    assert list(k[window(k,0,.001,.005)]) == [1,2]
    assert list(k[window(k,0,-.0041,.0041)]) == [-2,-1,0,1,2]
    assert first_tick(2.006) == 1003
    for dtype in (int, np.int8, np.int16, np.int32, np.int64,
                  np.uint8, np.uint16, np.uint32, np.uint64):
        assert first_tick(dtype(70)) == 35000
        assert type(first_tick(dtype(5))) is int
    assert first_tick(np.int16(-70)) == -35000
    assert first_tick(np.uint64(2**64-1)) == (2**64-1)*HZ
    for dtype in (float, np.float16, np.float32, np.float64):
        for s in (dtype(-.25), dtype(.25), dtype(.004)):
            for value in (np.nextafter(s,dtype(-1)), s, np.nextafter(s,dtype(1))):
                j = first_tick(value)
                assert (j-1)/HZ < float(value) <= j/HZ
    a = dict(k=k, n_rpm=k*0., err_deg=k*0., qf_deg_s=k*0.)
    assert joint(a,0,hold=.0041)[:2] == (0.,.006)
    assert joint(a,0,hold=.004)[:2] == (0.,.004)
    assert dwell(np.arange(-100,101,dtype=np.int8),np.ones(201),150)==(0,150)
    assert dwell(np.arange(-22000,22001,dtype=np.int16),np.ones(44001),40000)==(0,40000)
    for dtype in (np.int8,np.int16,np.int32,np.int64,np.uint8,np.uint64):
        lo,hi = np.iinfo(dtype).min,np.iinfo(dtype).max
        k = np.array([lo,hi-2,hi-1,hi],dtype=dtype)
        assert dwell(k,[1]*4,2)==(1,3)
        assert dwell(k,[1]*4,hi-lo,hi-lo)==(0,3)
        assert window(k,k[1],0,1)==slice(1,4)
    assert dwell(np.array([-100,60,61,62],dtype=np.int8),np.ones(4),2)==(1,3)
    assert dwell([0.,1.,2.],[1]*3,2)==(0,2)
    assert dwell([0,1,2],[True,True,True],2)==(0,2)
    assert dwell([0,1,2,3,4],[1,0,1,1,1],2)==(2,4)
    assert dwell([0,1,2],[1.,1.,1.],2)==(0,2)
    old,new = [[x for x in results["push"] if x["record"]==s] for s in ("Dynamic","172")]
    rng = np.random.default_rng(172)
    for a,b in ((old[::-1],new[::-1]),(rng.permutation(old),rng.permutation(new))):
        for left,right in ((a,new),(old,b),(a,b)):
            assert matching(left,right,False)==results["matches"]
    sparse = [dict(x,event=x["event"]+10) for x in new]
    for row,ref in zip(matching(old,sparse,False),results["matches"]):
        for key in ("rec_median_pct","cost_median_pct","travel_median_pct"):
            assert row[key]==ref[key]
    invalid = [(dwell,([0,1,2],[1,x,1],2)) for x in (np.nan,np.inf,-np.inf,2,-1,.5)]
    invalid += [(first_tick,(v,)) for v in
                (True,np.bool_(False),None,"5",1j,np.nan,np.inf,-np.inf,np.float32(np.nan))]
    invalid += [(dwell,(k,[1]*len(k),2)) for k in
                ([0,2,1],[0,0],[0,.5],[0,np.nan],[0,np.inf],[0.,float(2**53)])]
    invalid.append((by_event,([],)))
    for group in (old,new):
        for num in (0,-1,1.5,True,"1",None,np.nan,group[1]["event"]):
            invalid.append((by_event,([dict(group[0],event=num),*group[1:]],)))
    for fn,args in invalid:
        try:
            fn(*args)
        except ValueError:
            continue
        raise AssertionError("非法事件号或驻留判据未被拒绝")
    print("排列、非连续编号和驻留边界通过")


def tests(data,results,models):
    boundary_tests(results)
    rf = data["RF2"]
    origin = origins(rf,"RF2")[1]
    assert joint(rf,origin,hold=np.int8(5))[:2] == (3.836,8.836)
    assert np.isnan(joint(rf,origin,hold=np.uint16(135))[:2]).all()
    assert len(rf["k"][window(rf["k"],origin,0,np.int16(70))]) == 32464
    assert dwell([0,25,50],[1,1,1],50)==(0,2)
    assert dwell([0,26,50],[1,1,1],50)==(None,None)
    assert dwell([0,1,2],[1,0,1],2)==(None,None)
    assert dwell([0,17,34],[1,1,1],34,17)==(0,2)
    assert dwell([0,18,34],[1,1,1],34,17)==(None,None)
    assert dwell([0,24,49,74,99,101],[True]*6,100)==(0,5)
    assert dwell([],[],100)==(None,None)
    assert np.isnan(decay(np.arange(12500),np.ones(12500),0)[3])
    assert np.isnan(decay(np.arange(20),np.ones(20),0)[3])
    a = data["D50a"]
    stats,off,u,seen,flags = memory(a,origins(a,"D50a")[0])
    assert (560,992,994,217) in plateaus(off,u)
    assert tuple(stats.values())==(200,378,17,8,400,1206,450)
    assert not np.any(flags[~seen])
    for field,n in (("mid_held",74),("tail_valid",596),("tail_held",0)):
        assert sum(r[field] for r in results["release_checks"])==n
    assert len(results["matches"])==2
    for item,dt in zip(models[:4],[1.394,1.154,1.448,1.178]):
        np.testing.assert_allclose(item[2][0,5]-item[2][0,3],dt)
    for fn,args in [(window,([1],0,1,0)),(model,("D50",True,-1)),
                    (dwell,([1,1],[1,1],10)),(origins,(a,"D50a",5))]:
        try:
            fn(*args)
        except ValueError:
            continue
        raise AssertionError("异常输入未拒绝")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=DATA,help="public-data 目录")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check",action="store_true",help="复算后核对五张表")
    group.add_argument("--plot",action="store_true",help="重绘正式图片")
    args = parser.parse_args()
    data = read_data(args.data)
    results = compute(data)
    print("实验 12A、实验 12B 记录、事件、起点、轮速峰、尾均值、中段、联合、原始速率联合")
    for r in results["events"]:
        print(r["record"],r["event"],*[round(float(r[key]),6) for key in
              ("origin_s","peak_rpm","tail_rpm","decay_s","rec_s","rec_raw_s")])
    for row in results["release_checks"]:
        print(row["record"],row["event"],"中段暂停、确认暂停、尾窗有效",
              row["mid_held"],row["stay_held"],row["tail_valid"])
    a = data["D50a"]
    stats,off,u,_,_ = memory(a,origins(a,"D50a")[0])
    print("实验 12C D50a",stats,plateaus(off,u))
    models = [model(law,learn,pulse) for learn,pulse in
              [(True,None),(False,None),(True,12.)] for law in GAINS]
    for row in results["matches"]:
        print("实验 12D",row)
    if args.check:
        tests(data,results,models)
        verify(results,args.data)
        print("实验 12A 至实验 12D 通过")
    else:
        if args.plot:
            import matplotlib
            matplotlib.use("Agg")
        from ch12_figures import draw
        draw(data,results,models,args.plot)


if __name__ == "__main__":
    main()
