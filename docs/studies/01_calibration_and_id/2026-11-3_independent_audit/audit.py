"""Independent identification audit. Raw inputs only; no historical fit inputs.

Run: python experiments/2026-11-3_independent_audit/audit.py
Requires numpy, matplotlib and scipy (optional local build/independent_audit_deps).
The decoder is reused only as a protocol reader; all estimates below are new.
"""
from pathlib import Path
import sys, io, json, re, hashlib, itertools

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'build/independent_audit_deps'))
sys.path.insert(0, str(ROOT / 'tools'))
import numpy as np
from scipy import linalg, optimize, stats
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from debug_binary import CaptureDecoder

FREQ = np.arange(1, 101) / 20
CHANNELS = ['d', 'q', 'theta', 'omega', 'u', 'iq', 'qf']
RNG = np.random.default_rng(20261103)


def pack(x):
    if isinstance(x, complex):
        return [x.real, x.imag]
    if isinstance(x, np.ndarray):
        return pack(x.tolist())
    if isinstance(x, (list, tuple)):
        return [pack(v) for v in x]
    if isinstance(x, dict):
        return {k: pack(v) for k, v in x.items()}
    if isinstance(x, np.generic):
        return pack(x.item())
    return x


def write(name, value):
    (OUT / name).write_text(json.dumps(pack(value), indent=2, ensure_ascii=False,
                                      allow_nan=False), encoding='utf-8')


def fields(lines, prefix):
    line = next((x for x in lines if x.startswith(prefix)), '')
    return dict(re.findall(r'(\w+)=([^ ]+)', line.strip()))


def load(path):
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    header = next(x for x in lines if x.startswith('tick,')).split(',')
    rows = [x for x in lines if x and x[0].isdigit()]
    a = np.loadtxt(io.StringIO('\n'.join(rows)), delimiter=',')
    d = dict(zip(header, a.T))
    sink = io.BytesIO()
    decoder = CaptureDecoder(sink)
    bh = hashlib.sha256()
    with path.with_suffix('.bin').open('rb') as handle:
        while b := handle.read(65536):
            bh.update(b)
            decoder.feed(b)
    decoded = sink.getvalue().decode().splitlines()
    assert [x for x in decoded if x and x[0].isdigit()] == rows, path
    meta_prefixes = ['# tuning ', '# motor_config ', '# identify ', '# identify_wave ', '# rate_filter ']
    for prefix in meta_prefixes:
        assert [x for x in lines if x.startswith(prefix)] == [x for x in decoded if x.startswith(prefix)], (path, prefix)
    valid = ((d['mode'] == 2) & (d['faults'] == 0) & ((d['flags'].astype(int) & 159) == 159))
    tuning = {k: float(v) for k, v in fields(lines, '# tuning ').items()}
    fm = fields(lines, '# rate_filter ')
    qf = d.get('rate_filtered_rad_s', d['rate_rad_s']) if fm.get('mode') == '2' else d['rate_rad_s']
    ys = np.column_stack([d.get('applied_nm', np.zeros(len(a))), d['rate_rad_s'],
                          d['roll_rad'], d['wheel_rpm']*np.pi/30+d['rate_rad_s'],
                          d['torque_cmd_nm'], d['iq_ma']*.001, qf])
    audit = dict(source=str(path.relative_to(ROOT)), samples=len(a), bin_csv_equal=True,
                 csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), bin_sha256=bh.hexdigest(),
                 quality=decoder.quality(), end=decoder.end, tuning=tuning, rate_filter=fm,
                 max_tick_gap=int(np.max(np.diff(d['tick']))), valid_balance_samples=int(valid.sum()))
    if valid.any():
        x = qf[valid] - d['rate_ref_rad_s'][valid]
        y = d.get('base_nm', d['torque_cmd_nm'])[valid]
        rp = (x@y)/(x@x)
        xr = d['roll_ref_rad'][valid] - d['roll_rad'][valid]
        yr = d['rate_ref_rad_s'][valid]
        ap = (xr@yr)/(xr@xr)
        xw = -ys[valid, 3]
        yw = d['roll_ref_rad'][valid] - tuning['upright_rad']
        sp = (xw@yw)/(xw@xw)
        audit['effective_gains'] = dict(rate=float(rp), roll=float(ap), speed=float(sp),
            rate_max_residual=float(np.max(abs(y-rp*x))),
            roll_max_residual=float(np.max(abs(yr-ap*xr))),
            speed_max_residual=float(np.max(abs(yw-sp*xw))),
            header_rate_max_residual=float(np.max(abs(y-tuning['rate_kp']*x))))
        audit['total_sum_max_error'] = float(np.max(abs(ys[valid,4]-y-ys[valid,0])))
    return lines, d, ys, valid, audit


def harmonic(t, y, frequencies=FREQ, trend=True):
    # Gram solve agrees with a QR solve checked in validate_numerics().
    tt = t - t.mean()
    ang = 2*np.pi*t[:, None]*np.asarray(frequencies)[None, :]
    nuisance = [np.ones(len(t))] + ([tt/20] if trend else [])
    X = np.column_stack(nuisance + [np.cos(ang), np.sin(ang)])
    b = linalg.solve(X.T@X, X.T@y, assume_a='pos')
    nf, nn = len(frequencies), len(nuisance)
    return b[nn:nn+nf] - 1j*b[nn+nf:nn+2*nf]


def complex_test(z, null=0j):
    """Exact Hotelling test under independent, identically Gaussian blocks.

    This conditional reference distribution is not a claim that blocks are IID.
    """
    z = np.asarray(z)
    n = len(z)
    x = np.column_stack([z.real, z.imag])
    v = x.mean(0) - np.array([complex(null).real, complex(null).imag])
    S = np.cov(x, rowvar=False, ddof=1)
    t2 = float(n*v@np.linalg.solve(S, v))
    fval = (n-2)*t2/(2*(n-1))
    crit = 2*(n-1)/(n-2)*stats.f.ppf(.95, 2, n-2)
    return dict(n=n, mean=complex(np.mean(z)), covariance_of_mean=S/n,
                T2=t2, p=float(stats.f.sf(fval, 2, n-2)),
                ellipse95_mahalanobis_radius_squared=float(crit),
                zero_in_95_ellipse=bool(t2<=crit))


def paired_log_ci(ratios):
    x = np.log(np.asarray(ratios))
    se = np.std(x, ddof=1)/np.sqrt(len(x))
    delta = stats.t.ppf(.975,len(x)-1)*se
    return dict(n=len(x), geometric_mean=float(np.exp(x.mean())),
                ci95=np.exp([x.mean()-delta,x.mean()+delta]),
                p=float(2*stats.t.sf(abs(x.mean()/se),len(x)-1)) if se else 0.)


def spectrum_high(ticks, y):
    n=512
    parts=np.split(np.arange(len(ticks)),np.flatnonzero(np.diff(ticks)!=1)+1)
    w=np.hanning(n)
    ff=np.fft.rfftfreq(n,.002)
    ps=[]
    for part in parts:
        for k in range(0,len(part)-n+1,n//2):
            seg=y[part[k:k+n]]
            seg=seg-seg.mean(axis=0)
            p=abs(np.fft.rfft(seg*w[:,None],axis=0))**2/(500*(w@w))
            p[1:-1]*=2
            ps.append(p)
    if not ps:
        return None
    p=np.mean(ps,axis=0)
    bands={f'{lo}-{hi}':np.sqrt(p[(ff>=lo)&(ff<=hi)].sum(0)*500/n)
           for lo,hi in [(20,30),(20,200),(50,200)]}
    hi=(ff>=20)&(ff<=30)
    return dict(windows=len(ps), bands=bands, peak_bin=float(ff[hi][np.argmax(p[hi,0])]))


def windows(lines,d,y,valid):
    ident=fields(lines,'# identify ')
    wave=fields(lines,'# identify_wave ')
    if not wave or not ident or not np.any(d['run_id']>0):
        return None
    profile=int(ident['profile'])
    if profile<5:
        return None
    t=d['ident_tick']*.002
    valid=valid & (d['run_id']>0) & np.isin(d['ident_phase'],[2,3,4])
    if d['ident_phase'][-1]!=5:
        return None
    freqs=np.array([int(x) for x in wave['bins'].split(',')])/20
    if profile>=17:
        starts=[40.,60.,122.,142.]
        backgrounds=[0.,82.,164.]
        order=wave['order']
        labels=[order[0],order[0],order[1],order[1]]
    else:
        starts=(10+20*np.arange(1,int(wave['cycles']))).tolist()
        backgrounds=[]
        labels=['steady']*len(starts)
    entries=[]
    for start,label in list(zip(starts,labels))+[(s,'background') for s in backgrounds]:
        mask=valid&(t>=start)&(t<start+20)
        assert mask.sum()>=9900,(profile,start,mask.sum())
        c=harmonic(t[mask],y[mask])
        c0=harmonic(t[mask],y[mask],trend=False)
        cs=harmonic(t[mask],y[mask],frequencies=freqs)
        ix=np.rint(freqs*20).astype(int)-1
        bands=(FREQ>=.3)&(FREQ<=1)
        bands_without=bands.copy();bands_without[ix]=False
        h=c[ix]/c[ix,0,None] if label!='background' else None
        entry=dict(start=start,label=label,n=int(mask.sum()),coef=c[ix],
            no_trend_coef=c0[ix],sparse_coef=cs,H=h,
            band_q_rms=float(np.sqrt(np.sum(abs(c[bands,1])**2)/2)),
            band_q_without_tone_rms=float(np.sqrt(np.sum(abs(c[bands_without,1])**2)/2)),
            band_q_rms_no_trend=float(np.sqrt(np.sum(abs(c0[bands,1])**2)/2)),
            mean_wheel_rpm=float(np.mean(d['wheel_rpm'][mask])),
            q_low_spectrum=c[:,1],u_low_spectrum=c[:,4])
        entries.append(entry)
    return dict(profile=profile,frequencies=freqs,windows=entries)


def body(p, f, kind='lag'):
    s=2j*np.pi*np.asarray(f)
    g,j=p[:2]
    den=g-j*s*s
    if kind=='lag': den=den*(1+p[2]*s)
    ans=s/den
    if kind=='delay': ans=ans*np.exp(-p[2]*s)
    return ans


def wheel(p,f,kind='lag'):
    s=2j*np.pi*np.asarray(f)
    den=p[0]*s
    if kind=='lag':den=den*(1+p[1]*s)
    ans=1/den
    if kind=='delay':ans=ans*np.exp(-p[1]*s)
    return ans


def fit_model(points,which,kind='lag',initial=None):
    f=np.array([p['f'] for p in points])
    iu=4;iy=1 if which=='body' else 3
    h=np.array([p['H'] for p in points])
    u=h[:,iu];v=h[:,iy]
    scale=np.array([p['rms'][iy] for p in points])
    fun=body if which=='body' else wheel
    if initial is None:
        # Data-only initialization: the imaginary inverse response gives inertia/gravity.
        s=2j*np.pi*f;obs=v/u
        if which=='body':
            X=np.column_stack([1/s,-s]);bb=np.linalg.lstsq(np.vstack([X.real,X.imag]),np.r_[(1/obs).real,(1/obs).imag],rcond=None)[0]
        else:
            bb=np.array([np.median((1/obs).imag/s.imag)])
        bb=np.maximum(abs(bb),np.finfo(float).eps)
        if kind!='ideal':
            # Signed phase lag relative to the ideal response, clipped only for initialization.
            delay=-np.median(np.angle(obs/fun(bb,f,'ideal'))/(2*np.pi*f))
            bb=np.r_[bb,max(delay,.002/10)]
        initial=bb
    def residual(lp):
        p=np.exp(lp)
        e=(v-fun(p,f,kind)*u)/scale
        return np.r_[e.real,e.imag]
    opt=optimize.least_squares(residual,np.log(initial),max_nfev=500)
    pars=np.exp(opt.x)
    sv=np.linalg.svd(opt.jac,compute_uv=False)
    return dict(parameters=pars,loss=float(np.sum(opt.fun**2)),success=bool(opt.success),
                jacobian_condition=float(sv[0]/sv[-1]),prediction=fun(pars,f,kind))


def get_points(records,names=None):
    out=[]
    for name,r in records.items():
        if names is not None and name not in names:continue
        ws=[w for w in r['windows'] if w['label']!='background']
        hp=np.stack([w['H'] for w in ws])
        for i,f in enumerate(r['frequencies']):
            h=hp[:,i,:]
            out.append(dict(record=name,f=f,H=h.mean(0),period_H=h,
                            rms=np.sqrt(np.mean(abs(h)**2,axis=0))))
    return out


def validate_numerics():
    t=np.arange(10000)*.002
    t=np.delete(t,[135,2001,7770])
    f=.55; h=1.3-2.1j
    y=(h.real*np.cos(2*np.pi*f*t)-h.imag*np.sin(2*np.pi*f*t)+.2*t+4)[:,None]
    fitted=harmonic(t,y)[10,0]
    error=float(abs(fitted-h))
    assert error<1e-10,error
    return dict(known_harmonic_with_gaps_error=error)


def main():
    inventory=[]
    for p in sorted((ROOT/'experiments').glob('*/raw/*.csv')):
        head=[]
        with p.open(encoding='utf-8-sig') as file:
            for _,line in zip(range(12),file):head.append(line.strip())
        inventory.append(dict(path=str(p.relative_to(ROOT)),bytes=p.stat().st_size,
            binary=p.with_suffix('.bin').exists(),identify=fields(head,'# identify '),
            tuning=fields(head,'# tuning ')))
    write('inventory.json',inventory)
    selected=['2026-11-1_multisine','2026-11-2_three_tone','2026-11-2_rate_filter',
              '2026-11-3_phase_blocks','2026-11-3_damping_baseline']
    audits=[];records={};baselines={}
    for batch in selected:
        for path in sorted((ROOT/'experiments'/batch/'raw').glob('*.csv')):
            print('RAW',batch,path.stem,flush=True)
            lines,d,y,valid,audit=load(path)
            name=batch+'/'+path.stem
            r=windows(lines,d,y,valid) if audit['quality']['normal_end'] else None
            if r:
                r.update(tuning=audit['tuning'],effective_gains=audit.get('effective_gains'),
                         rate_filter=audit['rate_filter'])
                records[name]=r
            if batch=='2026-11-3_damping_baseline':
                tt=(d['tick']-d['tick'][np.flatnonzero(valid)[0]])*.002
                rows=[]
                for start in np.arange(20,200,20):
                    m=valid&(tt>=start)&(tt<start+20)
                    c=harmonic(tt[m],y[m])
                    low=(FREQ>=.15)&(FREQ<=3)
                    hi=spectrum_high(d['tick'][m],y[m][:,[1,4,5]])
                    rows.append(dict(start=start,n=int(m.sum()),
                        low_q_rms=float(np.sqrt(np.sum(abs(c[low,1])**2)/2)),
                        high=hi,mean_wheel_rpm=float(d['wheel_rpm'][m].mean())))
                baselines[path.stem]=dict(windows=rows,gains=audit['effective_gains'])
            audits.append(audit)
            write('raw_audit.json',audits)
            write('harmonics.json',records)
            write('baselines.json',baselines)
    write('numerics.json',validate_numerics())
    print('EXTRACTION DONE',len(audits),len(records),flush=True)


if __name__=='__main__':main()
