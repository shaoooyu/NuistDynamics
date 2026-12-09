"""Read-only CSV/BIN audit and 30 -> 40 rpm analysis. Re-run with bundled Python.

Angles are observer output; torque is commanded nominal Nm. Phase is integrated
rear feedback-shaft speed, not a measured mechanical encoder index. Window
ranges describe sensitivity within ONE trial, not population confidence limits.
"""
from pathlib import Path
import sys, json, io, hashlib, importlib.util
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DATA = HERE.parent
sys.path.insert(0, str(ROOT / 'tools'))
spec = importlib.util.spec_from_file_location('prior_moving_analysis', ROOT / 'experiments/2026-11-19_moving_reference_on/analysis/analyze_moving_on.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)
DEG = 180 / np.pi
RPM = 30 / np.pi
STEM = '20261120_111745_108874_P1_on_20_30_20_a51499'
STREAMS = ('main', 'motion', 'slow', 'events', 'bias', 'periodic')

def load(p):
    return dict(path=p, **{k: prior.read(p if k == 'main' else p.with_suffix('.'+k+'.csv')) for k in STREAMS})

def audit(x):
    from debug_binary import CaptureDecoder
    sinks = [io.BytesIO() for _ in STREAMS]
    dec = CaptureDecoder(sinks[0], moving=True, motion_file=sinks[1], slow_file=sinks[2], event_file=sinks[3], bias_file=sinks[4], periodic_file=sinks[5])
    source = x['path'].with_suffix('.bin')
    with source.open('rb') as f:
        while chunk := f.read(65536):
            dec.feed(chunk)
    comparisons = {}
    for k, sink in zip(STREAMS, sinks):
        rec = pd.read_csv(io.BytesIO(sink.getvalue()), comment='#')
        raw = x[k].drop(columns=['t'])
        if rec.equals(raw):
            comparisons[k] = dict(equal=True, rows=len(raw))
        else:
            # All schemas have unique ticks per stream, including these events.
            assert rec.tick.is_unique and raw.tick.is_unique, k
            a, b = rec.set_index('tick'), raw.set_index('tick')
            common = a.index.intersection(b.index)
            assert a.loc[common].equals(b.loc[common]), k + ': shared values differ'
            comparisons[k] = dict(equal=False, raw_rows=len(raw), decoded_rows=len(rec),
                                  only_in_bin=a.index.difference(b.index).tolist(), only_in_csv=b.index.difference(a.index).tolist())
    saved = json.loads(x['path'].with_suffix('.quality.json').read_text())
    q = dec.quality()
    return dict(streams=comparisons, quality=q, end=dec.end,
                saved_quality_differences={k:dict(saved=saved.get(k), decoded=v) for k,v in q.items() if saved.get(k)!=v},
                hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in DATA.glob(x['path'].stem+'.*')})

def part(d, lo, hi):
    return d[(d.t >= lo) & (d.t < hi)]

def stats(x, lo, hi):
    out = prior.stats(x, lo, hi)
    b = part(x['bias'], lo, hi)
    s = part(x['slow'], lo, hi)
    d = part(x['main'], lo, hi)
    valid = b[(b['flags'].astype(int) & 4)!=0]
    out['bias_mean_rpm'] = float(valid.mean_rad_s.mean()*RPM) if len(valid) else None
    out['slow_slew_pct'] = float(np.mean((s.slow_flags.astype(int)&256)!=0)*100)
    out['slow_limit_pct'] = float(np.mean((s.slow_flags.astype(int)&128)!=0)*100)
    out['wheel_abs_p95_rpm'] = float(np.quantile(abs(d.wheel_rpm), .95))
    out['fault_nonzero_samples'] = int((d.faults!=0).sum())
    m=part(x['motion'],lo,hi)
    if not ((m['flags'].astype(int)&8)!=0).any():
        out['rear_rpm']['error_p95']=None  # retained target while output off is not tracking error
    return out

def phase_data(x, lo, hi):
    d = part(x['main'], lo, hi).iloc[::5]
    m = part(x['motion'], lo-.1, hi+.1)
    t = d.t.to_numpy()
    mt = m.t.to_numpy()
    rpm = m.rear_actual_rpm.to_numpy()
    turns = np.r_[0, np.cumsum((rpm[1:]+rpm[:-1])*.5*np.diff(mt)/60)]
    phase = np.interp(t, mt, turns)*2*np.pi
    X = np.column_stack([fn(o*phase) for o in (.5,1,1.5,2) for fn in (np.sin,np.cos)])
    return d, t, X

def detrend(t, y):
    X = np.column_stack([np.ones(len(t)), t-t.mean()])
    return y-X@np.linalg.lstsq(X,y,rcond=None)[0]

def holdout(x, lo, split, hi):
    d,t,X = phase_data(x,lo,hi)
    train=t<split
    out=dict(window=[lo,split,hi], method='fit train DC+trend+orders; evaluate detrended held-out output, no coefficient refit')
    for col,k in [('observer_estimate_rad',DEG),('rate_filtered_rad_s',DEG),('torque_cmd_nm',1)]:
        y=d[col].to_numpy()*k
        full=np.column_stack([np.ones(len(t)),t-t.mean(),X])
        c=np.linalg.lstsq(full[train],y[train],rcond=None)[0]
        pred=X[~train]@c[2:]
        yd=detrend(t[~train], y[~train]); pd_=detrend(t[~train],pred)
        out[col]=dict(explained=float(1-np.sum((yd-pd_)**2)/np.sum(yd**2)),
                      relative_rmse=float(np.sqrt(np.sum((yd-pd_)**2)/np.sum(yd**2))),
                      correlation=float(np.corrcoef(yd,pd_)[0,1]))
    return out

def spectrum(x, lo, hi):
    d=part(x['main'],lo,hi).iloc[::10]
    t=d.t.to_numpy(); y=d.observer_estimate_rad.to_numpy()*DEG
    grid=np.linspace(.1,.6,1001)
    errors=[]
    for f in grid:
        X=np.column_stack([np.ones(len(t)),t-t.mean(),np.sin(2*np.pi*f*t),np.cos(2*np.pi*f*t)])
        errors.append(np.sum((y-X@np.linalg.lstsq(X,y,rcond=None)[0])**2))
    return dict(window=[lo,hi], sine_peak_hz=float(grid[np.argmin(errors)]),
                expected_half_order_hz=float(part(x['motion'],lo,hi).rear_actual_rpm.mean()/120), resolution_scale_hz=1/(hi-lo))

def plot(x):
    sys.path.insert(0,str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d=x['main']; d=d[d['mode']==2].iloc[::5]
    m,s,b,p=[x[k] for k in ('motion','slow','bias','periodic')]
    fig,axs=plt.subplots(6,1,figsize=(13,14),sharex=True,layout='constrained')
    axs[0].plot(m.t,m.rear_target_rpm,label='Target'); axs[0].plot(m.t,m.rear_actual_rpm,label='Measured',lw=.7)
    axs[1].plot(d.t,d.observer_estimate_rad*DEG,lw=.8)
    axs[2].plot(d.t,d.wheel_rpm,lw=.7,label='Instantaneous')
    good=(b['flags'].astype(int)&4)!=0
    axs[2].plot(b.t,b.mean_rad_s.where(good)*RPM,lw=2,label='Valid two-turn mean')
    axs[3].plot(s.t,s.slow_applied_rad*DEG,label='Applied reference')
    axs[3].axhline(.2,color='grey',ls=':');axs[3].axhline(-.2,color='grey',ls=':')
    axs[4].plot(d.t,d.rate_filtered_rad_s*DEG,lw=.7)
    full=x['main']; bal=full[full['mode']==2]
    axs[5].plot(bal.t,(bal.torque_cmd_nm-bal.base_nm-bal.applied_nm)*1000,lw=.9,label='Full-rate applied periodic torque')
    for ax,lab in zip(axs,['Rear shaft (rpm)','Observer (deg)','Flywheel (rpm)','Slow reference (deg)','Filtered rate (deg/s)','Periodic (mNm)']):
        ax.set_ylabel(lab);ax.grid(alpha=.25)
        ax.axvspan(47.634,62.732,color='blue',alpha=.07)
        ax.axvspan(62.732,90.864,color='orange',alpha=.12)
        for tt in (47.634,62.732,90.864): ax.axvline(tt,color='grey',ls='--',lw=.7)
    for i in (0,2,3,5):axs[i].legend(loc='upper right',fontsize=8)
    axs[0].set_title('11:17:45 run: stationary -> 30 rpm -> 40 rpm -> rear stop\nBlue: 30 rpm; orange: 40 rpm (periodic controller unsupported / output zero)')
    axs[-1].set_xlabel('Capture time (s)')
    fig.savefig(HERE/'good_30_40_diagnostics.png',dpi=140)
    plt.close(fig)

def main():
    paths=[p for p in sorted(DATA.glob('*.csv')) if p.stem.count('.')==0]
    inventory=[]; full=None
    for p in paths:
        if p.stat().st_size<1000:
            inventory.append(dict(file=p.name, excluded='zero sample startup'));continue
        x=load(p);d=x['main'];m=x['motion'];q=json.loads(p.with_suffix('.quality.json').read_text())
        bal=d[d['mode']==2]
        u=bal.torque_cmd_nm-bal.base_nm-bal.applied_nm
        record=dict(file=p.name, duration_s=float(d.t.iloc[-1]), samples=len(d),
                    target_runs=prior.runs(m.t,m.rear_target_rpm.fillna(-999)), normal_end=q['normal_end'],
                    missing_ticks=q['sample_tick_gaps'], periodic_nonzero_samples=int((abs(u)>1e-7).sum()),
                    periodic_peak_nm=float(abs(u).max()), diagnostic=q.get('rear_commands',[]))
        if p.stem==STEM:
            full=x;record['audit']=audit(x)
        inventory.append(record)
    x=full;assert x is not None
    windows={'stationary_before':[30,45], 'rpm30':[54.2,62.7], 'rpm40':[67,90],
             'rpm40_early':[67,73], 'rpm40_late':[84,90], 'stop_transition':[90.864,95],
             'stationary_after':[100,148], 'stationary_final':[135,148]}
    metrics={k:stats(x,*v) for k,v in windows.items()}
    sensitivity={
        'rpm30':[stats(x,a,b) for a,b in [(54.2,62.7),(55,62.7),(55,62),(56,62.7)]],
        'rpm40':[stats(x,a,a+15) for a in (67,70,73,75)]}
    bias_change=[]
    for width in (4,6,8):
        early=stats(x,67,67+width)['bias_mean_rpm']
        late=stats(x,90-width,90)['bias_mean_rpm']
        bias_change.append(dict(width_s=width,early_rpm=early,late_rpm=late,
                                absolute_reduction_pct=100*(1-abs(late)/abs(early))))
    orders={k:prior.order_fit(x,*windows[k]) for k in ('rpm30','rpm40','rpm40_early','rpm40_late')}
    d=x['main'];bal=d[d['mode']==2];u=bal.torque_cmd_nm-bal.base_nm-bal.applied_nm
    nz=abs(u)>1e-7;p=x['periodic']
    ix=np.flatnonzero(p.cycles.diff().fillna(0).to_numpy()!=0)
    periodic=dict(nonzero_received_samples=int(nz.sum()), recorded_nonzero_s=float(nz.sum()*.002),
                  first_s=float(bal.t[nz].min()), last_s=float(bal.t[nz].max()),
                  peak_nm=float(abs(u).max()), peak_fraction_of_limit=float(abs(u).max()/.03),
                  rms_30_nm=float(np.sqrt(np.mean(u[(bal.t>=47.634)&(bal.t<62.732)]**2))),
                  max_40_nm=float(abs(u[(bal.t>=62.732)&(bal.t<90.864)]).max()),
                  cycles=p.iloc[ix][['t','cycles','prediction_error_ratio','flags']].to_dict('records'),
                  ready_snapshot_count=int(((p['flags'].astype(int)&8)!=0).sum()))
    merged=bal[['tick','torque_cmd_nm','base_nm','applied_nm']].merge(p[['tick','applied_nm']],on='tick',suffixes=('_ident','_periodic'))
    periodic['same_tick_main_side_max_abs_diff_nm']=float(abs(merged.torque_cmd_nm-merged.base_nm-merged.applied_nm_ident-merged.applied_nm_periodic).max())
    results=dict(source=STEM, inventory=inventory, metrics=metrics,sensitivity=sensitivity,
                 bias_window_sensitivity=bias_change,
                 orders=orders, periodic=periodic, holdout40=holdout(x,67,78.5,90),
                 spectra={k:spectrum(x,*windows[k]) for k in ('rpm30','rpm40')})
    # Finite native scalars only; no non-standard NaN JSON constants.
    def clean(obj):
        if isinstance(obj,dict):return {k:clean(v) for k,v in obj.items()}
        if isinstance(obj,list):return [clean(v) for v in obj]
        if isinstance(obj,float) and not np.isfinite(obj):return None
        return obj
    (HERE/'good_30_40_results.json').write_text(json.dumps(clean(results),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    plot(x)
    print(json.dumps(clean({k:results[k] for k in ('metrics','periodic','orders','holdout40','spectra')}),ensure_ascii=False,indent=2))

if __name__=='__main__':
    main()
