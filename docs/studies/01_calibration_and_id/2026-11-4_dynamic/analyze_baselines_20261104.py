"""Compare K100 static, same-controller shadow repeat and active dynamic baseline.

Preserve earlier 20..140/200 s static comparisons. New short records are
compared at the common complete 20..100 s interval, with two 60 s sensitivities.
No interpolation or inference of an excitation FRF from baseline PSD.
"""
from pathlib import Path
import importlib.util
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
OLD=BASE.parent/'2026-11-3_joint_gain'
OUT=BASE/'analysis/baselines_20261104'
spec=importlib.util.spec_from_file_location('validation',OLD/'analyze_validation_20261104.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
from analyze_dynamic_feedback import audit_arrays


def read(p): return json.loads(p.read_text(encoding='utf-8'))
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def rms(x): return float(np.sqrt(np.mean(np.square(x))))


def lows(d,t,valid,finish):
    rows=[]; frequencies=np.arange(1,101)/20
    for start in range(20,finish,20):
        mask=valid&(t>=start)&(t<start+20)
        if mask.sum()<9900: raise ValueError('Incomplete low-frequency window')
        c=v.fourier_fit(t[mask],np.column_stack([d[k][mask]*s for k,s in v.bm.SCALES.items()]))
        bands={}
        for lo,hi in [(.15,3),(.3,1)]:
            b=(frequencies>=lo)&(frequencies<=hi)
            bands[f'{lo}-{hi}']={k:float(np.sqrt(np.sum(abs(c[b,j])**2)/2)) for j,k in enumerate(v.bm.KEYS)}
        b=(frequencies>=.15)&(frequencies<=3);j=v.bm.KEYS.index('rate_rad_s')
        rows.append(dict(start_s=start,samples=int(mask.sum()),bands=bands,
            peak_hz=float(frequencies[b][np.argmax(abs(c[b,j]))]),
            spectrum_peak_deg_s=abs(c[:,j]).tolist(),stats=v.bm.window_stats(d,mask)))
    return rows


def metrics(d,t,valid,windows,lo,hi):
    mask=valid&(t>=lo)&(t<hi)
    selected=[w for w in windows if lo<=w['start_s']<hi]
    stats=v.bm.window_stats(d,mask); high=v.bm.hf_metrics(d,mask)
    low={k:rms([w['bands']['0.15-3'][k] for w in selected]) for k in v.bm.KEYS}
    return dict(low_q=low['rate_rad_s'],low_roll=low['roll_rad'],roll_std=stats['roll_rad']['std'],
        total_q_std=stats['rate_rad_s']['std'],high_q=high['bands']['20-200']['rms']['rate_rad_s'],
        high20_30_q=high['bands']['20-30']['rms']['rate_rad_s'],
        floor50_200_q=high['bands']['50-200']['rms']['rate_rad_s'],iq_rms=stats['iq_ma']['rms'],
        torque_rms=stats['torque_cmd_nm']['rms'],mean_rpm=stats['wheel_rpm']['mean'],
        mean_roll_deg=stats['roll_rad']['mean'],mean_vbus_V=float(np.mean(d['vbus_mv'][mask]))*.001,
        max_abs_nm=stats['torque_cmd_nm']['peak_abs'],samples=int(mask.sum()),high=high,stats=stats)


def ratios(new,old):
    names=['low_q','low_roll','roll_std','total_q_std','high_q','high20_30_q','floor50_200_q','iq_rms','torque_rms']
    r={k:new[k]/old[k] for k in names}
    return dict(ratios=r,opposite_run_bias_to_reverse={k:abs(x-1)/(x+1) for k,x in r.items()},
        assumed_5pct_run_factor_range={k:[x*.95/1.05,x*1.05/.95] for k,x in r.items()})


def long_metrics(row,window):
    m=v.baseline_metrics(row,window)
    m['low_roll']=row[window+'_low']['0.15-3']['roll_rad']
    m['total_q_std']=row[window+'_stats']['rate_rad_s']['std']
    m['torque_rms']=row[window+'_stats']['torque_cmd_nm']['rms']
    return m


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    raw={'K100_static_V35':OLD/'raw/K100_static_V35.csv',
         'K100_shadow':BASE/'K100_shadow.csv','DYN100_baseline':BASE/'DYN100_baseline.csv'}
    frozen_paths=[OLD/'analysis/comparison.json',OLD/'analysis/validation_20261104/baseline/comparison.json',
        OLD/'analysis/static_dynamic_k100_20261104/results.json',
        ROOT/'docs/research/model_ensemble_20261102/model_members.npz']
    source_paths=frozen_paths+[p.with_suffix(ext) for p in raw.values() for ext in ('.csv','.bin','.quality.json')]
    hashes={str(p.resolve()):sha(p) for p in source_paths}
    prior={r['name']:r for r in read(frozen_paths[0])['records']}
    prior.update({r['name']:r for r in read(frozen_paths[1])['records']})
    static_cache=read(OLD/'analysis/K100_static_20261104/baseline/comparison.json')['records'][0]
    static_audit=read(OLD/'analysis/K100_static_20261104/audit.json')
    assert static_audit['csv_sha256']==sha(raw['K100_static_V35'])
    records={}; datasets={}
    for name,path in raw.items():
        lines,d,quality,end=v.load_audited(path)
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
        ids=np.flatnonzero(valid);t=(d['tick']-d['tick'][ids[0]])*.002
        if np.any(d['run_id']!=0) or np.any(d['applied_nm']!=0) or np.any(d['requested_nm']!=0):
            raise ValueError('Expected no-injection baseline')
        if np.any(d['mode'][ids[0]:ids[-1]+1]!=2) or t[ids[-1]]<100:
            raise ValueError('Common comparison interval is unavailable')
        tu={k:float(x) for k,x in v.fields(next(x for x in lines if x.startswith('# tuning '))).items()}
        dynamic=audit_arrays(lines,d) if 'dynamic_flags' in d else None
        windows=static_cache['low_windows'] if name=='K100_static_V35' else lows(d,t,valid,100)
        hf=[]
        for start in range(0,int(t[ids[-1]])-4,5):
            mask=valid&(t>=start)&(t<start+5)
            hf.append(dict(start_s=start,metrics=v.bm.hf_metrics(d,mask),stats=v.bm.window_stats(d,mask)))
        m={f'{lo}-{hi}':metrics(d,t,valid,windows,lo,hi) for lo,hi in [(20,100),(20,80),(40,100)]}
        rec=dict(source=str(path.resolve()),quality=quality,end=end,tuning=tu,dynamic_audit=dynamic,
            effective_controller='dynamic K100/W0.0036414' if name=='DYN100_baseline' else 'static K100.0025/R8.5/V35',
            start_balance_from_record_s=float((d['tick'][ids[0]]-1)*.002),balance_duration_s=float(t[ids[-1]]),
            fault_samples=int(np.count_nonzero(d['faults'])),command_limit_samples=int(np.count_nonzero(abs(d['base_nm'][valid])>=tu['rate_limit_nm']*.999)),
            low_windows=windows,high_windows=hf,metrics=m,max_abs_rpm=float(np.max(abs(d['wheel_rpm'][valid]))),
            max_abs_nm=float(np.max(abs(d['torque_cmd_nm'][valid]))),
            wheel_slope_20_100_rpm_s=float(np.polyfit(t[valid&(t>=20)&(t<100)],d['wheel_rpm'][valid&(t>=20)&(t<100)],1)[0]))
        if dynamic:
            mask=valid&(t>=20)&(t<100)
            rec['same_trajectory_candidate']=dict(actual_rms_nm=rms(d['base_nm'][mask]),
                nominal_clipped_rms_nm=rms(np.clip(d['nominal_raw_nm'][mask],-tu['rate_limit_nm'],tu['rate_limit_nm'])),
                candidate_rms_nm=rms(d['dynamic_shadow_nm'][mask]),delta_rms_nm=rms(d['dynamic_added_nm'][mask]),
                delta_mean_nm=float(np.mean(d['dynamic_added_nm'][mask])),
                delta_abs_peak_nm=float(np.max(abs(d['dynamic_added_nm'][mask]))))
        records[name]=rec; datasets[name]=(d,t,valid)
        print(name,json.dumps(m['20-100']|{'high':None,'stats':None}),flush=True)
    short={}
    for new,old in [('K100_shadow','K100_static_V35'),('DYN100_baseline','K100_shadow'),('DYN100_baseline','K100_static_V35')]:
        short[f'{new}_over_{old}']={w:ratios(records[new]['metrics'][w],records[old]['metrics'][w]) for w in ['20-100','20-80','40-100']}
    long={};all_rows=prior|{'K100_static_V35':static_cache}
    for label,reference in prior.items():
        long[label]={w:ratios(long_metrics(static_cache,w),long_metrics(reference,w)) for w in ['primary','sensitivity']}
    windows60=[]
    for start in range(20,141,20):
        rows=[r for r in static_cache['low_windows'] if start<=r['start_s']<start+60]
        windows60.append(dict(start_s=start,low_q=rms([r['bands']['0.15-3']['rate_rad_s'] for r in rows])))
    ranking={w:{k:[n for n,r in sorted(all_rows.items(),key=lambda x:long_metrics(x[1],w)[k])]
        for k in ['low_q','roll_std','high_q','iq_rms']} for w in ['primary','sensitivity']}
    predictions=read(frozen_paths[2])
    model_candidate=next(c for c in predictions['candidates'] if c['name']=='dynamic_K100_fixed_W')
    result=dict(operator_confirmation='User confirmed static run untouched, then shadow -> on baseline; no contact or mechanical/motor/IMU changes.',
        raw_and_frozen_hashes=hashes,static_audit=static_audit,static_long_record=static_cache,
        static_long_comparisons=long,static_windows60=windows60,ranking=ranking,
        common_interval_s=[20,100],sensitivity_intervals_s=[[20,80],[40,100]],
        records=records,short_comparisons=short,frozen_dynamic_prediction=model_candidate,
        methods=['First valid BALANCE defines t=0; original ticks, no interpolation.',
            'Low band: 20 s Fourier least squares, intercept+linear trend+0.05..5 Hz. RMS power sum over 0.15..3 Hz.',
            'High band: 512-point Hann Welch, only contiguous valid samples; no padded gaps.',
            'Short 120 s recordings cannot validate the old 20..140/200 s windows; compare all three at 20..100 s.',
            'Same-gain static/shadow are two operating-point observations, not enough to estimate a reliable population confidence interval.',
            'No baseline PSD is used as an excitation FRF or to identify physical COM.'],
        previous_sources_unchanged=all(sha(Path(p))==h for p,h in hashes.items()))
    assert result['previous_sources_unchanged']
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(13,8.2),layout='constrained')
    labels={'K100_static_V35':'K100 static (old firmware)','K100_shadow':'K100 static (shadow mode)','DYN100_baseline':'K100 dynamic ON'}
    for name,rec in records.items():
        ws=[w for w in rec['low_windows'] if w['start_s']<100]
        hs=[w for w in rec['high_windows'] if 20<=w['start_s']<100]
        axes[0,0].plot([w['start_s']+10 for w in ws],[w['bands']['0.15-3']['rate_rad_s'] for w in ws],'.-',label=labels[name])
        axes[0,1].plot([w['start_s']+2.5 for w in hs],[w['metrics']['bands']['20-200']['rms']['rate_rad_s'] for w in hs],'.-',label=labels[name])
        axes[1,0].plot([w['start_s']+2.5 for w in hs],[w['stats']['iq_ma']['rms'] for w in hs],'.-',label=labels[name])
        axes[1,1].plot([w['start_s']+2.5 for w in hs],[w['stats']['wheel_rpm']['mean'] for w in hs],'.-',label=labels[name])
    for ax,title,ylabel in zip(axes.flat,['Low-frequency body motion','High-frequency body motion','Measured current','Wheel operating point'],
        ['0.15-3 Hz gyro RMS (deg/s)','20-200 Hz gyro RMS (deg/s)','Iq RMS (A)','Mean wheel speed (rpm)']):
        ax.set_title(title);ax.set_ylabel(ylabel);ax.set_xlabel('Seconds from first valid BALANCE');ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle('Common 20-100 s baseline comparison; shadow still drives the static controller')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print(json.dumps({pair:{w:r['ratios'] for w,r in comparisons.items()} for pair,comparisons in short.items()},indent=2),flush=True)


if __name__=='__main__':main()
