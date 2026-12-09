"""Two ON-only 30 rpm repeats: read-only audit, activation, waveform and drift.

Run after analyze_good_30_40.py is present. No firmware or raw capture writes.
"""
from pathlib import Path
import sys, json, re
import numpy as np
import pandas as pd
import analyze_good_30_40 as common

HERE=Path(__file__).resolve().parent
DATA=HERE.parent
ROOT=HERE.parents[2]
DEG=180/np.pi
RPM=30/np.pi
STEMS=['20261120_120037_957859_on_30_d7f68d',
       '20261120_120427_252312_on_30_1bed81']

def subsection(d,lo,hi):return d[(d.t>=lo)&(d.t<hi)]

def periodic_metrics(x,lo,hi):
    a=subsection(x['main'],lo,hi)
    a=a[(a['mode']==2)&(a.faults==0)]
    p=subsection(x['periodic'],lo,hi)
    u=(a.torque_cmd_nm-a.base_nm-a.applied_nm).to_numpy()
    q=a.rate_filtered_rad_s.to_numpy()
    raw=a.rate_rad_s.to_numpy()
    nz=abs(u)>1e-7
    flags=p['flags'].to_numpy(int)
    out=dict(window=[lo,hi], received_samples=len(a), nonzero_samples=int(nz.sum()),
             nonzero_received_seconds=float(nz.sum()*.002), nonzero_pct=float(nz.mean()*100),
             first_nonzero=float(a.t[nz].min()) if nz.any() else None,
             last_nonzero=float(a.t[nz].max()) if nz.any() else None,
             applied_peak_mnm=float(abs(u).max()*1000),applied_rms_mnm=float(np.sqrt(np.mean(u*u))*1000),
             base_rms_nm=float(np.sqrt(np.mean(a.base_nm**2))),
             effective_damping=float(np.dot(u,q)/np.dot(q,q)) if np.dot(q,q)>0 else None,
             sign_violation_raw=int(np.sum(u*raw < -1e-9)), sign_violation_filtered=int(np.sum(u*q < -1e-9)),
             abs_cap30_hit_pct=float(np.mean(abs(u)>=.03-1e-6)*100),
             full_equivalent_damping_mnm=float(3*np.sqrt(np.mean(q*q))*1000),
             flags_pct={name:float(np.mean((flags&bit)!=0)*100) for name,bit in [('valid',4),('ready',8),('gated',32),('limited',64),('projected',128)]})
    return out

def analysis(x,label):
    d,m,s,b,p,e=[x[k] for k in ('main','motion','slow','bias','periodic','events')]
    # event 1 encodes updated rear flags in b, output-enabled=bit8.
    enabled=e[(e.event==1)&((e.b.astype(int)&8)!=0)]
    start=float(enabled.t.iloc[0])
    stop=float(e[(e.event==1)&((e.b.astype(int)&8)==0)&(e.t>start)].t.iloc[0])
    windows={'static_before':[start-20,start-2], 'moving_all':[start,stop],
             'aligned_8_20':[start+8,start+20],
             'aligned_10_24':[start+10,start+24], 'aligned_12_24':[start+12,start+24],
             'moving_settled':[start+10,stop-.2], 'moving_early':[start+8,start+16],
             'moving_late':[stop-8,stop-.2], 'post_stop':[stop+5,min(stop+30,float(d.t.iloc[-1]))],
             'last15':[float(d.t.iloc[-1])-15,float(d.t.iloc[-1])+.001]}
    out=dict(label=label,file=x['path'].name, duration=float(d.t.iloc[-1]), start=start,stop=stop,
             moving_duration=stop-start,audit=common.audit(x),
             config=json.loads(x['path'].with_suffix('.config.json').read_text()),
             quality=json.loads(x['path'].with_suffix('.quality.json').read_text()),
             metrics={k:common.stats(x,*v) for k,v in windows.items()},
             periodic={k:periodic_metrics(x,*v) for k,v in windows.items() if k.startswith(('moving','aligned'))},
             sensitivity=[common.stats(x,start+offset,start+offset+12) for offset in (8,10,12)],
             orders={k:common.prior.order_fit(x,*windows[k]) for k in ('aligned_8_20','aligned_10_24','moving_settled')},
             holdout=common.holdout(x,start+8,(start+8+stop-.2)/2,stop-.2))
    changes=p.loc[(p.cycles.diff().fillna(0)!=0)|((p['flags'].astype(int)&8).diff().fillna(0)!=0)]
    out['cycle_transitions']=changes[['t','cycles','prediction_error_ratio','flags']].to_dict('records')
    out['blocks']=[]
    for lo in np.arange(start-10,stop+30,5):
        if lo+5>d.t.iloc[-1]:break
        z=common.stats(x,float(lo),float(lo+5))
        out['blocks'].append(dict(t=lo,relative_t=lo-start,rate=z['rate_deg_s']['rms'],angle=z['angle_deg']['detrended_rms'],
                                  wheel=z['wheel_rpm']['mean'],bias=z['bias_mean_rpm'],slow=z['slow_deg_first_last'],
                                  update=z['slow_update_pct'], limit=z['slow_limit_pct'],slew=z['slow_slew_pct']))
    out['fault_samples']=int((d.faults!=0).sum())
    bal=d[d['mode']==2]
    out['wheel_peak_abs_rpm']=float(abs(bal.wheel_rpm).max())
    out['slow_range_deg']=[float(s.slow_applied_rad.min()*DEG),float(s.slow_applied_rad.max()*DEG)]
    out['slow_limit_spans']=common.prior.runs(s.t,(s.slow_flags.to_numpy(int)&128)!=0)
    merged=bal[['tick','torque_cmd_nm','base_nm','applied_nm']].merge(p[['tick','applied_nm']],on='tick',suffixes=('_ident','_periodic'))
    out['same_tick_periodic_difference_nm']=float(abs(merged.torque_cmd_nm-merged.base_nm-merged.applied_nm_ident-merged.applied_nm_periodic).max())
    # This is a measured mean-rate/observer-motion discrepancy, not a unique
    # estimate of gyro bias or of physical body inclination.
    a=subsection(d,start+8,start+20)
    out['rate_mean_diagnostic']=dict(window=[start+8,start+20],
        raw_mean_deg_s=float(a.rate_rad_s.mean()*DEG),
        filtered_mean_deg_s=float(a.rate_filtered_rad_s.mean()*DEG),
        angle_endpoint_rate_deg_s=float((a.observer_estimate_rad.iloc[-1]-a.observer_estimate_rad.iloc[0])*DEG/(a.t.iloc[-1]-a.t.iloc[0])),
        correction_mean_deg_s=float(a.observer_correction_rad.mean()*DEG/.002))
    if label=='R30-A':
        anomaly=subsection(d,95.4,99.534).copy()
        anomaly['periodic_nm']=anomaly.torque_cmd_nm-anomaly.base_nm-anomaly.applied_nm
        crossings=anomaly[abs(anomaly.rate_rad_s)*DEG>2]
        first=crossings.iloc[0]
        out['transient']=dict(first_rate_guard_s=float(first.t), raw_rate_deg_s=float(first.rate_rad_s*DEG),
            periodic_at_guard_mnm=float(first.periodic_nm*1000),
            peak_raw_deg_s=float(abs(anomaly.rate_rad_s).max()*DEG),
            peak_filtered_deg_s=float(abs(anomaly.rate_filtered_rad_s).max()*DEG),
            peak_total_nm=float(abs(anomaly.torque_cmd_nm).max()),fault_samples=int((anomaly.faults!=0).sum()))
        anomaly.iloc[::5].to_csv(HERE/'on30_A_transient_95s.csv',index=False)
    return out

def plot(trials,results):
    sys.path.insert(0,str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(7,2,figsize=(15,17),sharex='col',layout='constrained')
    for j,(x,r) in enumerate(zip(trials,results)):
        d=x['main'];d=d[d['mode']==2].iloc[::5]
        m,s,b,p=[x[k] for k in ('motion','slow','bias','periodic')]
        start,stop=r['start'],r['stop']
        axs[0,j].plot(m.t-start,m.rear_actual_rpm,lw=.7)
        axs[1,j].plot(d.t-start,d.observer_estimate_rad*DEG,lw=.7)
        axs[2,j].plot(d.t-start,d.wheel_rpm,lw=.7,label='Instantaneous')
        valid=(b['flags'].astype(int)&4)!=0
        axs[2,j].plot(b.t-start,b.mean_rad_s.where(valid)*RPM,label='Two-turn mean',lw=1.5)
        axs[3,j].plot(s.t-start,s.slow_applied_rad*DEG)
        axs[3,j].axhline(.2,ls=':',color='grey');axs[3,j].axhline(-.2,ls=':',color='grey')
        axs[4,j].plot(d.t-start,d.rate_filtered_rad_s*DEG,lw=.7)
        bal=x['main'];bal=bal[bal['mode']==2]
        axs[5,j].plot(bal.t-start,(bal.torque_cmd_nm-bal.base_nm-bal.applied_nm)*1000,lw=.6)
        flags=p['flags'].to_numpy(int)
        axs[6,j].plot(p.t-start,p.prediction_error_ratio,label='Validation relative RMSE')
        axs[6,j].step(p.t-start,(flags&8)!=0,where='post',label='Ready',alpha=.7)
        axs[6,j].axhline(.75,color='grey',ls=':');axs[6,j].set_ylim(-.05,1.5)
        for ax in axs[:,j]:
            ax.grid(alpha=.25);ax.axvspan(0,stop-start,color='orange',alpha=.10)
            ax.axvline(0,color='grey',ls='--');ax.axvline(stop-start,color='grey',ls='--')
            ax.set_xlim(-25,r['duration']-start)
        axs[0,j].set_title(r['label']+' / '+x['path'].stem[9:15]+' / periodic ON')
        axs[2,j].legend(fontsize=8);axs[6,j].legend(fontsize=8)
        axs[6,j].set_xlabel('Time since rear enabled (s)')
    for ax,lab in zip(axs[:,0],['Rear shaft rpm','Observer (deg)','Flywheel rpm','Slow reference (deg)','Filtered rate (deg/s)','Periodic torque (mNm)','Validation / ready']):ax.set_ylabel(lab)
    for i in (0,1,2,3,4,5):
        limits=[ax.get_ylim() for ax in axs[i]]
        for ax in axs[i]:ax.set_ylim(min(v[0] for v in limits),max(v[1] for v in limits))
    fig.savefig(HERE/'on30_repeats_diagnostics.png',dpi=140);plt.close(fig)

def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,list):return [clean(v) for v in x]
    if isinstance(x,float) and not np.isfinite(x):return None
    return x

def main():
    trials=[common.load(DATA/(stem+'.csv')) for stem in STEMS]
    results=[analysis(x,label) for x,label in zip(trials,('R30-A','R30-B'))]
    a,b=[dict(re.findall(r'# cfg (\S+)=(\S+)',' '.join(r['config']['metadata']))) for r in results]
    assert a==b,'Configurations differ'
    (HERE/'on30_repeats_results.json').write_text(json.dumps(clean(results),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    plot(trials,results)
    for r in results:
        print(json.dumps(clean({k:r[k] for k in ('label','start','stop','moving_duration','metrics','periodic','cycle_transitions','blocks','holdout','slow_range_deg','slow_limit_spans')}),ensure_ascii=False,indent=2))

if __name__=='__main__':main()
