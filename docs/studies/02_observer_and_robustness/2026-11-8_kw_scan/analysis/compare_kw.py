"""Sensitivity and state-conditioned comparisons on audited records."""
from pathlib import Path
import json,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
def span(v):return np.quantile(v,[0,.5,1]).tolist()
def main():
    rows=json.loads((OUT/'results.json').read_text());z=np.load(OUT/'audited_arrays.npz')
    summaries=[];windows=[]
    fig,axes=plt.subplots(3,3,figsize=(14,10),layout='constrained')
    for i,r in enumerate(rows):
        t=z[f'{i}_t'];a=z[f'{i}_observer_estimate_rad']*180/np.pi;q=z[f'{i}_rate_filtered_rad_s']*180/np.pi
        allmetrics=[]
        for e in r['events']:
            anchor=e['anchor_s'];s=e['direction'];m=(t>=anchor-.4)&(t<anchor+8)
            tail=float(np.median(a[(t>=anchor+6)&(t<anchor+10)]))
            allmetrics.append(dict(number=e['number'],tail_shift_deg=tail-e['pre_roll_deg'],first_per_q_s=e['first_deg']/e['q_initial_deg_s']))
            for j,(v,norm) in enumerate([(a-e['pre_roll_deg'],e['first_deg']),(q,e['q_initial_deg_s']),
                                        (z[f'{i}_wheel_rpm']-e['pre_rpm'],e['q_initial_deg_s'])]):
                axes[j,i].plot(t[m][::3]-anchor,s*v[m][::3]/norm,lw=.9,label=str(e['number']))
        metrics={}
        for direction in [0,1,-1]:
            es=[e for e in r['events'] if direction==0 or e['direction']==direction]
            metrics[str(direction)]={}
            for k in ['reverse_ratio','recovery_s','wheel_per_initial_q','iae_per_first_s','first_per_q_s']:
                vals=[(e['first_deg']/e['q_initial_deg_s'] if k=='first_per_q_s' else 8.0 if e[k] is None else e[k]) for e in es]
                metrics[str(direction)][k]=dict(range=span(vals),delete_one_median_range=span([np.median(np.delete(vals,j)) for j in range(len(vals))]))
        sensitivity=[]
        for k in range(3):
            sensitivity.append(dict(offset_deg=[-.02,0,.02][k],reverse_ratio=float(np.median([e['reverse_ratio_offset_sensitivity'][k] for e in r['events']])),
              recovery_s=float(np.median([8.0 if e['recovery_offset_sensitivity'][k] is None else e['recovery_offset_sensitivity'][k] for e in r['events']])),
              recovery_censored=sum(e['recovery_offset_sensitivity'][k] is None for e in r['events'])))
        obsflags=z[f'{i}_observer_flags'].astype(int);timeout=np.flatnonzero((obsflags&4096)!=0)
        summaries.append(dict(name=r['name'],metrics=metrics,events=allmetrics,sensitivity=sensitivity,
          first_timeout_s=float(t[timeout[0]]) if len(timeout) else None,
          steady_peak_abs_rpm=float(max(abs(z[f'{i}_wheel_rpm'][z[f'{i}_valid']&(t>20)]))),
          max_event_torque=max(e['peak_torque_nm'] for e in r['events'])))
        # Non-overlapping contiguous windows: no interpolation across loss.
        ids=np.flatnonzero(z[f'{i}_bg']);segments=np.split(ids,np.flatnonzero(np.diff(z[f'{i}_tick'][ids])!=1)+1)
        n=512;h=np.hanning(n);f=np.fft.rfftfreq(n,.002)
        for seg in segments:
            for start in range(0,len(seg)-n+1,n):
                ix=seg[start:start+n];y=np.column_stack([z[f'{i}_rate_rad_s'][ix]*180/np.pi,z[f'{i}_torque_cmd_nm'][ix],z[f'{i}_iq_ma'][ix]*.001])
                ps=abs(np.fft.rfft((y-y.mean(axis=0))*h[:,None],axis=0))**2/(500*sum(h*h));ps[1:-1]*=2
                rms=np.sqrt(ps[(f>=20)&(f<=30)].sum(axis=0)*500/n)
                windows.append(dict(group=i,time_s=float(t[ix].mean()),rpm=float(np.mean(z[f'{i}_wheel_rpm'][ix])),qf_rms=float(np.sqrt(np.mean(q[ix]**2))),rms=rms.tolist()))
        axes[0,i].set_title(r['name']);axes[0,i].legend(ncol=3,fontsize=8)
        for ax in axes[:,i]:ax.grid(alpha=.2);ax.set_xlim(-.4,6)
        axes[2,i].set_xlabel('Seconds relative to initial rate peak')
    for ax,label in zip(axes[:,0],['Angle / first peak','Rate / initial rate peak','Wheel excursion / initial rate peak']):ax.set_ylabel(label)
    fig.savefig(OUT/'normalized_recovery.png',dpi=160);plt.close(fig)
    matches=[]
    for ai,bi in [(0,1),(0,2),(1,2)]:
        pairs=[]
        for a in rows[ai]['events']:
            for b in rows[bi]['events']:
                if a['direction']==b['direction'] and abs(b['q_initial_deg_s']/a['q_initial_deg_s']-1)<=.1:
                    pairs.append(dict(a=a['number'],b=b['number'],rpm_difference=b['pre_rpm']-a['pre_rpm'],
                        reverse_ratio_ratio=b['reverse_ratio']/a['reverse_ratio'],
                        first_per_q_ratio=(b['first_deg']/b['q_initial_deg_s'])/(a['first_deg']/a['q_initial_deg_s']),
                        wheel_per_q_ratio=b['wheel_per_initial_q']/a['wheel_per_initial_q']))
        matches.append(dict(a=ai,b=bi,pairs=pairs,range={k:span([p[k] for p in pairs]) for k in ['reverse_ratio_ratio','first_per_q_ratio','wheel_per_q_ratio']}))
    hf=[]
    for lo,hi in [(-500,-300),(-300,-100),(-100,100),(100,300),(300,500)]:
        groups=[]
        for i in range(3):
            w=[w for w in windows if w['group']==i and lo<=w['rpm']<hi and w['qf_rms']<.1]
            groups.append(dict(count=len(w),rms=np.sqrt(np.mean(np.array([x['rms'] for x in w])**2,axis=0)).tolist() if w else None))
        hf.append(dict(rpm_bin=[lo,hi],groups=groups))
    data=dict(summaries=summaries,matches=matches,hf_bins=hf,hf_windows=windows,
      interpretation='Initial response matching is descriptive, not equal applied force. Window and event sensitivity ranges are not confidence intervals. Censored recovery retained.')
    (OUT/'comparison.json').write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(dict(summaries=summaries,matches=matches,hf_bins=hf),indent=2))
if __name__=='__main__':main()
