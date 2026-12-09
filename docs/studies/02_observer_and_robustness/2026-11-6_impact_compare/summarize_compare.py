"""Descriptive uncertainty and report inputs, not independent-trial inference."""
from analyze_compare import BASE, OUT, ROOT, DEG, bins, load
import json, io
import numpy as np

def shape_metrics(t,angle,q,onset,baseline,sign):
    bt,b=bins(t,dict(theta=angle,q=q))
    first=np.flatnonzero((bt>=onset)&(bt<onset+.8))
    p=first[np.argmax(sign*(b['theta'][first]-baseline))]
    rev=(bt>=bt[p]+.1)&(bt<onset+2.8)
    return float(max(-sign*(b['theta'][rev]-baseline))/abs(b['theta'][p]-baseline))

def main():
    data=json.loads((OUT/'audit.json').read_text())
    summary={}; caches={}
    for name,r in data.items():
        _,d,_,_,_=load(BASE/r['source']); t=(d['ms']-d['ms'][0])*.001
        caches[name]=(d,t)
        events=r['events']; s={}
        for key in ['peak_relative_roll_deg','first_peak_deg','reverse_peak_deg','reverse_over_first','iae_6s_deg_s','iae_over_first_s','tail_2_6_iae_over_first_s','tail_2_6_peak_over_first','wheel_excursion_rpm','command_peak_nm']:
            s[key]=np.quantile([e[key] for e in events],[0,.5,1]).tolist()
        s['recovery']={key:np.quantile([e['recovery'][key] for e in events],[0,.5,1]).tolist() for key in events[0]['recovery']}
        s['ringdown']={key:np.quantile([f[key] for e in events for f in e['ringdown']],[0,.5,1]).tolist() for key in ['frequency_hz','decay_per_s','zeta','rmse_deg','r2']}
        s['ringdown_event_median']={key:np.quantile([np.median([f[key] for f in e['ringdown']]) for e in events],[0,.5,1]).tolist() for key in ['decay_per_s','zeta']}
        s['baseline_sensitivity']=[]
        for e in events:
            values=[];baselines=[]
            for lo,hi in [(-3,-1),(-2,-.5),(-1,-.2)]:
                baseline=np.median(d['roll_rad'][(t>=e['time_s']+lo)&(t<e['time_s']+hi)])*DEG
                baselines.append(float(baseline))
                values.append(shape_metrics(t,d['roll_rad']*DEG,d['rate_filtered_rad_s']*DEG,e['time_s'],baseline,e['initial_sign']))
            s['baseline_sensitivity'].append(dict(event=e['number'],baselines_deg=baselines,ratios=values))
        summary[name]=s
    # Leave-one-event-out describes dependence on a particular hand push.
    c=data['C_manual']['events']; a=data['D0_before']['events']; b=data['D0_after']['events']
    effects={}
    for key in ['reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s','tail_2_6_peak_over_first']:
        reference=np.array([e[key] for e in a+b]); candidate=np.array([e[key] for e in c])
        effects[key]=dict(pooled_median_change=float(np.median(candidate)/np.median(reference)-1),
            candidate_leave_one_out_change=[float(np.median(np.delete(candidate,i))/np.median(reference)-1) for i in range(6)],
            baseline_run_median_change=[float(np.median(candidate)/np.median([e[key] for e in rows])-1) for rows in [a,b]],
            same_event_index_ratios=[float(c[i][key]/((a[i][key]+b[i][key])/2)) for i in range(6)])
    # Apply the NEW missing-tick pattern to old, much more complete data.
    old=ROOT/'experiments/2026-11-4_manual/DYN100_manual_01.csv'
    ls=old.read_text(encoding='utf-8-sig').splitlines()
    names=next(x for x in ls if x.startswith('tick,')).split(',')
    ar=np.loadtxt(io.StringIO('\n'.join(x for x in ls if x and x[0].isdigit())),delimiter=',')
    od=dict(zip(names,ar.T)); ot=(od['ms']-od['ms'][0])*.001
    oe=json.loads((old.parent/'analysis/manual_results_20261105.json').read_text())['events']
    sensitivity=[]
    for name,(nd,nt) in caches.items():
        for shift in [0,1,7]:
            ticks=nd['tick'].astype(int)-int(nd['tick'][0])+shift
            keep=np.isin(np.rint(ot/.002).astype(int),ticks)
            for e in oe:
                onset=e['time_s']; base=e['baseline_roll_deg'];sign=e['initial_roll_sign']
                full=shape_metrics(ot,od['roll_rad']*DEG,od['rate_filtered_rad_s']*DEG,onset,base,sign)
                partial=shape_metrics(ot[keep],od['roll_rad'][keep]*DEG,od['rate_filtered_rad_s'][keep]*DEG,onset,base,sign)
                m=(ot>=onset)&(ot<onset+8)
                p1=max(abs(od['roll_rad'][m]*DEG-base));p2=max(abs(od['roll_rad'][m&keep]*DEG-base))
                sensitivity.append(dict(mask=name,shift_ticks=shift,event=e['number'],reverse_ratio_relative_error=float(partial/full-1),raw_peak_relative_error=float(p2/p1-1)))
    result=dict(groups=summary,effects=effects,loss_mask_sensitivity=sensitivity,
        caveat='Ranges and leave-one-out are descriptive sensitivities. Hand force is unmeasured; event normalization does not identify equal-input causal improvement. Loss-mask replay is historical-signal sensitivity, not a bound on unobserved values.')
    (OUT/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(dict(effects=effects,loss_ratio_error_max=max(abs(x['reverse_ratio_relative_error']) for x in sensitivity),loss_peak_error_max=max(abs(x['raw_peak_relative_error']) for x in sensitivity)),indent=2))
    for name,s in summary.items(): print(name,'baseline windows ratios',s['baseline_sensitivity'],'ringdown',s['ringdown'])

if __name__=='__main__':main()
