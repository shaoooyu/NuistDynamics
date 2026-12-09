"""Common-event comparison, baseline sensitivity, and matched background spectra."""
import json
import numpy as np
from analyze_next_impact import BASE,OUT,spectrum,DEG,prev,partial_load

def main():
    D=json.loads((OUT/'results.json').read_text());S={}
    for name,r in D.items():
        path=BASE/r['source'];loaded=partial_load(path) if r['partial_record'] else prev.load(path)
        d=loaded[1];t=(d['ms']-d['ms'][0])*.001
        mask=np.zeros(len(t),bool)
        for lo,hi in [(15,28),(40,48),(60,68),(80,88),(100,108)]:mask|=(t>=lo)&(t<hi)
        hf={str(n):spectrum(d,t,mask,n) for n in [512,1024]}
        # Splitting on tick discontinuity also splits between requested intervals.
        group=dict(hf_common_intervals=hf,first5={},all_events={})
        for label,events in [('first5',r['events'][:5]),('all_events',r['events'])]:
            for key in ['first_peak_deg','reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s','tail_2_6_peak_over_first','command_peak_nm','wheel_excursion_rpm']:
                group[label][key]=np.quantile([e[key] for e in events],[0,.5,1]).tolist()
            rec=[e['recovery']['angle0.05_rate0.3_hold2'] for e in events]
            group[label]['recovery_values']=rec
            group[label]['recovery_median_with_gt8_censoring']=float(np.median([np.inf if x is None else x for x in rec]))
        group['quiet_pre_event_numbers']=[e['number'] for e in r['events'] if e['baseline_roll_std_deg']<=.01]
        group['model_fit_bound_hits']=[dict(event=e['number'],start_s=f['start_s'],frequency=f['frequency_hz'],decay=f['decay_per_s']) for e in r['events'] for f in e['ringdown'] if f['frequency_hz']<.201 or f['decay_per_s']>3.999]
        S[name]=group
    effects={}
    for key in ['reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s']:
        c=np.array([e[key] for n in ['C_before','C_after'] for e in D[n]['events'][:5]])
        b=np.array([e[key] for e in D['B_manual']['events'][:5]])
        effects[key]=dict(C_median=float(np.median(c)),B_median=float(np.median(b)),change=float(np.median(b)/np.median(c)-1),
            B_leave_one_out_change=[float(np.median(np.delete(b,i))/np.median(c)-1) for i in range(5)])
    baseline_effects=[]
    for j in range(3):
        c=[e['baseline_sensitivity'][j] for n in ['C_before','C_after'] for e in D[n]['events'][:5]]
        b=[e['baseline_sensitivity'][j] for e in D['B_manual']['events'][:5]]
        baseline_effects.append({key:float(np.median([e[key] for e in b])/np.median([e[key] for e in c])-1) for key in ['ratio','tail_iae_over_first']})
    summary=dict(groups=S,effects=effects,baseline_effects=baseline_effects,method='Primary compares events 1-5 in each run. Event6 retained separately. C_after has no final background or END. Sensitivities are not confidence intervals or causal force-normalized estimates.')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
