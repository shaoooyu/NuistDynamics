"""Decision using existing runs only; no additional experiment prerequisite.

Primary comparators: two K106/W36414/RL14/slow-ON records (12 pushes).
RL15: one matching-config record (6 pushes). Nov 8 slow-shadow is secondary.
Run/reference/matching ranges are empirical sensitivity, not population CIs.
"""
from pathlib import Path
import importlib.util
import hashlib
import json
import numpy as np
OUT=Path(__file__).resolve().parent; ROOT=OUT.parents[2]


def read(p):return json.loads(p.read_text(encoding='utf8'))
def span(x):return np.quantile(x,[0,.5,1]).tolist() if len(x) else None


def matchings(aa,bb,q_tolerance,rpm_tolerance):
    edges={}
    for j,a in enumerate(aa):
        for k,b in enumerate(bb):
            dq=b['q_initial_deg_s']/a['q_initial_deg_s']-1
            dw=b['pre_rpm']-a['pre_rpm']
            if a['direction']==b['direction'] and abs(dq)<=q_tolerance and abs(dw)<=rpm_tolerance:
                edges[j,k]=dict(a=a['label'],b=b['label'],dq=dq,dw=dw,
                    ratios={key:b[key]/a[key] for key in ['reverse_ratio','first_per_q_s','wheel_per_initial_q','sigma']})
    solutions=[]
    def visit(j,used,chosen):
        if j==len(aa):solutions.append(chosen);return
        visit(j+1,used,chosen)
        for k in range(len(bb)):
            if k not in used and (j,k) in edges:visit(j+1,used|{k},chosen+[(j,k)])
    visit(0,set(),[])
    size=max(map(len,solutions));best=[s for s in solutions if len(s)==size]
    return dict(q_tolerance=q_tolerance,rpm_tolerance=rpm_tolerance,max_unique_pairs=size,
        maximum_matching_count=len(best),eligible_pairs=list(edges.values()),
        matched_median_ratio_ranges={key:span([np.median([edges[p]['ratios'][key] for p in s]) for s in best]) if size else None
            for key in ['reverse_ratio','first_per_q_s','wheel_per_initial_q','sigma']})


def main():
    prev=ROOT/'experiments/2026-11-9_kw_scan/analysis'
    oldest=ROOT/'experiments/2026-11-8_kw_scan/analysis'
    old=read(prev/'results.json')[1];orr=read(prev/'ringdown_results.json')['records'][1]
    current=read(OUT/'results.json')['records'];a,b=current[:2]
    shadow=read(oldest/'results.json')[1];srr=read(oldest/'ringdown_results.json')['records'][1]
    def pack(row,mode,refs,events,label):
        vals=dict(row['event_medians']);vals['first_per_q_s']=float(np.median([e['first_deg']/e['q_initial_deg_s'] for e in row['events']]))
        vals.update({k:mode[k][1] for k in ['sigma','frequency_hz','zeta']})
        es=[]
        for e,fit in zip(row['events'],events):
            es.append(dict(e,label=f"{label}:{e['number']}",first_per_q_s=e['first_deg']/e['q_initial_deg_s'],sigma=fit['primary_fit']['sigma']))
        return dict(label=label,values=vals,events=es,references=refs,fits=events,config=row['config'])
    controls=[pack(old,orr['summary']['mode_primary'],orr['summary']['references'],orr['events'],'ON_1931'),
              pack(a,a['mode_primary'],a['references'],a['events'],'ON_1955')]
    treatment=pack(b,b['mode_primary'],b['references'],b['events'],'RL15_1959')
    secondary=pack(shadow,srr['summary']['mode_primary'],srr['summary']['references'],srr['events'],'SHADOW_1108')
    assert all(all(r['config'][k]==treatment['config'][k] for k in r['config'] if k!='dynamic.rate_low') for r in controls)
    comparison=[]
    for c in controls+[secondary]:
        comparison.append(dict(control=c['label'],control_values=c['values'],
            percent_change={k:100*(treatment['values'][k]/c['values'][k]-1) for k in c['values']},
            reference_percent_change={ref:{key:100*(treatment['references'][ref][key][1]/c['references'][ref][key][1]-1)
                for key in ['ratio','recovery_s']} for ref in ['pre','post','linear_bridge']}))
    # Bounded run-offset scenario: permit an unmeasured treatment-run shift
    # as large as the FULL observed difference of the two ON control medians.
    # A transparent assumption, not an empirically established maximum bound.
    offsets={}
    for key in ['reverse_ratio','recovery_s','first_per_q_s','wheel_per_initial_q','sigma','iae_per_first_s']:
        control=a['event_medians'][key] if key!='sigma' else a['mode_primary']['sigma'][1]
        delta=treatment['values'][key]-control
        observed_span=abs(controls[1]['values'][key]-controls[0]['values'][key])
        offsets[key]=dict(recent_control=control,treatment=treatment['values'][key],raw_difference=delta,
            allowed_run_offset=observed_span,
            residual_percent_range=(100*np.array([delta-observed_span,delta+observed_span])/control).tolist(),
            offset_needed_to_erase_effect=abs(delta),
            erase_offset_over_observed_span=abs(delta)/observed_span if observed_span else None)
    matches=[matchings(controls[0]['events']+controls[1]['events'],treatment['events'],qt,rpm)
        for qt in [.1,.15,.2] for rpm in [50,100,200]]
    windows=[]
    for c in controls:
        for j in range(6):
            med=[float(np.median([e['mode_fits'][j]['sigma'] for e in g['fits']])) for g in [c,treatment]]
            windows.append(dict(control=c['label'],variant=j,sigma_control=med[0],sigma_treatment=med[1],gain_pct=100*(med[1]/med[0]-1)))
    # Direction strata show whether the pooled median hides reversal by side.
    directions=[]
    for sign in [1,-1]:
        means=[]
        for c in controls+[treatment]:
            es=[e for e in c['events'] if e['direction']==sign]
            means.append(dict(group=c['label'],n=len(es),medians={key:float(np.median([e[key] for e in es]))
                for key in ['reverse_ratio','first_per_q_s','wheel_per_initial_q','sigma']}))
        directions.append(dict(direction=sign,groups=means))
    sources=[prev/'results.json',prev/'ringdown_results.json',OUT/'results.json',OUT/'validation.json',oldest/'results.json',oldest/'ringdown_results.json']
    output=dict(method=__doc__,primary_control_runs=2,primary_control_pushes=12,treatment_runs=1,treatment_pushes=6,
        treatment_values=treatment['values'],comparisons=comparison,run_offset_scenarios=offsets,
        matches=matches,window_sensitivity=windows,directions=directions,
        assumptions=['The bounded offset scenario uses observed ON-to-ON spread as an assumed future run offset allowance; larger offsets are not ruled out.',
            'Run-level causal variance and a population confidence level for RL15 are not estimable from one RL15 run.',
            'Shadow data are a secondary sensitivity check, never pooled as identical slow-ON observations.',
            'The previous 8% threshold is a screening preference, not a stability boundary or a mandatory prerequisite to choosing a working candidate.'],
        sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    (OUT/'existing_data_decision.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps({k:v for k,v in output.items() if k not in ['matches','sources']},indent=2))
    print('MATCHES',json.dumps([{k:v for k,v in m.items() if k!='eligible_pairs'} for m in matches],indent=2))


if __name__=='__main__':main()
