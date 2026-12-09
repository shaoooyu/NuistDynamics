"""Paired conditional controller comparisons, not full impact counterfactuals.

All candidates start from the same measured state and use fixed 1.6 nominal Nm.
Model members and assumption alternatives are scenarios, not random samples.
"""
import json, sys
import numpy as np
import analyze_nonlinear as sim
import matplotlib.pyplot as plt

CANDIDATES={
    'baseline': {},
    'RL16': {'Rl':16},
    'RL18': {'Rl':18},
    'K100': {'K':100},
    'K112': {'K':112},
    'W0032': {'W':.0032},
    'W0042': {'W':.0042},
    'return3': {'return_boost':3},
    'return6': {'return_boost':6},
}

def metrics(r,e,y,init):
    angle=(y[:,:,0]-init['pretheta'])*sim.DEG
    signed=e['direction']*angle
    rate=y[:,:,1]*sim.DEG
    rpm=y[:,:,2]
    # Entire 3 s conditional window; rebound is relative to PRE-impact median.
    out=dict(angle_iae=np.trapezoid(abs(angle),dx=sim.DT,axis=0),
        forward_peak=np.maximum(np.max(signed,axis=0),1e-8),
        reverse_peak=np.maximum(np.max(-signed,axis=0),0),
        peak_rpm=np.max(abs(rpm),axis=0),wheel_excursion=np.max(abs(rpm-init['prerpm']),axis=0),
        clip_s=np.sum(abs(y[:,:,4])>r['c']['limit.torque_nm'],axis=0)*sim.DT,
        rate_ref_clip_s=np.sum(abs(y[:,:,5])>r['c']['limit.rate_ref_rad_s'],axis=0)*sim.DT,
        tail_rate_rms=np.sqrt(np.mean(rate[-500:]**2,axis=0)))
    return out

def main():
    records=sim.load_records()
    old=sim.read(sim.OUT/'frozen_validation.json');models=np.array(old['frozen_models'])
    candidates=CANDIDATES.copy();suffix=''
    if '--expanded' in sys.argv:
        revised=sim.read(sim.OUT/'refined_validation.json')
        models=np.unique(np.vstack([models,np.array(revised['revised_models'])]),axis=0)
        # Keep original center first for the illustrative plot, then full scenario union.
        models=np.vstack([old['frozen_models'][0],models]);suffix='_expanded'
        candidates={k:CANDIDATES[k] for k in ['baseline','RL16','RL18','K112','W0032']}
        candidates.update(K112_RL16={'K':112,'Rl':16},K112_RL18={'K':112,'Rl':18},
                          return6_body={'return_boost':6,'return_reference':'upright','gate_start_deg':.1,'gate_width_deg':.4})
    res=dict(candidates=candidates, model_count=len(models), paired=[], assumptions='Parameter and assumption scenario ranges, NOT confidence intervals. All controllers switch at initial measured state. No future data input.')
    # Primary comparisons plus pre-equilibrium and observer sensitivities.
    cases=[(.15,'gyro',(-3,-1)),(.3,'gyro',(-3,-1)),(.6,'gyro',(-3,-1)),(.3,'euler',(-3,-1)),(.3,'gyro',(-5,-2)),(.3,'gyro',(-2,-.5))]
    if suffix:cases=cases[:4]
    figure,axes=plt.subplots(3,2,figsize=(13,10),layout='constrained')
    for r in records:
        for e in r['events']:
            for offset,sensor,pre in cases:
                baseline=None
                for name,params in candidates.items():
                    t,y,init=sim.simulate(r,e,offset,models,params,sensor,pre,horizon=3.)
                    met=metrics(r,e,y,init)
                    if name=='baseline':baseline=met
                    deltas={k:(met[k]-baseline[k]).tolist() for k in met}
                    ratios={k:(met[k]/np.maximum(baseline[k],1e-8)).tolist() for k in ['angle_iae','forward_peak','reverse_peak','peak_rpm','wheel_excursion','tail_rate_rms']}
                    res['paired'].append(dict(dataset=r['label'],event=e['number'],offset_s=offset,sensor=sensor,pre_window=list(pre),candidate=name,
                                              metrics={k:sim.span(v) for k,v in met.items()},delta=deltas,ratio=ratios))
                    if r['label']=='graded' and e['number'] in [2,6] and offset==.15 and sensor=='gyro' and pre==(-3,-1) and name in (['baseline','K112_RL16','K112_RL18','return6_body'] if suffix else ['baseline','RL18','K112','return6']):
                        col=0 if e['number']==2 else 1
                        for j in range(3):
                            val=y[:,0,[0,3,2][j]]
                            if j==0:val=(val-init['pretheta'])*sim.DEG*e['direction']
                            if j==1:val=val*e['direction']
                            axes[j,col].plot(t-e['anchor_s'],val,label=name,lw=1)
                        axes[0,col].set_title(f'Conditional prediction, graded event {e["number"]}')
            print('screened',r['label'],e['number'],flush=True)
    summaries={}
    for name in candidates:
        if name=='baseline':continue
        rows=[v for v in res['paired'] if v['candidate']==name]
        summary={}
        for key in ['angle_iae','forward_peak','reverse_peak','peak_rpm','wheel_excursion','tail_rate_rms']:
            a=np.array([v['ratio'][key] for v in rows]);summary[key]=dict(all_scenario_ratio=sim.span(a.flatten()),per_event_assumption_median_ratio=sim.span(np.median(a,axis=1)),improving_scenario_count=int(np.sum(a<1)),scenario_count=int(a.size))
        summary['clip_delta_s']=sim.span(np.array([v['delta']['clip_s'] for v in rows]).flatten())
        summaries[name]=summary
    res['summaries']=summaries
    (sim.OUT/('candidate_screen'+suffix+'.json')).write_text(json.dumps(res,indent=2,allow_nan=False),encoding='utf8')
    for ax in axes.flat:ax.grid(alpha=.2)
    for ax in axes[0]:ax.legend(fontsize=8)
    for ax,label in zip(axes[:,0],['Signed angle change (deg)','Signed torque (nominal Nm)','Wheel speed (rpm)']):ax.set_ylabel(label)
    for ax in axes[-1]:ax.set_xlabel('Seconds after initial LP8 rate peak')
    figure.savefig(sim.OUT/('candidate_comparison'+suffix+'.png'),dpi=150);plt.close(figure)
    for name,s in summaries.items():
        print(name, {k:np.round(v['all_scenario_ratio'],3).tolist() if isinstance(v,dict) else np.round(v,3).tolist() for k,v in s.items() if k in ['angle_iae','reverse_peak','forward_peak','peak_rpm','clip_delta_s']})

if __name__=='__main__':main()
