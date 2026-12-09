"""Held-out controller validation; frozen plant models and no future correction.

Also compare quiet high-frequency energy at matched signed wheel-speed bins.
M1 event 5 never enters predictions, matching, quiet windows or medians.
"""
import json
import numpy as np
import analyze_candidates as analysis
sim=analysis.sim
import matplotlib.pyplot as plt

def main():
    records=analysis.load_all();metrics=analysis.read(analysis.OUT/'results.json')
    old=analysis.read(sim.OUT/'frozen_validation.json');new=analysis.read(sim.OUT/'refined_validation.json')
    # Explicitly fixed BEFORE these new measurements.
    models=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0)
    models=np.vstack([old['frozen_models'][0],models])
    allrows=[];discrimination=[];counter=[]
    fig,axes=plt.subplots(3,2,figsize=(13,10),layout='constrained')
    for r,row in zip(records[2:],metrics['records'][2:]):
        r['events']=row['events']
        for e in r['events']:
            for off in [.15,.3,.6]:
                t,y,init=sim.simulate(r,e,off,models)
                er=sim.errors(r,e,t,y)
                allrows.append(dict(group=r['label'],event=e['number'],offset=off,sensor='gyro',**er))
                if e['number']==4 and off==.15:
                    col=0 if r['label']=='M1' else 1;actual=sim.measured_at(r,t)
                    for j in range(3):
                        factor=analysis.DEG if j<2 else 1;shift=init['pretheta'] if j==0 else 0
                        axes[j,col].fill_between(t-e['anchor_s'],(y[:,:,j].min(axis=1)-shift)*factor,(y[:,:,j].max(axis=1)-shift)*factor,alpha=.2,label='Expanded model envelope')
                        axes[j,col].plot(t-e['anchor_s'],(y[:,0,j]-shift)*factor,label='Frozen old center')
                        axes[j,col].plot(t-e['anchor_s'],(actual[:,j]-shift)*factor,color='black',lw=1,label='Measured')
                    axes[0,col].set_title(r['label']+' event 4: similar initial rate and wheel speed')
                if off==.3:
                    other=18 if r['c']['dynamic.rate_low']==16 else 16
                    _,y_other,_=sim.simulate(r,e,off,models,{'Rl':other})
                    actual=sim.measured_at(r,t)
                    def score(yy):
                        err=yy[:,:,:2]-actual[:,None,:2]
                        return np.mean((err[:,:,1]*analysis.DEG/e['q_initial_deg_s'])**2+(2*err[:,:,0]*analysis.DEG/e['q_initial_deg_s'])**2,axis=0)
                    correct=score(y);wrong=score(y_other)
                    discrimination.append(dict(group=r['label'],event=e['number'],correct_controller_score=analysis.span(correct),wrong_controller_score=analysis.span(wrong),
                        wrong_to_correct_score_ratio=analysis.span(wrong/correct),correct_better_count=int(np.sum(correct<wrong)),models=len(models),old_center_wrong_to_correct=float(wrong[0]/correct[0])))
                    # Same initialized state, paired R16 -> R18, regardless of actual group.
                    yy16=y if r['c']['dynamic.rate_low']==16 else y_other
                    yy18=y_other if r['c']['dynamic.rate_low']==16 else y
                    def met(yy):
                        ang=e['direction']*(yy[:,:,0]-init['pretheta'])*analysis.DEG
                        return dict(reverse_deg=np.maximum(0,np.max(-ang,axis=0)),iae_deg_s=np.trapezoid(abs(ang),dx=.002,axis=0),peak_rpm=np.max(abs(yy[:,:,2]),axis=0))
                    m16=met(yy16);m18=met(yy18)
                    counter.append(dict(group=r['label'],event=e['number'],ratios={k:analysis.span(m18[k]/np.maximum(m16[k],1e-9)) for k in m16}))
            t,y,_=sim.simulate(r,e,.3,models,sensor='euler')
            allrows.append(dict(group=r['label'],event=e['number'],offset=.3,sensor='euler',**sim.errors(r,e,t,y)))
            print('Validated',r['label'],e['number'],flush=True)
    for ax in axes.flat:ax.grid(alpha=.2)
    for ax in axes[0]:ax.legend(fontsize=8)
    for ax,lab in zip(axes[:,0],['Angle relative to pre-push (deg)','LP8 rate (deg/s)','Relative wheel (rpm)']):ax.set_ylabel(lab)
    for ax in axes[-1]:ax.set_xlabel('Seconds after initial LP8 rate peak')
    fig.savefig(analysis.OUT/'frozen_model_validation.png',dpi=150);plt.close(fig)
    summary={}
    for name in ['M1','M2']:
        summary[name]={}
        for off in [.15,.3,.6]:
            vals=[v for v in allrows if v['group']==name and v['offset']==off and v['sensor']=='gyro']
            summary[name][str(off)]={k:analysis.span([v[k][1] for v in vals]) for k in ['rate_rmse_over_initial','angle_rmse_deg','wheel_rmse_rpm']}
    hf=[]
    for i,j in [(2,3),(1,2),(1,3)]:
        windows=[[w for w in metrics['records'][k]['hf_windows'] if w['qf_rms']<.1] for k in [i,j]]
        variants=[]
        for width in [25,50,100]:
            for minimum in [2,3]:
                bins=[]
                for lo in np.arange(-600,600,width):
                    samples=[[w for w in group if lo<=w['rpm']<lo+width] for group in windows]
                    if min(map(len,samples))<minimum:continue
                    bins.append(dict(lo=float(lo),counts=list(map(len,samples)),
                        energy20_30=[np.mean([np.array(w['hf20_30'])**2 for w in ss],axis=0).tolist() for ss in samples],
                        energy10_40=[np.mean([np.array(w['hf10_40'])**2 for w in ss],axis=0).tolist() for ss in samples]))
                if bins:
                    rms=np.sqrt(np.mean([b['energy20_30'] for b in bins],axis=0));rms2=np.sqrt(np.mean([b['energy10_40'] for b in bins],axis=0))
                    variants.append(dict(width=width,min_windows=minimum,bins=bins,rms20_30=rms.tolist(),ratio20_30=(rms[1]/rms[0]).tolist(),rms10_40=rms2.tolist(),ratio10_40=(rms2[1]/rms2[0]).tolist()))
        hf.append(dict(a=metrics['records'][i]['name'],b=metrics['records'][j]['name'],quiet_counts=list(map(len,windows)),variants=variants,
                       q20_30_ratio_range=analysis.span([v['ratio20_30'][0] for v in variants]),u20_30_ratio_range=analysis.span([v['ratio20_30'][1] for v in variants])))
    output=dict(frozen_model_count_distinct=len(models)-1,rollouts=allrows,summaries=summary,controller_discrimination=discrimination,
                conditional_R18_to_R16=counter,quiet_hf=hf,
                interpretation='No new plant fit. Actual file-header controller, trim and slow Ki used. Predicted scenario ranges not confidence intervals. Wrong-controller comparison is a sensitivity check, not a causal test.')
    (analysis.OUT/'validation.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    print('SUMMARY',json.dumps(summary,indent=2));print('HF',json.dumps([{k:v for k,v in h.items() if k!='variants'} for h in hf],indent=2))
    print('DISCRIMINATION',[(v['group'],v['event'],round(v['old_center_wrong_to_correct'],3)) for v in discrimination])

if __name__=='__main__':main()
