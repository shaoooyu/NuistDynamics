"""Compact evidence and figure; model-case quantiles are not confidence bands."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent


def main():
    full=json.loads((OUT/'full_final.json').read_text());replay=json.loads((OUT/'estimator_replay.json').read_text())
    base={(r['sensor'],r['scene'],r['model']):r for r in full['rows'] if r['candidate']=='J1'}
    result={'candidates':{},'fixed_input_noise':[],'new_failure_cases':[]}
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for name,color in [('T1_W175','#808080'),('T2','#2676b8')]:
        pairs=[(base[r['sensor'],r['scene'],r['model']],r) for r in full['rows'] if r['candidate']==name]
        good=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
        item=dict(cases=len(pairs),both_survive=len(good),failed=sum(b['trip_s']>=0 for a,b in pairs),
            new_failures=sum(a['trip_s']<0<=b['trip_s'] for a,b in pairs),rescued=sum(b['trip_s']<0<=a['trip_s'] for a,b in pairs),metrics={})
        for key in ['peak_rpm','load_peak_rpm','release_peak_rpm','recovery_s','held_rms_rpm']:
            valid=[(a,b) for a,b in good if a[key] is not None and b[key] is not None and a[key]>1e-6]
            pct=np.array([100*(b[key]/a[key]-1) for a,b in valid]);delta=np.array([b[key]-a[key] for a,b in valid])
            item['metrics'][key]=dict(percent_min_p10_median_p90_max=np.percentile(pct,[0,10,50,90,100]).tolist(),absolute_min_median_p90_max=np.percentile(delta,[0,50,90,100]).tolist())
        for a,b in pairs:
            if a['trip_s']<0<=b['trip_s']:
                result['new_failure_cases'].append(dict(candidate=name,baseline=a,trial=b,model=full['models'][full['model_ids'].index(b['model'])]))
        result['candidates'][name]=item
        for ax,key in [(axes[0,0],'peak_rpm'),(axes[0,1],'recovery_s')]:
            q=item['metrics'][key]['percent_min_p10_median_p90_max'];y=0 if name=='T1_W175' else 1
            ax.errorbar(q[2],y,xerr=[[q[2]-q[1]],[q[3]-q[2]]],fmt='o',color=color,capsize=5)
            ax.set_yticks([0,1],['Runtime only','T2 joint + lead']);ax.axvline(0,color='black',lw=.6);ax.grid(alpha=.2)
            ax.set(xlabel='Change vs J1 (%)',title=('Peak wheel speed' if key=='peak_rpm' else 'Release recovery')+' — median, P10–P90')
    for record in ['J1','J2','P2heavy']:
        rows=[r for r in replay['rows'] if r['record']==record and r['gap']=='linear']
        reference=next(r for r in rows if r['candidate']=='J1')
        a=np.sqrt(np.mean(np.square([q['command_bands_rms_nm'] for q in reference['quiet']]),axis=0))
        for name in ['T1_W175','T2']:
            row=next(r for r in rows if r['candidate']==name)
            b=np.sqrt(np.mean(np.square([q['command_bands_rms_nm'] for q in row['quiet']]),axis=0))
            result['fixed_input_noise'].append(dict(record=record,candidate=name,baseline_rms_nm=a.tolist(),candidate_rms_nm=b.tolist(),percent_change=(100*(b/a-1)).tolist()))
    for record in ['J1','J2','P2heavy']:
        row=next(r for r in result['fixed_input_noise'] if r['record']==record and r['candidate']=='T2')
        axes[1,0].plot(range(4),row['percent_change'],'o-',label=record)
    axes[1,0].set(xticks=range(4),xticklabels=['0.2–3','3–8','8–20','20–80'],xlabel='Frequency band (Hz)',ylabel='Command RMS change (%)',title='T2 measured-input replay; NOT closed-loop noise')
    axes[1,0].legend();axes[1,0].grid(alpha=.2)
    a=-np.expm1(-2*np.pi*2*.002);b=-np.expm1(-2*np.pi*4*.002);x=y=lp=0;old=[];lead=[]
    for _ in range(401):
        x+=a*(1-x);y+=a*(x-y);lp+=b*(y-lp);old.append(y);lead.append(y+.5*(y-lp))
    t=np.arange(401)*.002
    axes[1,1].plot(t,old,label='Profile 2');axes[1,1].plot(t,lead,label='Profile 3');axes[1,1].set(xlabel='Time (s)',ylabel='Normalized estimate',title='Estimator step only — not vehicle response');axes[1,1].legend();axes[1,1].grid(alpha=.2)
    fig.savefig(OUT/'comparison.png',dpi=160)
    result['notes']=['Model-case quantiles are deterministic sensitivity distributions, not statistical confidence intervals.',
        'Both-survive subset excludes rescued/new-failed cases; failure counts are reported separately.',
        'Replay holds measured state and reference fixed. It does not predict vehicle response or actual closed-loop noise.']
    (OUT/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')


if __name__=='__main__':main()
