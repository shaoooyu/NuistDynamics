"""Summarize paired model outcomes, including recovery censoring and tails."""
import json
from pathlib import Path
import numpy as np

OUT=Path(__file__).resolve().parent
def read(name):return json.loads((OUT/(name+'.json')).read_text(encoding='utf8'))
def key(r):return r['sensor'],r['scene'],r['model']
def quant(x):return np.percentile(x,[0,10,50,90,100]).tolist() if len(x) else None

def main():
    result={}
    for stem in ['full_direct','full_finalists','full_selected','full_conservative']:
        data=read(stem);base={key(r):r for r in data['rows'] if r['candidate']=='J1'}
        for name,v in data['summary'].items():
            rows=[r for r in data['rows'] if r['candidate']==name]
            pairs=[(base[key(r)],r) for r in rows]
            lost=[b for a,b in pairs if a['recovery_s'] is not None and b['recovery_s'] is None]
            recovered=[b for a,b in pairs if a['recovery_s'] is None and b['recovery_s'] is not None]
            both=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
            tails=[]
            for a,b in both:
                if a['recovery_s'] is not None and b['recovery_s'] is not None:
                    tails.append(dict(sensor=b['sensor'],scene=b['scene'],model=b['model'],baseline=a['recovery_s'],candidate=b['recovery_s'],delta=b['recovery_s']-a['recovery_s']))
            v.update(new_nonrecoveries=len(lost),new_recoveries=len(recovered),new_nonrecovery_rows=lost,worst_recovery=sorted(tails,key=lambda r:r['delta'],reverse=True)[:10],
                baseline_absolute={k:quant([a[k] for a,b in both if a[k] is not None and b[k] is not None]) for k in ['peak_rpm','release_peak_rpm','recovery_s','clip_s','held_rms_rpm']},
                candidate_absolute={k:quant([b[k] for a,b in both if a[k] is not None and b[k] is not None]) for k in ['peak_rpm','release_peak_rpm','recovery_s','clip_s','held_rms_rpm']},
                per_sensor={s:dict(failed=sum(b['trip_s']>=0 for a,b in pairs if b['sensor']==s),new_failures=sum(a['trip_s']<0<=b['trip_s'] for a,b in pairs if b['sensor']==s),new_nonrecoveries=sum(a['recovery_s'] is not None and b['recovery_s'] is None for a,b in pairs if b['sensor']==s)) for s in data['sensors']})
            result[name]=v
    data=read('full_conservative');base={key(r):r for r in data['rows'] if r['candidate']=='J1'}
    scenes={}
    for scene in data['scenes']:
        pairs=[(base[key(r)],r) for r in data['rows'] if r['candidate']=='R04_b50' and r['scene']==scene]
        both=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
        scenes[scene]=dict(failed_j1=sum(a['trip_s']>=0 for a,b in pairs),failed_rf2=sum(b['trip_s']>=0 for a,b in pairs),metrics={})
        for k in ['peak_rpm','release_peak_rpm','recovery_s','held_rms_rpm']:
            pp=[(a[k],b[k]) for a,b in both if a[k] is not None and b[k] is not None]
            scenes[scene]['metrics'][k]=dict(change_pct=quant([100*(b/a-1) for a,b in pp if a>1e-6]),delta=quant([b-a for a,b in pp]),baseline=quant([a for a,b in pp]),candidate=quant([b for a,b in pp]))
    replay=read('replay');rr=[]
    rb={(r['record'],r['gap']):r for r in replay['rows'] if r['candidate']=='J1'}
    for row in replay['rows']:
        if row['candidate']!='R04_b50':continue
        b=rb[row['record'],row['gap']];a=np.array(b['quiet_bands_rms_nm']);v=np.array(row['quiet_bands_rms_nm'])
        rr.append(dict(record=row['record'],gap=row['gap'],baseline_mnm=(1000*a).tolist(),rf2_mnm=(1000*v).tolist(),change_pct=(100*(v/a-1)).tolist(),delta_mnm=(1000*(v-a)).tolist(),max_raw_nm=max(r['peak_raw_nm'] for r in row['events']),clip_s=sum(r['clip_s'] for r in row['events'])))
    summary=dict(candidates=result,rf2_per_scene=scenes,replay_rf2=rr,percentile_order=[0,10,50,90,100],note='Model counts are deterministic stress cases, not probabilities. Failure excluded from metric pairs; unrecovered excluded only from recovery metrics.')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf8')
    for name in ['J1','D116','Q0_0','D116_b50','R04_b75','R04_b50']:
        v=result[name];print(name,'failed',v['failed'],'new',v['new_failures'],'new_nonrecovery',v['new_nonrecoveries'],'recovery_delta',v['metrics']['recovery_s']['absolute'])
    print(json.dumps(result['R04_b50'],indent=2));print(json.dumps(rr,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    labels=['J1','D116','DARE Q0_0','RF2'];names=['J1','D116','Q0_0','R04_b50'];x=np.arange(4)
    ax[0].bar(x-.17,[result[n]['failed'] for n in names],.34,label='Failed cases')
    ax[0].bar(x+.17,[result[n]['new_nonrecoveries'] for n in names],.34,label='New nonrecoveries')
    ax[0].set(xticks=x,xticklabels=labels,ylabel='Cases / 9,210 per candidate',title='Modeled boundary outcomes');ax[0].legend()
    for i,(k,label) in enumerate([('peak_rpm','Wheel peak'),('release_peak_rpm','Release peak'),('recovery_s','Recovery time')]):
        p=result['R04_b50']['metrics'][k]['percent'];ax[1].errorbar(p[2],i,xerr=[[p[2]-p[1]],[p[3]-p[2]]],fmt='o',capsize=5,label=label)
    ax[1].axvline(0,color='gray',lw=1);ax[1].set(yticks=[0,1,2],yticklabels=['Wheel peak','Release peak','Recovery time'],xlabel='RF2 change versus J1 (%)',title='Median and P10–P90 across paired models')
    fig.suptitle('Fresh main-feedback screening; fast/reference/filter held at J1')
    fig.savefig(OUT/'screening.png',dpi=180)

if __name__=='__main__':main()
