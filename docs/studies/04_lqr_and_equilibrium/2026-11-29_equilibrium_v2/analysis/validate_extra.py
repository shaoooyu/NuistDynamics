"""Held-out scenario and causal recorded-signal checks for the reference redesign."""
import hashlib,json
from pathlib import Path
import numpy as np
import verify as v

def replay_estimate(x,valid,ticks,fc,order,gap_policy='previous'):
    a=-np.expm1(-2*np.pi*fc*.002);first=second=None
    out=np.full(len(x),np.nan)
    for k,row in enumerate(x):
        if not valid[k]:first=second=None;continue
        gap=int(ticks[k]-ticks[k-1]) if k else 1
        # Missing telemetry is not a controller reset. For <=20 ms gaps replay
        # two explicit hold assumptions, NEVER count synthetic samples as data.
        # Larger gaps start a new span because the hidden history is unavailable.
        if first is None or gap>10 or gap<1:
            first=row.copy();second=row.copy()
        elif gap>1:
            missing=x[k-1] if gap_policy=='previous' else row
            for _ in range(gap-1):
                first+=a*(missing-first)
                if order==2:second+=a*(first-second)
        delta=a*(row-first);first+=delta
        if order==2:delta=a*(first-second);second+=delta;state=second
        else:state=first
        out[k]=(state[0]-v.NOM[1]/v.NOM[0]*delta[1]/.002-v.NOM[2]/v.NOM[0]*delta[2]/.002)*180/np.pi
    return out

def main():
    libs={};fns={}
    for name,scale in [('v1',1),('v2',1),('v2',1.5),('v2',2)]:
        libs[name,scale],fns[name,scale]=v.build(name,scale)
    cases={
        'medium_push':[0,0,.8,.025,.225,.025,45,0],
        'strong_push':[0,0,1.3,.025,.225,.025,45,0],
        'hold060':[0,0,.6,.25,12,.15,65,0],
        'bias_positive':[.2,-400,.6,.25,12,.15,65,1],
        'hold080':[0,0,.8,.25,12,.15,65,1],
    }
    candidates={
        'legacy':('v1',1,[0,.1,1.1e-6,.5,.08,.2]),
        'eq_v1':('v1',1,[2,.1,1.1e-6,.5,.08,.2]),
        'eq2_x1':('v2',1,[2,.4,4.4e-6,1.,1.5,.04]),
        'eq2_x1.5':('v2',1.5,[2,.4,4.4e-6,1.,1.5,.04]),
        'eq2_x2':('v2',2,[2,.4,4.4e-6,1.,1.5,.04]),
    }
    rows=[]
    for name,(version,scale,cfg) in candidates.items():
        for sn,sc in cases.items():
            for mi,m in enumerate(v.MODELS):
                met,_=v.run(fns[version,scale],m,cfg,sc)
                rows.append(dict(candidate=name,scene=sn,model=mi,**met))
            subset=[r for r in rows if r['candidate']==name and r['scene']==sn]
            print(name,sn,'trip',sum(r['trip_s']>=0 for r in subset),'recover',sum(r['recovery_s'] is not None for r in subset),flush=True)
    replay=[]
    for label in ['on','impact','p21_complete','p22']:
        p=v.BASE/f'{label}_arrays.npz';d=dict(np.load(p));ticks=d['tick']
        valid=(d['mode']==2)&(d['faults']==0)&((d['lqr_flags'].astype(int)&1)>0)
        x=np.column_stack([d['observer_estimate_rad'],d['rate_rad_s'],d['lqr_wheel_rad_s']])
        t=(ticks-ticks[0])*.002
        for order,fc in [(1,.1),(2,.25),(2,.4),(2,.6)]:
            beta=replay_estimate(x,valid,ticks,fc,order)
            alternative=replay_estimate(x,valid,ticks,fc,order,'arriving')
            noise=[]
            for start in np.arange(30,70,10):
                mask=(t>=start)&(t<start+10)&valid&np.isfinite(beta)
                if sum(mask)>100:noise.extend(beta[mask]-np.polyval(np.polyfit(t[mask]-start,beta[mask],1),t[mask]-start))
            row=dict(source=str(p.relative_to(v.ROOT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
                     order=order,fc=fc,quiet_detrended10s_std_deg=float(np.std(noise)),gap_resets=int(sum(np.diff(ticks)!=1)))
            row['gap_policy_max_difference_deg']=float(np.nanmax(abs(beta-alternative)))
            row['gap_count']=row.pop('gap_resets')
            row['large_gap_resets']=int(sum(np.diff(ticks)>10))
            if label=='impact':
                events=next(r for r in v.read(v.BASE/'trial_results.json')['records'] if r['label']=='impact')['events']
                peaks=[]
                for ev in events:
                    st=ev['anchor_s'];pre=(t>=st-5)&(t<st-1)&valid;post=(t>=st)&(t<st+2)&valid
                    peaks.append(float(np.max(abs(beta[post]-np.nanmedian(beta[pre])))))
                row['push_estimate_delta_deg']=peaks
            replay.append(row)
        print('replay',label,flush=True)
    (v.OUT/'extra_results.json').write_text(json.dumps(dict(cases=cases,candidates=candidates,rows=rows,replay=replay),indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
