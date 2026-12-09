"""Cross-record slow-reference diagnosis. No firmware or raw data edits.

Gate replay is conditional on the observed trajectory, not a closed-loop
prediction. A missing tick makes the admission timer uncertain for hold seconds.
Schema7 state is reconstructed only on adjacent, unclipped reference samples.
"""
from pathlib import Path
import sys, json, hashlib
import numpy as np
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi
FOLDERS=['2026-11-6_slow_reference','2026-11-8_observer_v3','2026-11-8_kw_scan',
         '2026-11-9_kw_scan','2026-11-9_damping_next','2026-11-9_robustness_RL15']

def quant(x):
    x=np.asarray(x);x=x[np.isfinite(x)]
    return np.quantile(x,[0,.5,1]).tolist() if len(x) else None

def events_for(p):
    r=p.parent/'analysis/results.json'
    if not r.exists():return []
    x=json.loads(r.read_text(encoding='utf8'))
    if isinstance(x,dict) and 'records' in x:x=x['records']
    if isinstance(x,list):
        found=[z for z in x if z.get('file')==p.name or z.get('name')==p.stem]
        # Existing K/W reports use short names but the file key retains stem.
        if not found:found=[z for z in x if str(z.get('file','')).endswith(p.name)]
        if not found:return []
        x=found[0]
    return x.get('events',[])

def main():
    rows=[];plotdata=[]
    for folder in FOLDERS:
        for p in sorted((ROOT/'experiments'/folder).glob('*.csv')):
            print('READ',p.name,flush=True)
            lines,d,quality,end=load_audited(p)
            cfg=ConfigMetadata()
            for line in lines:cfg.feed(line)
            assert cfg.complete()
            c=cfg.values
            side=json.loads(p.with_suffix('.config.json').read_text(encoding='utf8'))
            assert all(s in lines for s in side['metadata'])
            t=(d['ms']-d['ms'][0])*.001
            v=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
            adjacent=np.r_[False,np.diff(d['tick'])==1]
            f=d['dynamic_flags'].astype(int)
            good=v&adjacent&((f&6)==0)
            wheel=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
            trim=np.clip(-c['dynamic.w']/c['dynamic.k']*wheel,-c['limit.speed_trim_rad'],c['limit.speed_trim_rad'])
            b=d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])-trim
            b[~good]=np.nan
            logged='slow_applied_rad' in d
            error=float(np.max(abs(b[good]-d['slow_applied_rad'][good]))) if logged else None
            if logged:assert error<3e-8
            if c['slow.mode']!=2:assert np.nanmax(abs(b))<3e-8
            angle=d['observer_estimate_rad'] if c.get('observer.mode')==2 else d['roll_rad']
            gate_motion=(abs(d['rate_filtered_rad_s'])*DEG>c['slow.rate_gate_deg_s'])|(abs(angle-d['dynamic_roll_ref_rad'])*DEG>c['slow.angle_gate_deg'])
            gate_sat=(f&62)!=0
            ident=np.isin(d['ident_phase'],[2,3,4])
            gate=gate_motion|gate_sat|ident|~v
            last=np.maximum.accumulate(np.where(gate,t,t[0]-.002))
            quiet=t-last
            gap=np.maximum.accumulate(np.where(~adjacent,t,t[0]))
            # Bounds: an unobserved gate in each gap may reset admission.
            opportunities={}
            for hold in [2.,1.,.5]:
                upper=v&~gate&(quiet>=hold-1e-8)
                lower=upper&((t-gap)>=hold)
                opportunities[str(hold)]=(lower,upper)
            stepmask=good[1:]&good[:-1]&adjacent[1:]
            db=np.diff(b)*DEG
            frozen=stepmask&gate[:-1]
            freeze_error=float(np.max(abs(db[frozen]),initial=0))
            assert freeze_error<3e-7
            assert np.max(abs(db[stepmask]),initial=0)<=c['slow.slew_deg_s']*.002+3e-7
            assert np.nanmax(abs(b))*DEG<=c['slow.limit_deg']+1e-5
            # Actual zero state steps vs measured update opportunities. Near
            # zero speed, float rounding also looks frozen: report threshold.
            changed=np.r_[abs(db)>2e-7,False]&np.r_[stepmask,False]
            raw=c['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s']
            torque_error=float(np.max(abs(np.clip(raw[v],-c['limit.torque_nm'],c['limit.torque_nm'])-d['base_nm'][v])))
            assert torque_error<1e-6
            events=events_for(p)
            stop=205 if folder.endswith('robustness_RL15') else t[-1]+.001
            use=v&(t>=20)&(t<stop)
            background=use.copy()
            for e in events:
                background&=~((t>=e['anchor_s']-1)&(t<e['anchor_s']+8))
            windows={}
            specs=[('all',20,stop),('initial_baseline',20,85),('tail',max(20,stop-20),stop)]
            for label,lo,hi in specs:
                m=use&(t>=lo)&(t<hi)
                if not m.any():continue
                windows[label]=dict(seconds=[float(lo),float(hi)],samples=int(m.sum()),rpm=quant(d['wheel_rpm'][m]),
                    abs_rpm_mean=float(np.mean(abs(d['wheel_rpm'][m]))),abs_rpm_p95=float(np.quantile(abs(d['wheel_rpm'][m]),.95)),
                    fraction_abs_rpm_over_200=float(np.mean(abs(d['wheel_rpm'][m])>200)),
                    slow_deg=quant(b[m]*DEG),at_limit_fraction=float(np.mean(abs(b[m&good])*DEG>=c['slow.limit_deg']-1e-5)),
                    gate_motion_fraction=float(np.mean(gate_motion[m])),gate_sat_fraction=float(np.mean(gate_sat[m])),
                    nominal_clip_only_fraction=float(np.mean(((f[m]&32)!=0)&((f[m]&30)==0))),
                    changed_fraction=float(np.mean(changed[m])),
                    admission_fraction_bounds={k:[float(np.mean(l[m])),float(np.mean(u[m]))] for k,(l,u) in opportunities.items()})
                if logged:
                    sf=d['slow_flags'].astype(int)
                    windows[label]['logged_update_fraction']=float(np.mean((sf[m]&4)!=0))
                    windows[label]['logged_settling_fraction']=float(np.mean((sf[m]&64)!=0))
                    windows[label]['logged_slew_fraction']=float(np.mean((sf[m]&256)!=0))
            eventrows=[]
            for e in events:
                at=e['anchor_s'];m=good&(t>=at)&(t<at+2)
                # First observed resumed change is descriptive, not release time.
                resumed=np.flatnonzero(changed&(t>=at+.5)&(t<at+15))
                eventrows.append(dict(number=e['number'],anchor_s=at,early_2s_range_deg=float(np.nanmax(b[m])-np.nanmin(b[m]))*DEG,
                    first_resumed_change_s=float(t[resumed[0]]-at) if len(resumed) else None,
                    pre_rpm=e.get('pre_rpm')))
            r=dict(file=str(p.relative_to(ROOT)),config=c,quality=quality,end=end,windows=windows,
                events=eventrows,state_observed='direct_schema6' if logged else 'reference_inversion_schema7',
                state_reconstruction_error_rad=error,freeze_step_max_deg=freeze_error,torque_error_nm=torque_error,
                background_samples=int(background.sum()),hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.bin','.csv']})
            # Quiet pre-push windows of recent runs are genuine no-push data.
            # Later windows are not relabelled as baselines simply because q is small.
            if logged:r['next_state_range_deg']=quant(d['slow_next_rad'][use]*DEG)
            rows.append(r)
            if folder.startswith('2026-11-9'):
                ix=np.flatnonzero(use)[::10]
                plotdata.append((p.stem.split('_',3)[-1],t[ix],d['wheel_rpm'][ix],b[ix]*DEG,gate[ix],events))
            print(json.dumps(dict(file=p.name,K=c['dynamic.k'],W=c['dynamic.w'],slow=c['slow.mode'],windows=windows,events=len(events)),ensure_ascii=False),flush=True)
    (OUT/'optimization_20261109.json').write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
    fig,axs=plt.subplots(3,len(plotdata),figsize=(4*len(plotdata),9),sharex='col',squeeze=False,layout='constrained')
    for j,(name,t,w,b,g,events) in enumerate(plotdata):
        axs[0,j].set_title(name.replace('_','\n'),fontsize=9)
        for ax,y in zip(axs[:,j],[w,b,g.astype(float)]):
            ax.plot(t,y,lw=.7);ax.grid(alpha=.2)
            for e in events:ax.axvline(e['anchor_s'],color='gray',alpha=.3)
        axs[-1,j].set_xlabel('Capture time (s)')
    for ax,label in zip(axs[:,0],['Wheel (rpm)','Applied slow correction (deg)','Motion/saturation gate']):ax.set_ylabel(label)
    fig.savefig(OUT/'optimization_20261109.png',dpi=130);plt.close(fig)

if __name__=='__main__':main()
