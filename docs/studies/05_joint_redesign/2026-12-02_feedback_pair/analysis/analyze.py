"""Same heavy object RF2/D50 measured comparison. Never edits source captures."""
from pathlib import Path
import importlib.util,json,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sp=importlib.util.spec_from_file_location('prior_compare',ROOT/'experiments/2026-12-01_J1_J2_compare/analysis/analyze_compare.py')
h=importlib.util.module_from_spec(sp);sp.loader.exec_module(h);a=h.a
FILES={'RF2':OUT.parent/'20261202_215929_747771_RF2_hold60_68c8cc.csv',
       'D50':OUT.parent/'20261202_220616_665709_D50_hold60_774382.csv'}
WINDOWS=[(80,95),(138,150),(198,212),(258,275)]
GAINS={'RF2':[.9628702410149612,5.224317089550924,1.5048087124904521,.00030365417299043436],
       'D50':[.9654175046545351,4.8363523031844124,1.4795050718450469,.0003342611605364439]}

def sustained(d,start,end):
    t=a.time(d);m=a.mask(d,start,end);ids=np.flatnonzero(m)
    good=(abs(d['wheel_rpm'])<=100)&(abs(np.rad2deg(d['observer_estimate_rad']-d['lqr_reference_rad']))<=.05)&(abs(np.rad2deg(d['rate_filtered_rad_s']))<=.3)
    bad=ids[~good[ids]];j=ids[0] if len(bad)==0 else bad[-1]+1
    return dict(window_end_s=end,last_bad_s=float(t[bad[-1]]-start) if len(bad) else None,
        final_settling_s=float(t[j]-start) if j<len(t) and end-t[j]>=5 else None,
        late_bad_samples=int(np.sum(~good[ids[t[ids]>=start+15]])),late=a.metric(d,start+15,end))

def event(d,lo,hi):
    r=h.event(d,lo,hi);t=a.time(d);start=r['onset_s'];m=a.mask(d,start-2,start+8)
    ticks=d['tick'][m];missing=int(ticks[-1]-ticks[0]+1-len(ticks))
    r['event_missing_ticks']=missing;r['clip_bounds_s']=[r['clip_occupancy_s'],r['clip_occupancy_s']+missing*.002]
    pre=r['pre']['angle_mean_deg']
    r['angle_excursion_peak_deg']=float(max(abs(np.rad2deg(d['observer_estimate_rad'][m])-pre)))
    r['recovery_dwell10']=a.recovery(d,start,window=50,dwell=10)
    return r

def main():
    data={};results={'conditions':'RF2 then D50; same previously used heavy object, same position, each side about60s, hands off except loading/unloading, FOC/mechanics unchanged; confirmed by user.',
      'files':{},'comparison':{},'methods':{'onset':'First abs torque>0.12Nm in isolated window;0.08/0.16 sensitivity; response not hand contact.',
      'recovery':'First5s retained-sample dwell:abs wheel<=100rpm,error<=0.05deg,filtered rate<=0.3deg/s; gap>50ms resets. Also10s dwell, raw rate and final settling.',
      'uncertainty':'Only1trial/controller and1event/direction. No independent-trial CI. Missing data not proven safe. Clip bounds assume all missing event ticks unclipped/clipped.',
      'normalization':'Wheel increment divided by equilibrium-reference shift is descriptive effective-load normalization, not known force.'}}
    for name,path in FILES.items():
        d=a.load(path);data[name]=d;t=a.time(d);cfg=a.config(path);audit=a.audit(path);assert audit['passed']
        aux={k:a.load(path.with_suffix('.'+k+'.csv')) for k in ('fast','equilibrium','motion')}
        r=dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),duration_s=float(t[-1]),config=cfg,audit=audit,
               quality=json.loads(path.with_suffix('.quality.json').read_text()),faults=np.unique(d['faults']).tolist(),events={},holds={},quiet={})
        r['balance_start_s']=float(t[d['mode']==2][0]);r['balance_end_s']=float(t[d['mode']==2][-1])
        r['missing_fraction']=float(1-len(t)/(d['tick'][-1]-d['tick'][0]+1))
        for en,(lo,hi) in zip(h.EVENTS,WINDOWS[name] if isinstance(WINDOWS,dict) else WINDOWS):
            ev=event(d,lo,hi);r['events'][en]=ev
            for key in ('fast','equilibrium'):
                dd=aux[key];tt=a.time(dd,d['tick'][0]);m=(tt>=ev['onset_s']-2)&(tt<ev['onset_s']+8);fl=dd['flags'][m].astype(int)
                if key=='fast':ev['fast_peak_nm']=float(max(abs(dd['applied_nm'][m])));ev['fast_limit_samples']=int(np.sum((fl&16)!=0))
                else:ev['reference_flags']={n:int(np.sum((fl&b)!=0)) for n,b in [('range',512),('slew',1024),('torque_guard',32768),('wheel_reserve',65536)]}
        for side in ['L','R']:
            load=r['events']['load_'+side];rel=r['events']['release_'+side];end=rel['onset_s']
            hold=h.state(d,end-25,end-5);hold['duration_s']=end-load['onset_s'];hold['reference_shift_deg']=hold['reference_mean_deg']-load['pre']['reference_mean_deg']
            hold['window_sensitivity']={str(n):h.state(d,end-5-n,end-5) for n in [15,25,30]};r['holds'][side]=hold
            load['reference_step_deg']=hold['reference_shift_deg'];rel['reference_step_deg']=rel['after']['reference_mean_deg']-rel['pre']['reference_mean_deg']
            for ev in [load,rel]:ev['wheel_increment_per_reference_deg']=ev['wheel_increment_peak_rpm']/abs(ev['reference_step_deg'])
            next_event=r['events']['load_R']['onset_s'] if side=='L' else r['balance_end_s']
            rel['sustained']=sustained(d,rel['onset_s'],min(next_event-3,rel['onset_s']+58))
        e=r['events'];stages={'pre':(30,e['load_L']['onset_s']-8),'hold_L':r['holds']['L']['window_s'],
            'between':(e['release_L']['onset_s']+20,e['load_R']['onset_s']-8),'hold_R':r['holds']['R']['window_s'],
            'post':(e['release_R']['onset_s']+20,min(e['release_R']['onset_s']+55,r['balance_end_s']-2))}
        for stage,(lo,hi) in stages.items():
            q=h.state(d,lo,hi)
            for step in [.002,.004]:q['spectrum_'+str(step)]=h.spectra(d,lo,hi,step)[0]
            r['quiet'][stage]=q
        f=aux['fast'];ii=np.searchsorted(d['tick'],f['tick']);ok=ii<len(t);ok[ok]&=d['tick'][ii[ok]]==f['tick'][ok];ok&=(f['flags'].astype(int)&4)!=0;ids=ii[ok]
        mem,ang,rate,wheel=GAINS[name];base=mem*d['lqr_previous_nm'][ids]+ang*(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids])+rate*d['rate_filtered_rad_s'][ids]+wheel*d['lqr_wheel_rad_s'][ids]
        err=abs((d['lqr_raw_nm'][ids]-base)/(1-mem)-f['applied_nm'][ok]);assert max(err)<2e-5
        r['same_tick_fast']=dict(samples=len(ids),max_error_nm=float(max(err)))
        of=d['observer_flags'].astype(int);valid=d['mode']==2
        r['observer']={k:int(np.sum(valid&((of&bit)!=0))) for k,bit in [('hard_limit',256),('prediction_warning',4096)]}
        rear=aux['motion']['rear_actual_rpm'];r['rear_peak_rpm']=float(np.nanmax(abs(rear)))
        r['injection_peak_nm']=float(max(abs(d['applied_nm'])))
        results['files'][name]=r
        print(name,[(k,round(v['onset_s'],3),round(v['wheel_peak_rpm'],1),v['recovery']['joint_filtered']['recovery_s']) for k,v in e.items()],flush=True)
    c1,c2=[results['files'][n]['config'] for n in FILES];results['config_diff']={k:[c1[k],c2[k]] for k in c1 if c1[k]!=c2[k]}
    assert set(results['config_diff'])=={'lqr.feedback_profile'}
    for en in h.EVENTS:
        x,y=[results['files'][n]['events'][en] for n in FILES]
        c={k:100*(y[k]/x[k]-1) for k in ['wheel_peak_rpm','wheel_increment_peak_rpm','wheel_increment_per_reference_deg','angle_excursion_peak_deg','control_error_peak_deg','torque_peak_nm']}
        c['recovery_delta_s']=y['recovery']['joint_filtered']['recovery_s']-x['recovery']['joint_filtered']['recovery_s'];results['comparison'][en]=c
    old=json.loads((ROOT/'experiments/2026-12-01_J1_J2_compare/analysis/metrics.json').read_text())['files']['J1']
    results['historical_J1']=dict(path=old['path'],sha256=old['sha256'],events=old['events'],holds=old['holds'],config_diff_vs_RF2={k:[old['config'].get(k),c1[k]] for k in c1 if old['config'].get(k)!=c1[k]})
    (OUT/'metrics.json').write_text(json.dumps(results,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
    fig,axs=plt.subplots(4,2,figsize=(14,10),sharex='col',layout='constrained')
    for col,name in enumerate(FILES):
        d=data[name];t=a.time(d);idx=np.flatnonzero(a.mask(d,20,t[-1]))[::5]
        axs[0,col].plot(t[idx],d['wheel_rpm'][idx]);axs[0,col].set_title(name+' / same heavy object')
        axs[1,col].plot(t[idx],np.rad2deg(d['observer_estimate_rad'][idx]),label='Observer');axs[1,col].plot(t[idx],np.rad2deg(d['lqr_reference_rad'][idx]),label='Reference');axs[1,col].legend()
        axs[2,col].plot(t[idx],d['torque_cmd_nm'][idx]);axs[2,col].set_ylim(-1.7,1.7)
        axs[3,col].plot(t[idx],np.rad2deg(d['observer_estimate_rad'][idx]-d['lqr_reference_rad'][idx]))
        for row,label in enumerate(['Wheel rpm','Angle deg','Command Nm','Control error deg']):
            axs[row,col].set_ylabel(label);axs[row,col].grid(alpha=.2)
            for ev in results['files'][name]['events'].values():axs[row,col].axvline(ev['onset_s'],color='gray',ls=':',alpha=.5)
        axs[3,col].set_xlabel('Seconds from first capture tick')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(3,4,figsize=(15,9),sharex=True,layout='constrained')
    for col,en in enumerate(h.EVENTS):
        for name in FILES:
            d=data[name];ev=results['files'][name]['events'][en];t=a.time(d)-ev['onset_s'];ii=np.flatnonzero((t>=-2)&(t<15))[::3]
            for row,y in enumerate([d['wheel_rpm'],d['torque_cmd_nm'],np.rad2deg(d['observer_estimate_rad']-d['lqr_reference_rad'])]):axs[row,col].plot(t[ii],y[ii],label=name)
        axs[0,col].set_title(en);axs[2,col].set_xlabel('Seconds from response onset')
        for row,label in enumerate(['Wheel rpm','Command Nm','Control error deg']):axs[row,col].set_ylabel(label);axs[row,col].grid(alpha=.2)
    axs[0,0].legend();fig.savefig(OUT/'events.png',dpi=150);plt.close(fig)
    print(json.dumps(results['comparison'],indent=2))

if __name__=='__main__':main()
