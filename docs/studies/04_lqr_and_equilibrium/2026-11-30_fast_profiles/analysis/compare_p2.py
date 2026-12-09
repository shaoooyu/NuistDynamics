"""P1/P2 same-object descriptive comparison, no independent-trial CI."""
import json, hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import analyze as a

FILES={
 'p1_baseline':a.FILES['p1_baseline'], 'p1_hold':a.FILES['p1_hold'],
 'p2_baseline':a.OUT.parent/'20261130_220703_569970_FAST_P2_on_baseline_0fec67.csv',
 'p2_hold':a.OUT.parent/'20261130_221454_475382_FAST_P2_on_hold60_same_object_70aa9b.csv',
}
EVENTS={'p1':[(82,92),(141,153),(182,194),(241,253)],
        'p2':[(63,73),(120,130),(160,170),(220,232)]}
NAMES=['load_L','release_L','load_R','release_R']

def get_events(d,prefix):
    t=a.time(d);out={}
    for name,(lo,hi) in zip(NAMES,EVENTS[prefix]):
        est=[float(t[np.flatnonzero(a.mask(d,lo,hi)&(abs(d['torque_cmd_nm'])>th))[0]]) for th in (.08,.12,.16)]
        start=est[1]
        v=a.metric(d,start-2,start+8)
        v.update(onset_s=start,onset_threshold_sensitivity_s=est,recovery=a.recovery(d,start),
                 pre=a.metric(d,start-12,start-2))
        # Relative wheel excursion and angle excursion w.r.t. local pre-event
        # means separate initial condition from absolute peaks.
        m=a.mask(d,start,start+8);pre=a.mask(d,start-12,start-2)
        v['wheel_excursion_rpm']=float(max(abs(d['wheel_rpm'][m]-np.mean(d['wheel_rpm'][pre]))))
        v['body_excursion_deg']=float(max(abs(np.degrees(d['observer_estimate_rad'][m]-np.mean(d['observer_estimate_rad'][pre])))))
        out[name]=v
    return out

def main():
    data={n:a.load(p) for n,p in FILES.items()}
    result={'files':{},'events':{},'holds':{},'comparisons':{},
        'user_confirmation':'Same new object as P1, same positions and procedure; no other touches or configuration changes.',
        'method':'Manual event isolation, first |command|>0.12Nm; equal -2..+8s windows; thresholds .08/.16 for timing sensitivity. Observer angle is control coordinate, not independent true body angle. Missing samples are unobserved.',
        'statistics':'One run per controller, one event per direction/type. No independent-trial 95% CI or failure probability available. Four events are not four randomized repetitions.'}
    for name,p in FILES.items():
        d=data[name];q=json.loads(p.with_suffix('.quality.json').read_text())
        result['files'][name]=dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
            config=a.config(p),duration_s=float(a.time(d)[-1]),
            quality={k:q[k] for k in ('normal_end','metadata_complete','received_samples','sample_tick_gaps','max_sample_gap_ms','mcu_dropped','crc_errors')},
            faults=sorted(set(map(int,d['faults']))),clips=int(np.sum((d['mode']==2)&((d['lqr_flags'].astype(int)&8)!=0))))
        if name.endswith('baseline'):
            result['files'][name].update(steady=a.metric(d,30,80),spectrum=a.spectrum(d))
        if name.startswith('p2'):
            result['files'][name]['audit']=a.audit(p)
            assert result['files'][name]['audit']['passed']
    c1=result['files']['p1_hold']['config'];c2=result['files']['p2_hold']['config']
    result['config_changes']={k:[c1[k],c2[k]] for k in c1 if c1[k]!=c2[k]}
    assert result['config_changes']=={'fast.profile':[1.,2.]}
    assert c2==result['files']['p2_baseline']['config']
    for prefix in ('p1','p2'):
        d=data[prefix+'_hold'];p=FILES[prefix+'_hold'];ev=get_events(d,prefix)
        f=a.load(p.with_suffix('.fast.csv'));eq=a.load(p.with_suffix('.equilibrium.csv'))
        ft=a.time(f,d['tick'][0]);et=a.time(eq,d['tick'][0])
        for name,v in ev.items():
            lo,hi=v['window_s'];m=(ft>=lo)&(ft<hi)
            v['fast_target_peak_nm']=float(max(abs(f['applied_nm'][m])))
            v['fast_clip_samples']=int(np.sum((f['flags'][m].astype(int)&16)!=0))
            m=(et>=lo)&(et<hi)
            v['reference_limit_samples']=int(np.sum((eq['flags'][m].astype(int)&512)!=0))
        # Same-tick main frame and auxiliary consistency, independently from
        # the raw-increment bounded audit.
        lookup={int(t):i for i,t in enumerate(d['tick'])};res=[];target_res=[]
        gain=.65 if prefix=='p1' else .85
        for i,tick in enumerate(f['tick']):
            j=lookup.get(int(tick))
            if j is None or not int(f['flags'][i])&4:continue
            base=.9624025050933873*d['lqr_previous_nm'][j]+4.814332377644679*(d['observer_estimate_rad'][j]-d['lqr_reference_rad'][j])+1.1485699847787554*d['rate_filtered_rad_s'][j]+.00014253052374603898*1.5*d['lqr_wheel_rad_s'][j]
            res.append(abs((d['lqr_raw_nm'][j]-base)/(1-.9624025050933873)-f['applied_nm'][i]))
            target_res.append(abs(f['candidate_nm'][i]-f['blend'][i]*np.clip(gain*f['uncompensated_nm'][i],-.6,.6)))
        result['files'][prefix+'_hold']['fast_check']=dict(samples=len(res),max_main_aux_nm=float(max(res)),max_target_formula_nm=float(max(target_res)))
        assert max(res)<1e-5 and max(target_res)<1e-6
        holds={}
        for side in ('L','R'):
            start=ev['load_'+side]['onset_s'];end=ev['release_'+side]['onset_s']
            h=a.metric(d,end-25,end-5);h['duration_s']=end-start
            h['reference_shift_deg']=h['reference_mean_deg']-ev['load_'+side]['pre']['reference_mean_deg']
            holds[side]=h
        end=ev['release_R']['onset_s'];holds['post']=a.metric(d,end+12,min(end+37,a.time(d)[-1]))
        result['events'][prefix]=ev;result['holds'][prefix]=holds
    for name in NAMES:
        x=result['events']['p1'][name];y=result['events']['p2'][name]
        result['comparisons'][name]={k:100*(y[k]/x[k]-1) for k in ('wheel_peak_rpm','wheel_excursion_rpm','control_error_peak_deg','body_excursion_deg','torque_peak_nm')}
    (a.OUT/'p2_comparison.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
    fig,axs=plt.subplots(3,4,figsize=(15,9),sharex=True,layout='constrained')
    for col,name in enumerate(NAMES):
        for prefix in ('p1','p2'):
            d=data[prefix+'_hold'];ev=result['events'][prefix][name];start=ev['onset_s']
            m=a.mask(d,start-2,start+8);ix=np.flatnonzero(m)[::4];t=a.time(d)[ix]-start
            for row,y in enumerate((d['wheel_rpm'][ix],np.degrees(d['observer_estimate_rad'][ix]-d['lqr_reference_rad'][ix]),d['torque_cmd_nm'][ix])):
                axs[row,col].plot(t,y,label=prefix.upper(),lw=1)
        axs[0,col].set_title(name);axs[0,col].legend()
        axs[2,col].set_xlabel('Seconds from detected response')
    for row,label in enumerate(('Wheel rpm','Observer-reference deg','Command Nm')):
        axs[row,0].set_ylabel(label)
    for ax in axs.flat:ax.grid(alpha=.25)
    fig.suptitle('Same-object P1 / P2 events; manual input not measured or matched')
    fig.savefig(a.OUT/'p2_events.png',dpi=150);plt.close(fig)
    print(json.dumps({'config_changes':result['config_changes'],'events':result['events'],'holds':result['holds'],'comparisons':result['comparisons']},indent=2))

if __name__=='__main__':main()
