"""J1/J2 same-heavy-object hold comparison; source files remain unchanged."""
from pathlib import Path
import importlib.util,json,hashlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('prior_analysis',ROOT/'experiments/2026-11-30_fast_profiles/analysis/analyze.py')
a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
FILES={'J1':OUT.parent/'20261201_203707_064987_J1_hold60_79c700.csv',
       'J2':OUT.parent/'20261201_204402_009658_J2_hold60_35f513.csv',
       'P2_previous':ROOT/'experiments/2026-11-30_fast_profiles/20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv'}
WINDOWS={'J1':[(80,90),(138,148),(200,210),(258,268)],'J2':[(80,90),(138,148),(200,210),(258,268)],
         'P2_previous':[(64,72),(124,134),(163,174),(220,232)]}
EVENTS=['load_L','release_L','load_R','release_R']

def spectra(d,lo,hi,step=.002):
    t=a.time(d);grid=np.arange(lo,hi,step);n=int(round(5/step))
    blocks=[];psds={};ff=None
    for key in ('torque_cmd_nm','rate_rad_s','iq_ma'):
        y=np.interp(grid,t,d[key]);vals=[]
        for start in range(0,len(y)-n+1,n):
            yy=y[start:start+n];win=np.hanning(n);p=abs(np.fft.rfft((yy-yy.mean())*win))**2*2/(n*np.sum(win**2));p[0]/=2;p[-1]/=2
            f=np.fft.rfftfreq(n,step)
            band=[float(np.sqrt(p[(f>=low)&(f<high)].sum())) for low,high in ((.2,3),(3,8),(8,20),(20,80))]
            vals.append(band)
            if key=='torque_cmd_nm':blocks.append(p)
        psds[key]={'band_rms':np.sqrt(np.mean(np.square(vals),axis=0)).tolist(),'blocks_rms':vals}
        ff=f
    power=np.mean(blocks,axis=0)
    return dict(window_s=[lo,hi],step_s=step,bands_hz=[[.2,3],[3,8],[8,20],[20,80]],signals=psds,
                peak_hz_above3=float(ff[(ff>=3)&(ff<80)][np.argmax(power[(ff>=3)&(ff<80)])])),(ff,power)

def state(d,lo,hi):
    r=a.metric(d,lo,hi);m=a.mask(d,lo,hi);t=a.time(d)[m]
    for k in ('rate_rad_s','rate_filtered_rad_s'):
        r[k+'_rms_deg_s']=a.rms(np.rad2deg(d[k][m]))
    r['angle_mean_deg']=float(np.mean(np.rad2deg(d['observer_estimate_rad'][m])))
    r['wheel_rms_rpm']=a.rms(d['wheel_rpm'][m])
    r['current_rms_a']=a.rms(d['iq_ma'][m])*.001
    r['reference_slope_deg_s']=float(np.polyfit(t,np.rad2deg(d['lqr_reference_rad'][m]),1)[0])
    r['observer_raw_difference_peak_deg']=float(np.max(abs(np.rad2deg(d['observer_estimate_rad'][m]-d['roll_rad'][m]))))
    return r

def event(d,lo,hi):
    t=a.time(d);starts=[float(t[np.flatnonzero(a.mask(d,lo,hi)&(abs(d['torque_cmd_nm'])>thr))[0]]) for thr in (.08,.12,.16)]
    start=starts[1];r=state(d,start-2,start+8)
    r.update(onset_s=start,onset_threshold_sensitivity_s=starts,pre=state(d,start-12,start-2),
             after=state(d,start+15,start+35),recovery=a.recovery(d,start))
    rs=[a.recovery(d,s) for s in starts]
    r['recovery_sensitivity']={key:[min(z[key]['recovery_s'] for z in rs if z[key]['recovery_s'] is not None),max(z[key]['recovery_s'] for z in rs if z[key]['recovery_s'] is not None)] if any(z[key]['recovery_s'] is not None for z in rs) else None for key in rs[0]}
    m=a.mask(d,start-2,start+8);fl=d['lqr_flags'][m].astype(int)
    r['clip_occupancy_s']=int(np.sum((fl&8)!=0))*.002
    r['raw_torque_peak_nm']=float(np.max(abs(d['lqr_raw_nm'][m])))
    r['current_peak_a']=float(np.max(abs(d['iq_ma'][m]))*.001)
    r['wheel_increment_peak_rpm']=float(np.max(abs(d['wheel_rpm'][m]-r['pre']['wheel_mean_rpm'])))
    r['signed_wheel_at_abs_peak_rpm']=float(d['wheel_rpm'][m][np.argmax(abs(d['wheel_rpm'][m]))])
    early=a.mask(d,start-.5,start+1.3)
    r['initial_wheel_min_max_rpm']=[float(np.min(d['wheel_rpm'][early])),float(np.max(d['wheel_rpm'][early]))]
    return r

def main():
    results={'user_conditions':'J1 then J2; same previous heavy object and same placement, left/right60s, hands off except placing/removing, FOC/mechanics unchanged.',
             'files':{},'comparison':{},'methods':{'onset':'First abs command >0.12Nm within isolated transition window; sensitivity0.08/0.16. Not hand contact timestamps.',
              'recovery':'First start of 5s retained-sample dwell; thresholds100rpm,0.05deg control error,0.3deg/s filtered or raw q; gap>50ms resets. No guarantee in missing samples.',
              'normalization':'Wheel excursion / absolute equilibrium-reference step; partial normalization of effective load only, not measured force or causal controller gain.',
              'spectra':'5s nonoverlapping Hann windows, linearly interpolated2ms and4ms sensitivity, mean removed; not current calibration; no independent-trial CI.'}}
    data={};sp={}
    for name,path in FILES.items():
        print('READ',name,flush=True);d=a.load(path);data[name]=d;t=a.time(d);cfg=a.config(path)
        audit=a.audit(path)
        r={'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'config':cfg,'audit':audit,
           'quality':json.loads(path.with_suffix('.quality.json').read_text()),'duration_s':float(t[-1]),
           'faults':np.unique(d['faults']).astype(int).tolist(),'events':{},'holds':{}}
        for en,(lo,hi) in zip(EVENTS,WINDOWS[name]):r['events'][en]=event(d,lo,hi)
        aux={k:a.load(path.with_suffix('.'+k+'.csv')) for k in ('fast','equilibrium','motion')}
        for en,ev in r['events'].items():
            for key in ('fast','equilibrium'):
                dd=aux[key];tt=a.time(dd,d['tick'][0]);m=(tt>=ev['onset_s']-2)&(tt<ev['onset_s']+8)
                fl=dd['flags'][m].astype(int)
                if key=='fast':ev['fast_peak_nm']=float(np.max(abs(dd['applied_nm'][m])));ev['fast_limit_samples']=int(np.sum((fl&16)!=0))
                else:ev['reference_flags']={n:int(np.sum((fl&b)!=0)) for n,b in [('range',512),('slew',1024),('torque_guard',32768),('wheel_reserve',65536)]}
        for side in ('L','R'):
            load=r['events']['load_'+side];rel=r['events']['release_'+side];end=rel['onset_s']
            h=state(d,end-25,end-5);h['duration_s']=end-load['onset_s'];h['reference_shift_deg']=h['reference_mean_deg']-load['pre']['reference_mean_deg']
            h['window_sensitivity']={str(length):state(d,end-5-length,end-5) for length in (15,25,30)}
            r['holds'][side]=h
            load['reference_step_deg']=h['reference_shift_deg']
            rel['reference_step_deg']=rel['after']['reference_mean_deg']-rel['pre']['reference_mean_deg']
            for ev in (load,rel):ev['wheel_increment_per_reference_deg']=ev['wheel_increment_peak_rpm']/abs(ev['reference_step_deg'])
        r['quiet']={}
        last=r['events']['release_R']['onset_s']
        stages={'pre':(30,r['events']['load_L']['onset_s']-8),'hold_L':tuple(r['holds']['L']['window_s']),
                'between':(r['events']['release_L']['onset_s']+20,r['events']['load_R']['onset_s']-8),
                'hold_R':tuple(r['holds']['R']['window_s']),'post':(last+20,min(last+55,t[-1]-2))}
        for stage,(lo,hi) in stages.items():
            r['quiet'][stage]=state(d,lo,hi)
            for step in (.002,.004):
                val,ps=spectra(d,lo,hi,step);r['quiet'][stage]['spectrum_'+str(step)]=val
                if step==.002:sp[name,stage]=ps
        mot=aux['motion'];rear=mot.get('rear_actual_rpm',np.array([]));rear=rear[np.isfinite(rear)]
        r['rear_peak_rpm']=float(max(abs(rear))) if len(rear) else None
        of=d['observer_flags'].astype(int);valid=d['mode']==2
        r['observer']={'hard_limit_samples':int(np.sum(valid&((of&256)!=0))),
            'prediction_warning_samples':int(np.sum(valid&((of&4096)!=0))),
            'warning_first_s':float(t[np.flatnonzero(valid&((of&4096)!=0))[0]]) if np.any(valid&((of&4096)!=0)) else None,
            'max_disagreement_deg':float(max(abs(np.rad2deg(d['observer_estimate_rad'][valid]-d['roll_rad'][valid]))))}
        r['observer']['early_quiet']=[]
        for lo,hi in ((20,26),(26,35),(35,45),(45,55),(60,78)):
            m=a.mask(d,lo,hi);diff=np.rad2deg(d['observer_estimate_rad'][m]-d['roll_rad'][m])
            r['observer']['early_quiet'].append(dict(window_s=[lo,hi],raw_angle_span_deg=float(np.rad2deg(np.ptp(d['roll_rad'][m]))),
                difference_mean_deg=float(np.mean(diff)),difference_peak_deg=float(max(abs(diff))),
                raw_rate_mean_deg_s=float(np.mean(np.rad2deg(d['rate_rad_s'][m]))),
                updated_fraction=float(np.mean((of[m]&1024)!=0)),held_fraction=float(np.mean((of[m]&8192)!=0))))
        # Same-tick fast sidecar independently reconstructs the injected target.
        s=cfg.get('lqr.response_scale',1);g=1.1 if cfg.get('lqr.feedback_profile',0)==1 else 1.;qg=1.15 if g>1 else 1
        mem=1-s*(1-.9624025050933873);ang=s*4.814332377644679*g;rate=s*1.1485699847787554*qg;wheel=s*.00014253052374603898*cfg['lqr.wheel_scale']
        f=aux['fast'];ii=np.searchsorted(d['tick'],f['tick']);ok=(ii<len(t));ok[ok]&=d['tick'][ii[ok]]==f['tick'][ok];ok&=(f['flags'].astype(int)&4)!=0
        ids=ii[ok];raw=mem*d['lqr_previous_nm'][ids]+ang*(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids])+rate*d['rate_filtered_rad_s'][ids]+wheel*d['lqr_wheel_rad_s'][ids]
        errors=abs((d['lqr_raw_nm'][ids]-raw)/(1-mem)-f['applied_nm'][ok])
        r['same_tick_fast']={'samples':len(ids),'max_error_nm':float(max(errors))}
        assert audit['passed'],(name,audit)
        assert max(errors)<2e-5
        results['files'][name]=r
        print(name,[(en,round(ev['onset_s'],3),round(ev['wheel_peak_rpm'],1),round(ev['clip_occupancy_s'],3),ev['recovery']['joint_filtered']['recovery_s']) for en,ev in r['events'].items()],flush=True)
    c1=results['files']['J1']['config'];c2=results['files']['J2']['config']
    results['config_diff_J1_J2']={k:[c1[k],c2[k]] for k in c1 if c1[k]!=c2[k]}
    for en in EVENTS:
        x=results['files']['J1']['events'][en];y=results['files']['J2']['events'][en]
        results['comparison'][en]={k:100*(y[k]/x[k]-1) for k in ('wheel_peak_rpm','wheel_increment_peak_rpm','wheel_increment_per_reference_deg','torque_peak_nm','control_error_peak_deg')}
        results['comparison'][en]['recovery_delta_s']=y['recovery']['joint_filtered']['recovery_s']-x['recovery']['joint_filtered']['recovery_s']
    (OUT/'metrics.json').write_text(json.dumps(results,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
    fig,axs=plt.subplots(4,2,figsize=(14,10),sharex='col',layout='constrained')
    for col,name in enumerate(('J1','J2')):
        d=data[name];t=a.time(d);idx=np.flatnonzero(a.mask(d,20,t[-1]))[::5]
        axs[0,col].plot(t[idx],d['wheel_rpm'][idx]);axs[0,col].set_title(name+' / same heavy object')
        axs[1,col].plot(t[idx],np.rad2deg(d['observer_estimate_rad'][idx]),label='Observer angle')
        axs[1,col].plot(t[idx],np.rad2deg(d['lqr_reference_rad'][idx]),label='Reference');axs[1,col].legend()
        axs[2,col].plot(t[idx],d['torque_cmd_nm'][idx]);axs[2,col].set_ylim(-1.7,1.7)
        axs[3,col].plot(t[idx],np.rad2deg(d['observer_estimate_rad'][idx]-d['lqr_reference_rad'][idx]))
        for row,ylabel in enumerate(('Wheel rpm','Angle deg','Command Nm','Control error deg')):
            axs[row,col].set_ylabel(ylabel);axs[row,col].grid(alpha=.2)
            for ev in results['files'][name]['events'].values():axs[row,col].axvline(ev['onset_s'],color='gray',ls=':',alpha=.5)
        axs[3,col].set_xlabel('Seconds from capture first tick')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(3,4,figsize=(16,9),sharex=True,layout='constrained')
    for col,en in enumerate(EVENTS):
        for name,color in [('P2_previous','#777777'),('J1','#336B87'),('J2','#D47A30')]:
            d=data[name];ev=results['files'][name]['events'][en];t=a.time(d)-ev['onset_s'];m=(t>=-2)&(t<12);ids=np.flatnonzero(m)[::3]
            axs[0,col].plot(t[ids],d['wheel_rpm'][ids],label=name,color=color)
            axs[1,col].plot(t[ids],d['torque_cmd_nm'][ids],color=color)
            axs[2,col].plot(t[ids],np.rad2deg(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids]),color=color)
        axs[0,col].set_title(en);axs[2,col].set_xlabel('Seconds from response onset')
        for row,label in enumerate(('Wheel rpm','Command Nm','Control error deg')):axs[row,col].set_ylabel(label);axs[row,col].grid(alpha=.2)
    axs[0,0].legend();fig.savefig(OUT/'events.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(1,3,figsize=(13,4),layout='constrained')
    for ax,stage in zip(axs,('pre','hold_R','post')):
        for name,color in [('J1','#336B87'),('J2','#D47A30')]:
            f,p=sp[name,stage];m=(f>=.2)&(f<=80);ax.loglog(f[m],np.sqrt(p[m]),label=name,color=color)
        ax.set(title=stage,xlabel='Hz',ylabel='Torque bin RMS (Nm)');ax.grid(alpha=.2);ax.legend()
    fig.savefig(OUT/'spectra.png',dpi=150);plt.close(fig)
    print(json.dumps(results['comparison'],indent=2))

if __name__=='__main__':main()
