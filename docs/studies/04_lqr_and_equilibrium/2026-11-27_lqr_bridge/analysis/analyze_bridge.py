"""New-FOC bridge audit. Raw captures remain immutable; no hardware commands.

Manual force is unmeasured. Frozen-model predictions are conditional on release
before the selected initialization offset. Model envelopes are not confidence CIs.
"""
from pathlib import Path
import sys, json, re, hashlib, importlib.util
import numpy as np
OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.append(str(ROOT / 'build/research_deps'))
from scipy.signal import find_peaks, welch
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG = 180/np.pi

def module(name, path):
    spec=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def read(p): return json.loads(p.read_text(encoding='utf8'))
def span(v): return np.quantile(v,[0,.5,1]).tolist() if len(v) else None
def rms(v): return float(np.sqrt(np.mean(np.asarray(v)**2)))
def save(name,obj): (OUT/name).write_text(json.dumps(obj,indent=2,allow_nan=False),encoding='utf8')

sim=module('bridge_old_sim', ROOT/'experiments/2026-11-9_robustness_RL15/analysis/nonlinear/analyze_nonlinear.py')
ring=module('bridge_ring',ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py')

def load():
    p=next(OUT.parent.glob('*_current_controller_new_foc_*.csv'))
    # Exclude auxiliary CSVs, which have a further suffix.
    p=next(p for p in OUT.parent.glob('*.csv') if p.stem.endswith('622631'))
    with p.open(encoding='utf8') as f:
        header=next(i for i,l in enumerate(f) if l.startswith('tick,'))
    a=np.genfromtxt(p,delimiter=',',names=True,comments='#',skip_header=header)
    d={k:a[k] for k in a.dtype.names};d['t']=(d['ms']-d['ms'][0])/1000
    c={}
    for line in read(p.with_suffix('.config.json'))['metadata']:
        m=re.match(r'# cfg (\S+)=(\S+)',line)
        if m:c[m[1]]=float(m[2])
    d['valid']=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)
    d['omega']=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    d['slow']=d['dynamic_roll_ref_rad']-c['reference.trim_deg']/DEG+c['dynamic.w']/c['dynamic.k']*d['omega']
    return p,d,c

def main():
    p,d,c=load();t=d['t'];valid=d['valid'];q=d['rate_filtered_rad_s']*DEG;th=d['observer_estimate_rad']*DEG
    ix,_=find_peaks(np.where(valid&(t>30),abs(q),0),height=1,distance=5000,prominence=.7)
    events=[]
    for number,i in enumerate(ix,1):
        anchor=t[i];tt=t-anchor;sg=np.sign(q[i]);pre=valid&(tt>=-3)&(tt<-1);post=valid&(tt>=6)&(tt<10)
        base=np.median(th[pre]);baseq=np.median(q[pre]);basew=np.median(d['wheel_rpm'][pre]);q0=abs(q[i]-baseq)
        window=valid&(tt>=-.5)&(tt<8);first=valid&(tt>=-.5)&(tt<1);rev=valid&(tt>=.15)&(tt<4)
        refs={}
        for label,b in [('pre',base),('post',np.median(th[post]))]:
            peak=float(np.max(sg*(th[first]-b)));back=float(max(0,np.max(-sg*(th[rev]-b))))
            m3=valid&(tt>=0)&(tt<3)
            refs[label]=dict(first_deg=peak,reverse_deg=back,reverse_ratio=back/peak,
                iae3_deg_s=float(np.trapezoid(abs(th[m3]-b),t[m3])),
                recovery_s=ring.settling(t,valid,(abs(th-b)<=.05)&(abs(q-baseq)<=.3),anchor))
        fits=[ring.fit_mode(tt[valid],sg*(q[valid]-baseq),start,end,trend) for start,end in [(.3,2.5),(.5,3),(.7,3.5)] for trend in [False,True]]
        flags=d['dynamic_flags'].astype(int)
        events.append(dict(number=number,anchor_s=float(anchor),direction=float(sg),pre_rpm=float(basew),pre_angle_deg=float(base),
            q_initial_deg_s=float(q0),raw_rate_peak_deg_s=float(max(abs(d['rate_rad_s'][first]))*DEG),
            reference_metrics=refs,gyro_recovery_s=ring.settling(t,valid,abs(q-baseq)<=.3,anchor),
            wheel_excursion_rpm=float(max(abs(d['wheel_rpm'][window]-basew))),peak_abs_rpm=float(max(abs(d['wheel_rpm'][window]))),
            peak_torque_nm=float(max(abs(d['torque_cmd_nm'][window]))),clipped_received_s=float(np.sum(window&((flags&16)!=0))*.002),
            max_gap_ms=float(max(np.diff(t[window]))*1000),slow_change_first2_deg=float(np.ptp(d['slow'][valid&(tt>=.3)&(tt<2.3)]))*DEG,
            fits=fits))
    # One-step reconstruction uses consecutive received ticks only.
    m=valid&np.r_[False,valid[:-1]]&np.r_[False,np.diff(d['tick'])==1]
    b,a=sim.lp(c['filter.rate.cutoff_hz']);qf=d['rate_filtered_rad_s'];raw=d['rate_rad_s'];qs=d['rate_slow_rad_s']
    errf=b*(raw+np.r_[raw[0],raw[:-1]])+a*np.r_[qf[0],qf[:-1]]-qf
    b,a=sim.lp(c['dynamic.cutoff_hz']);errs=b*(qf+np.r_[qf[0],qf[:-1]])+a*np.r_[qs[0],qs[:-1]]-qs
    rr=np.clip(c['dynamic.k']/c['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad']),-c['limit.rate_ref_rad_s'],c['limit.rate_ref_rad_s'])
    uhat=np.clip(c['dynamic.rate_high']*(qf-rr)+(c['dynamic.rate_low']-c['dynamic.rate_high'])*qs,-c['limit.torque_nm'],c['limit.torque_nm'])
    audits=dict(consecutive_samples=int(m.sum()),lp8_max_rad_s=float(max(abs(errf[m]))),shelf_max_rad_s=float(max(abs(errs[m]))),
        command_replay_max_nm=float(max(abs(uhat[m]-d['torque_cmd_nm'][m]))),observer_prediction_max_deg=float(max(abs((np.r_[d['observer_estimate_rad'][0],d['observer_estimate_rad'][:-1]]+raw*.002-d['observer_predicted_rad'])[m])))*DEG)
    # Separate startup, established baseline and final recovery.
    quiet=[]
    for name,start,end in [('baseline',30,85),('last',205,225)]:
        sel=valid&(t>=start)&(t<end)
        quiet.append(dict(name=name,start=start,end=end,n=int(sel.sum()),roll_median_deg=float(np.median(th[sel])),roll_std_deg=float(np.std(th[sel])),
            rate_lp_rms_deg_s=rms(q[sel]),rate_raw_rms_deg_s=rms(raw[sel])*DEG,wheel_rpm=span(d['wheel_rpm'][sel]),
            torque_rms_nm=rms(d['torque_cmd_nm'][sel]),slow_deg=span(d['slow'][sel]*DEG),
            iq_error_same_row_rms_ma=rms(d['iq_ma'][sel]-d['iq_cmd_ma'][sel]),bus_mv=span(d['vbus_mv'][sel])))
    # Spectrum only uses uninterrupted 2.048 s windows. No gap filling.
    spectra=[]
    for name,start,end in [('baseline',30,85),('last',205,225)]:
        sel=valid&(t>=start)&(t<end);ids=np.flatnonzero(sel);chunks=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
        ps=[]
        for chunk in chunks:
            for j in range(0,len(chunk)-1023,1024):
                block=chunk[j:j+1024];f,P=welch(np.vstack([raw[block]*DEG,d['torque_cmd_nm'][block]]),fs=500,nperseg=1024,axis=1)
                ps.append(P)
        if ps:
            P=np.mean(ps,axis=0);spectra.append(dict(name=name,windows=len(ps),bands={f'{lo}_{hi}':np.sqrt(np.trapezoid(P[:,(f>=lo)&(f<=hi)],f[(f>=lo)&(f<=hi)],axis=1)).tolist() for lo,hi in [(1,10),(10,40),(40,100)]}))
    # Frozen historical ensemble, never refit to these six events.
    old=read(sim.OUT/'frozen_validation.json');new=read(sim.OUT/'refined_validation.json')
    models=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0)
    models=np.vstack([old['frozen_models'][0],models])
    rec=dict(d=d,c=c);rollouts=[]
    fig,axs=plt.subplots(3,2,figsize=(13,10),layout='constrained')
    for e in events:
        for off in [.15,.3,.6]:
            ts,y,init=sim.simulate(rec,e,off,models)
            # Score only actual received sample times; interpolate model outputs,
            # never fabricate missing measured data.
            mask=valid&(t>=ts[0])&(t<=ts[-1]);actual=np.column_stack([d[k][mask] for k in ['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm']])
            pred=np.stack([np.column_stack([np.interp(t[mask],ts,y[:,j,k]) for k in range(4)]) for j in range(len(models))],axis=1)
            er=np.sqrt(np.mean((pred-actual[:,None,:])**2,axis=0))
            rollouts.append(dict(event=e['number'],offset=off,rate_nrmse=span(er[:,1]*DEG/e['q_initial_deg_s']),angle_rmse_deg=span(er[:,0]*DEG),wheel_rmse_rpm=span(er[:,2]),center_rate_nrmse=float(er[0,1]*DEG/e['q_initial_deg_s'])))
            if off==.3:
                col=(e['number']-1)%2;factor=[DEG,DEG,1]
                for k in range(3):
                    shift=init['pretheta'] if k==0 else (e['pre_rpm'] if k==2 else 0)
                    # Show representative opposite-direction pushes only.
                    if e['number'] in [3,4]:
                        ax=axs[k,col];ax.fill_between(ts-e['anchor_s'],(y[:,:,k].min(axis=1)-shift)*factor[k],(y[:,:,k].max(axis=1)-shift)*factor[k],alpha=.25,label='Frozen model envelope')
                        ax.plot(t[mask]-e['anchor_s'],(actual[:,k]-shift)*factor[k],color='black',label='Measured')
                        ax.plot(ts-e['anchor_s'],(y[:,0,k]-shift)*factor[k],label='Old center')
                        ax.set_title(f'Push {e["number"]}');ax.grid(alpha=.25)
        print('Frozen validation event',e['number'],flush=True)
    for ax,label in zip(axs[:,0],['Angle from pre-push (deg)','LP8 rate (deg/s)','Wheel change (rpm)']):ax.set_ylabel(label)
    for ax in axs[-1]:ax.set_xlabel('Time since rate peak (s)')
    axs[0,0].legend(fontsize=8);fig.savefig(OUT/'frozen_validation.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(5,1,figsize=(13,12),sharex=True,layout='constrained')
    for ax,key,factor,label in zip(axs,['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm','slow'],[DEG,DEG,1,1,DEG],['Observer roll (deg)','LP8 rate (deg/s)','Wheel (rpm)','Command (nominal Nm)','Slow reference (deg)']):
        ax.plot(t[valid][::5],d[key][valid][::5]*factor,lw=.7);ax.set_ylabel(label);ax.grid(alpha=.25)
        for e in events:ax.axvline(e['anchor_s'],color='tab:red',alpha=.35)
    axs[-1].set_xlabel('Seconds since recording start');fig.savefig(OUT/'bridge_overview.png',dpi=150);plt.close(fig)
    quality=read(p.with_suffix('.quality.json'))
    aux=np.genfromtxt(p.with_suffix('.momentum.csv'),delimiter=',',names=True);am=(aux['ms']>=d['ms'][valid][0])
    result=dict(source=p.name,config=c,quality=quality,replay=audits,duration_s=float(t[-1]),balance_start_s=float(t[valid][0]),
        lost_sample_fraction=quality['sample_tick_gaps']/(quality['received_samples']+quality['sample_tick_gaps']),
        faults=int(np.count_nonzero(d['faults'])),actual_injection_max_nm=float(max(abs(d['applied_nm']))),
        momentum_max_gain=float(max(aux['gain'][am])),max_abs_wheel_rpm=float(max(abs(d['wheel_rpm'][valid]))),
        quiet=quiet,spectra=spectra,events=events,frozen_distinct_models=len(models)-1,frozen_rollouts=rollouts,
        frozen_summary={str(off):span([r['rate_nrmse'][1] for r in rollouts if r['offset']==off]) for off in [.15,.3,.6]},
        source_hash=hashlib.sha256(p.read_bytes()).hexdigest())
    save('bridge_results.json',result)
    np.savez_compressed(OUT/'bridge_arrays.npz',**d)
    print(json.dumps({k:result[k] for k in ['replay','quiet','spectra','frozen_summary','momentum_max_gain','max_abs_wheel_rpm']},indent=2))
    print('EVENTS',json.dumps([{k:v for k,v in e.items() if k!='fits'} for e in events],indent=2))

if __name__=='__main__': main()
