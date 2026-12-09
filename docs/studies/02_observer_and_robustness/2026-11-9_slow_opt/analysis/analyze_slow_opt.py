"""Ki110 capture audit, seven user-confirmed short pushes, and slow tail.

No source/controller edits. Uses measured output strength, never equal force.
"""
from pathlib import Path
import json,sys,hashlib,importlib.util
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];EXP=OUT.parent
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
ring=module('slow_ring',ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py')
def read(p):return json.loads(p.read_text(encoding='utf8'))
def span(x):
    x=np.asarray(x);x=x[np.isfinite(x)]
    return np.quantile(x,[0,.5,1]).tolist() if len(x) else None

def main():
    paths=list(EXP.glob('*_K106_RL15_slow_Ki110_*.csv'));assert len(paths)==1;p=paths[0]
    lines,d,quality,end=load_audited(p)
    c=ConfigMetadata()
    for line in lines:c.feed(line)
    assert c.complete();c=c.values
    assert all(s in lines for s in read(p.with_suffix('.config.json'))['metadata'])
    old=read(ROOT/'experiments/2026-11-9_damping_next/analysis/results.json')['records'][1]
    diff={k:[old['config'][k],v] for k,v in c.items() if old['config'][k]!=v}
    assert set(diff)=={'slow.ki'}
    qfile=read(p.with_suffix('.quality.json'))
    for k in ['received_samples','mcu_dropped','unavailable_transmitted','crc_errors']:assert quality[k]==qfile[k]
    t=(d['ms']-d['ms'][0])*.001
    v=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
    f=d['dynamic_flags'].astype(int);of=d['observer_flags'].astype(int)
    q=d['rate_filtered_rad_s']*DEG;angle=d['observer_estimate_rad']*DEG
    adj=np.r_[False,np.diff(d['tick'])==1];good=v&adj&((f&6)==0)
    omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    b=(d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])+c['dynamic.w']/c['dynamic.k']*omega)*DEG;b[~good]=np.nan
    step=np.r_[np.nan,np.diff(b)];pairs=good&np.r_[False,good[:-1]]
    gate=(abs(q)>c['slow.rate_gate_deg_s'])|(abs(angle-d['dynamic_roll_ref_rad']*DEG)>c['slow.angle_gate_deg'])|((f&62)!=0)
    frozen=pairs&np.r_[False,gate[:-1]]
    raw=c['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s']
    uerr=float(np.max(abs(np.clip(raw[v],-c['limit.torque_nm'],c['limit.torque_nm'])-d['base_nm'][v])))
    ref=np.clip(c['dynamic.k']/c['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad']),-c['limit.rate_ref_rad_s'],c['limit.rate_ref_rad_s'])
    rerr=float(np.max(abs(ref[v]-d['dynamic_rate_ref_rad_s'][v])))
    freezeerr=float(np.max(abs(step[frozen]),initial=0));maxstep=float(np.max(abs(step[pairs])))
    assert uerr<1e-6 and rerr<1e-6 and freezeerr<2e-7
    assert maxstep<c['slow.slew_deg_s']*.002+2e-7
    # This record has two pushes 9.96 s apart. The old 10 s separation
    # suppressed one real event; 5 s plus review retains all seven.
    peaks,_=find_peaks(np.where(v,abs(q),0),height=.6,prominence=.4,distance=2500)
    peaks=peaks[t[peaks]>15]
    print('DETECTED',[(round(float(t[k]),3),round(float(q[k]),3)) for k in peaks],flush=True)
    assert len(peaks)==7,'Review detection against user-confirmed seven short pushes'
    events=[]
    for n,k in enumerate(peaks,1):
        at=float(t[k]);tt=t-at;sg=float(np.sign(q[k]));q0=float(abs(q[k]))
        post_end=min(10.,float(t[peaks[n]]-at-.75)) if n<len(peaks) else 10.
        pre=v&(tt>=-3)&(tt<-1);post=v&(tt>=6)&(tt<post_end)
        ap=float(np.median(angle[pre]));atp=float(np.median(angle[post]));qp=float(np.median(q[pre]));wp=float(np.median(d['wheel_rpm'][pre]))
        first=v&(tt>=-.5)&(tt<1);rev=v&(tt>=.15)&(tt<4);ev=v&(tt>=-.5)&(tt<8)
        refs={}
        for name,base in dict(pre=np.full(len(t),ap),post=np.full(len(t),atp),linear_bridge=ap+(atp-ap)*np.clip((tt+2)/10,0,1)).items():
            peak=float(max(sg*(angle[first]-base[first])));back=float(max(0,max(-sg*(angle[rev]-base[rev]))))
            refs[name]=dict(first_deg=peak,ratio=back/peak,recovery_s=ring.settling(t,v,(abs(angle-base)<=.05)&(abs(q)<=.3),at))
        qrel=sg*(q-qp)
        fits=[ring.fit_mode(tt[v],qrel[v],start,stop,trend) for start,stop in [(.35,2.5),(.5,3),(.7,3.5)] for trend in [False,True]]
        excursion=float(max(abs(d['wheel_rpm'][ev]-wp)));firstpeak=refs['pre']['first_deg']
        early=good&(tt>=0)&(tt<2)
        events.append(dict(number=n,anchor_s=at,direction=sg,q_initial_deg_s=q0,pre_rpm=wp,pre_slow_deg=float(np.nanmedian(b[pre])),
            first_deg=firstpeak,first_per_q_s=firstpeak/q0,reverse_ratio=refs['pre']['ratio'],recovery_s=refs['pre']['recovery_s'],
            references=refs,post_reference_window_s=[6.,post_end],baseline_shift_deg=atp-ap,wheel_excursion_rpm=excursion,wheel_per_initial_q=excursion/q0,
            peak_abs_rpm=float(max(abs(d['wheel_rpm'][ev]))),peak_torque_nm=float(max(abs(d['torque_cmd_nm'][ev]))),
            actual_saturated_s=float(np.sum(ev&((f&16)!=0))*.002),raw_torque_peak_nm=float(max(abs(raw[ev]))),
            iae_per_first_s=float(np.trapezoid(abs(angle[ev]-ap),t[ev])/firstpeak),
            early_slow_range_deg=float(np.nanmax(b[early])-np.nanmin(b[early])),primary_fit=fits[3],mode_fits=fits))
    windows={}
    last=float(t[peaks[-1]])
    specs=[('pre_push',20,float(t[peaks[0]])-5),('after_last_recovery',last+10,float(t[-1])),('last60',float(t[-1])-60,float(t[-1]))]
    specs += [(f'block_{lo}',lo,min(lo+20,float(t[-1]))) for lo in range(20,int(t[-1]),20)]
    for label,lo,hi in specs:
        m=v&(t>=lo)&(t<hi)
        if not m.any():continue
        w=d['wheel_rpm'][m];s=b[m];valids=s[np.isfinite(s)]
        windows[label]=dict(time_s=[lo,hi],samples=int(m.sum()),wheel_rpm=span(w),abs_rpm_mean=float(np.mean(abs(w))),
            abs_rpm_p95=float(np.quantile(abs(w),.95)),rpm_std=float(np.std(w)),fraction_above_200=float(np.mean(abs(w)>200)),
            slow_deg=span(s),slow_at_limit_fraction=float(np.mean(abs(valids)>=c['slow.limit_deg']-1e-5)),
            motion_sat_gate_fraction=float(np.mean(gate[m])),observer_timeout_fraction=float(np.mean((of[m]&4096)!=0)),
            observer_uncertain_fraction=float(np.mean((of[m]&2048)!=0)),
            observer_raw_difference_deg=span(angle[m]-d['roll_rad'][m]*DEG),
            gyro_mean_deg_s=float(np.mean(d['rate_rad_s'][m])*DEG),qf_rms_deg_s=float(np.sqrt(np.mean(q[m]**2))),
            actual_torque_clip_s=float(np.sum(m&((f&16)!=0))*.002))
    metrics=['q_initial_deg_s','first_deg','first_per_q_s','reverse_ratio','recovery_s','wheel_per_initial_q','peak_torque_nm','iae_per_first_s']
    summary={key:float(np.median([8 if e[key] is None else e[key] for e in events])) for key in metrics}
    comparison={key:dict(old=old['event_medians'][key],new=summary[key],relative=summary[key]/old['event_medians'][key]-1) for key in metrics}
    fitmedian={key:span([np.median([e['mode_fits'][j][key] for e in events]) for j in range(6)]) for key in ['sigma','frequency_hz']}
    result=dict(file=p.name,config=c,config_diff=diff,quality=quality,end=end,duration_s=float(t[-1]),max_gap_ms=float(max(np.diff(t))*1000),
        first_valid_s=float(t[v][0]),controller_error_nm=uerr,reference_error_rad_s=rerr,freeze_step_error_deg=freezeerr,max_step_deg=maxstep,
        slow_range_deg=span(b[v]),events=events,event_medians=summary,recovery_censored_count=sum(e['recovery_s'] is None for e in events),
        old_RL15_comparison=comparison,mode_median_window_sensitivity=fitmedian,windows=windows,
        user_context='Seven alternating same-position short pushes, release immediately, no other touches or configuration changes. Confirmed in conversation.',
        hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
    np.savez_compressed(OUT/'audited_arrays.npz',**d,t=t,valid=v,slow_applied_deg=b,slow_gate=gate)
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    fig,axes=plt.subplots(5,1,figsize=(13,12),sharex=True,layout='constrained')
    ids=np.flatnonzero(v)[::5]
    axes[0].plot(t[ids],d['wheel_rpm'][ids],lw=.7);axes[0].axhline(0,color='gray',lw=.6)
    axes[1].plot(t[ids],b[ids],lw=.8);axes[1].axhline(-.1,color='red',ls='--');axes[1].axhline(.1,color='red',ls='--')
    axes[2].plot(t[ids],angle[ids],label='Observer',lw=.8);axes[2].plot(t[ids],d['roll_rad'][ids]*DEG,label='Raw roll',alpha=.6,lw=.7);axes[2].legend()
    axes[3].plot(t[ids],q[ids],lw=.7)
    axes[4].plot(t[ids],d['torque_cmd_nm'][ids],lw=.7)
    for ax,label in zip(axes,['Wheel rpm','Slow correction (deg)','Angle (deg)','LP8 rate (deg/s)','Torque (nominal Nm)']):
        ax.set_ylabel(label);ax.grid(alpha=.2)
        for e in events:ax.axvline(e['anchor_s'],color='gray',alpha=.3)
        ax.axvspan(last+10,t[-1],color='green',alpha=.06)
    axes[-1].set_xlabel('Time from first sample (s)');axes[0].set_title('Ki110: seven short pushes; green = tail after last recovery')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    print(json.dumps({k:result[k] for k in ['duration_s','config_diff','slow_range_deg','event_medians','old_RL15_comparison','windows']},indent=2),flush=True)

if __name__=='__main__':main()
