"""Six unassisted short pushes and one manually assisted prolonged-force event.

Episode 7 is excluded from autonomous recovery, modal fitting and performance
medians. Saturation/current/rate limits are audited independently of the hand.
"""
from pathlib import Path
import json,sys,importlib.util,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def read(p):return json.loads(p.read_text(encoding='utf8'))
def span(v):return np.quantile(v,[0,.5,1]).tolist() if len(v) else None
ring=module('robust_ring',ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py')
auditmod=module('robust_intervals',OUT/'audit_capture.py')


def main():
    audit=read(OUT/'audit.json');z=np.load(OUT/'audited_arrays.npz');d={k:z[k] for k in z.files}
    for ext,digest in audit['hashes'].items():
        assert hashlib.sha256((OUT.parent/audit['file']).with_suffix(ext).read_bytes()).hexdigest()==digest
    t=d['t'];valid=d['valid'];cfg=audit['config'];deg=180/np.pi
    angle=d['observer_estimate_rad']*deg;q=d['rate_filtered_rad_s']*deg
    flags=d['dynamic_flags'].astype(int)
    r_raw=cfg['dynamic.k']/cfg['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad'])
    raw=cfg['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(cfg['dynamic.rate_low']-cfg['dynamic.rate_high'])*d['rate_slow_rad_s']
    uerr=float(max(abs(np.clip(raw[valid],-cfg['limit.torque_nm'],cfg['limit.torque_nm'])-d['base_nm'][valid])))
    assert uerr<1e-6
    assert np.max(abs((d['nominal_raw_nm']+d['dynamic_added_nm']-raw)[valid]))<1e-6
    assert np.max(abs((np.clip(r_raw,-.5,.5)-d['dynamic_rate_ref_rad_s'])[valid]))<1e-6
    cont=np.r_[False,np.diff(d['tick'])==1];reconstruct=valid&cont&((flags&6)==0)
    omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    slow=(d['dynamic_roll_ref_rad']-np.deg2rad(cfg['reference.trim_deg'])+cfg['dynamic.w']/cfg['dynamic.k']*omega)*deg
    slow[~reconstruct]=np.nan
    step=np.r_[np.nan,np.diff(slow)];pair=reconstruct&np.r_[False,reconstruct[:-1]]
    gate=(abs(q)>cfg['slow.rate_gate_deg_s'])|(abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*deg>cfg['slow.angle_gate_deg'])|((flags&62)!=0)
    frozen=pair&np.r_[False,gate[:-1]];freeze_error=float(max(abs(step[frozen])))
    assert freeze_error<2e-7
    sat=valid&((flags&16)!=0)
    # A plateau sample requires the same clipping sign continuously for 20 ms,
    # avoiding transition/telemetry-lag samples when assessing measured Iq.
    same=np.sign(d['torque_cmd_nm']);plateau=np.zeros(len(t),bool)
    for k in range(10,len(t)):
        plateau[k]=bool(sat[k] and sat[k-10:k+1].all() and (np.diff(d['tick'][k-10:k+1])==1).all() and (same[k-10:k+1]==same[k]).all())
    previous=read(ROOT/'experiments/2026-11-9_damping_next/analysis/results.json')['records'][1]
    previous_mode=read(ROOT/'experiments/2026-11-9_damping_next/analysis/validation.json')['shared_modes'][1]
    p_sigma=previous_mode['sigma'];p_freq=previous_mode['frequency_hz']
    events=[]
    peaks=[p for p in audit['detected_peaks'] if p['time_s']<200]
    assert len(peaks)==6
    fig,axes=plt.subplots(3,2,figsize=(14,10),layout='constrained')
    for n,p in enumerate(peaks,1):
        anchor=p['time_s'];tt=t-anchor;direction=float(np.sign(p['signed_q_deg_s']));q0=abs(p['signed_q_deg_s'])
        pre=valid&(tt>=-3)&(tt<-1);post=valid&(tt>=6)&(tt<10)
        ap=float(np.median(angle[pre]));at=float(np.median(angle[post]));wp=float(np.median(d['wheel_rpm'][pre]));qp=float(np.median(q[pre]))
        first=valid&(tt>=-.5)&(tt<1);rev=valid&(tt>=.15)&(tt<4);event=valid&(tt>=-.5)&(tt<8)
        references={}
        for name,base in dict(pre=np.full(len(t),ap),post=np.full(len(t),at),linear_bridge=ap+(at-ap)*np.clip((tt+2)/10,0,1)).items():
            peak=float(max(direction*(angle[first]-base[first])));back=float(max(0,max(-direction*(angle[rev]-base[rev]))))
            references[name]=dict(first_deg=peak,ratio=back/peak,recovery_s=ring.settling(t,valid,(abs(angle-base)<=.05)&(abs(q)<=.3),anchor))
        qrel=direction*(q-qp);clip=event&sat;plate=event&plateau
        clip_ranges=auditmod.intervals(t,clip)
        peak=references['pre']['first_deg'];excursion=float(max(abs(d['wheel_rpm'][event]-wp)))
        lastclip=float(max(t[clip])-anchor) if clip.any() else None
        # Use identical .6..3.0 s tail window for all six, entirely after the
        # last observed saturation in the two clipped short-push events.
        assert lastclip is None or lastclip<.6
        fits=[ring.fit_mode(tt[valid],qrel[valid],start,end,trend) for start,end in [(.6,3),(.75,3.25),(1,3.5)] for trend in [False,True]]
        ids=np.flatnonzero(valid&(tt>=.6)&(tt<2.6));ids=ids[:len(ids)//5*5].reshape(-1,5)
        x=tt[ids].mean(axis=1)-.6;y=qrel[ids].mean(axis=1)
        X=np.column_stack([np.exp(-p_sigma*x)*np.cos(2*np.pi*p_freq*x),np.exp(-p_sigma*x)*np.sin(2*np.pi*p_freq*x),np.ones_like(x)])
        train=x<1;test=x>=1;coef=np.linalg.lstsq(X[train],y[train],rcond=None)[0]
        pred_error=float(np.sqrt(np.mean((X[test]@coef-y[test])**2))/q0)
        e=dict(number=n,anchor_s=anchor,direction=direction,pre_roll_deg=ap,pre_rpm=wp,q_initial_deg_s=q0,
            first_deg=peak,first_per_q_s=peak/q0,reverse_ratio=references['pre']['ratio'],recovery_s=references['pre']['recovery_s'],
            references=references,baseline_shift_deg=at-ap,
            wheel_excursion_rpm=excursion,wheel_per_initial_q=excursion/q0,peak_abs_rpm=float(max(abs(d['wheel_rpm'][event]))),
            peak_torque_nm=float(max(abs(d['torque_cmd_nm'][event]))),raw_torque_demand_peak_nm=float(max(abs(raw[event]))),
            torque_saturation_received_s=float(clip.sum()*.002),torque_clip_intervals=clip_ranges,
            rate_ref_clipped_received_s=float(np.sum(event&((flags&8)!=0))*.002),
            trim_ref_clipped_received_s=float(np.sum(event&((flags&6)!=0))*.002),
            plateau_iq_A=span(abs(d['iq_ma'][plate])*.001),plateau_current_command_A=span(abs(d['iq_cmd_ma'][plate])*.001),
            iae_per_first_s=float(np.trapezoid(abs(angle[event]-ap),t[event])/peak),
            gyro_reverse_ratio=float(max(-qrel[valid&(tt>=.2)&(tt<1.4)])/q0),
            gyro_second_forward_ratio=float(max(qrel[valid&(tt>=1)&(tt<2.8)])/q0),
            primary_tail_fit=fits[1],tail_fits=fits,frozen_small_push_mode_prediction_error_fraction=pred_error,
            pre_slow_deg=float(np.nanmedian(slow[pre])),max_valid_gap_ms=float(max(np.diff(t[event]))*1000))
        events.append(e)
        col=1 if clip.any() else 0;show=valid&(tt>=-.2)&(tt<6)
        for row,values in enumerate([(angle-ap)*direction/peak,qrel/q0,d['torque_cmd_nm']*direction]):
            axes[row,col].plot(tt[show][::2],values[show][::2],label=str(n),lw=.85)
    for col,title in enumerate(['Short pushes without clipping','Short pushes with clipping, autonomous recovery']):
        axes[0,col].set_title(title)
        for ax in axes[:,col]:ax.grid(alpha=.2);ax.legend(ncol=4,fontsize=8);ax.set_xlim(-.2,5)
        axes[-1,col].set_xlabel('Seconds after initial rate peak')
    for ax,label in zip(axes[:,0],['Angle / first peak','Rate / initial rate peak','Signed command (nominal Nm)']):ax.set_ylabel(label)
    fig.savefig(OUT/'short_push_comparison.png',dpi=150);plt.close(fig)

    # Episode 7: no autonomous-recovery metric and no inferred release time.
    final=valid&(t>=205)&(t<220);base=valid&(t>=208)&(t<210)
    af=float(np.median(angle[base]));pt=final&plateau;clipped=final&sat
    kpeak=np.flatnonzero(final)[np.argmax(angle[final])]
    episode=dict(number=7,class_='prolonged_force_and_manual_assistance',window_s=[205,220],
        user_report='Unplanned seventh event, prolonged force, then manually caught; first six were short pushes.',
        release_time_s=None,assistance_start_s=None,autonomous_recovery_s=None,
        pre_roll_deg=af,pre_rpm=float(np.median(d['wheel_rpm'][base])),
        peak_observer_angle_deg=float(angle[kpeak]),peak_angle_time_s=float(t[kpeak]),
        peak_angle_change_deg=float(angle[kpeak]-af),q_range_deg_s=span(q[final]),
        peak_abs_rpm=float(max(abs(d['wheel_rpm'][final]))),peak_torque_nm=float(max(abs(d['torque_cmd_nm'][final]))),
        torque_clip_intervals=auditmod.intervals(t,clipped),torque_saturation_received_s=float(clipped.sum()*.002),
        rate_ref_clip_intervals=auditmod.intervals(t,final&((flags&8)!=0)),
        rate_ref_raw_peak_rad_s=float(max(abs(r_raw[final]))),raw_torque_demand_peak_nm=float(max(abs(raw[final]))),
        plateau_iq_A=span(abs(d['iq_ma'][pt])*.001),plateau_current_command_A=span(abs(d['iq_cmd_ma'][pt])*.001),
        trim_ref_clipped_received_s=float(np.sum(final&((flags&6)!=0))*.002),
        mode_values=np.unique(d['mode'][final]).tolist(),fault_values=np.unique(d['faults'][final]).tolist())
    summaries={}
    keys=['q_initial_deg_s','first_deg','first_per_q_s','reverse_ratio','recovery_s','wheel_per_initial_q','iae_per_first_s','peak_torque_nm']
    for name,es in [('all_six',events),('no_torque_clip',[e for e in events if e['torque_saturation_received_s']==0]),('torque_clip',[e for e in events if e['torque_saturation_received_s']>0])]:
        summaries[name]=dict(n=len(es),metrics={key:span([8 if e[key] is None else e[key] for e in es]) for key in keys},
            censored_recovery=sum(e['recovery_s'] is None for e in es),
            frozen_mode_error_fraction=span([e['frozen_small_push_mode_prediction_error_fraction'] for e in es]))
    output=dict(config=cfg,events=events,assisted_episode=episode,summaries=summaries,
        prior_RL15_event_medians=previous['event_medians'],controller_error_max_nm=uerr,
        slow_motion_freeze_max_step_deg=freeze_error,slow_applied_range_deg=span(slow[reconstruct]),
        user_context='User confirms seventh event unplanned/prolonged/manually recovered; first six were short pushes. No exact contact or assistance timing available.',
        model_interpretation='Local tail model is tested only after clipping ends. Event 7 not used as a free-response identification or autonomous outcome.',
        source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [OUT/'audit.json',OUT/'audited_arrays.npz']})
    (OUT/'results.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(dict(summaries=summaries,assisted_episode=episode,
        events=[{k:v for k,v in e.items() if k not in ['tail_fits','primary_tail_fit','references']} for e in events]),indent=2))


if __name__=='__main__':main()
