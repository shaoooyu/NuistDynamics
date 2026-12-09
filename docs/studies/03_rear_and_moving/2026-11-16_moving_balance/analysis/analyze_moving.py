"""Audit stationary-to-moving records without inventing a rear-speed channel.

All sample times relative to first telemetry sample. Post-balance-stop samples
are retained for provenance but excluded from all balance performance metrics.
Motion onset unknown unless supplied in operation_notes.json.
"""
from pathlib import Path
import sys,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];EXP=OUT.parent
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata

DEG=180/np.pi
def read(p):return json.loads(p.read_text(encoding='utf8'))
def span(x):return np.quantile(x,[0,.5,1]).tolist() if len(x) else None
def rms(x):return float(np.sqrt(np.mean(x*x))) if len(x) else None
def intervals(t,mask):
    ix=np.flatnonzero(mask)
    if not len(ix):return []
    runs=np.split(ix,np.flatnonzero((np.diff(ix)!=1)|(np.diff(t[ix])>.0041))+1)
    return [dict(start_s=float(t[x[0]]),end_s=float(t[x[-1]]),received_s=len(x)*.002) for x in runs]

def augment(d,c):
    t=d['t'];valid=d['valid'];flags=d['dynamic_flags'].astype(int)
    continuous=np.r_[False,np.diff(d['tick'])==1]
    omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    usable=valid&continuous&((flags&6)==0)
    slow=(d['dynamic_roll_ref_rad']-c['reference.trim_deg']/DEG+c['dynamic.w']/c['dynamic.k']*omega)*DEG
    slow[~usable]=np.nan
    gate_rate=abs(d['rate_filtered_rad_s'])*DEG>c['slow.rate_gate_deg_s']
    gate_angle=abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*DEG>c['slow.angle_gate_deg']
    gate_clip=(flags&62)!=0
    # Previous final clip is a separate gate. Here there is no injected torque.
    previous_clip=np.r_[False,((flags&16)!=0)[:-1]]
    gate=gate_rate|gate_angle|gate_clip|previous_clip
    d.update(omega=omega,slow_deg=slow,slow_usable=usable,gate_rate=gate_rate,gate_angle=gate_angle,gate_clip=gate_clip,gate=gate)
    raw=c['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s']
    err=float(max(abs(np.clip(raw[valid],-c['limit.torque_nm'],c['limit.torque_nm'])-d['base_nm'][valid])))
    assert err<1e-6
    pairs=usable&np.r_[False,usable[:-1]]
    ds=np.r_[np.nan,np.diff(slow)]
    frozen=pairs&np.r_[False,gate[:-1]]
    fe=float(np.max(abs(ds[frozen]))) if frozen.any() else None
    if fe is not None:assert fe<3e-7
    assert np.max(abs(ds[pairs]))<=c['slow.slew_deg_s']*.002+3e-7
    d['slow_step_deg']=ds;d['slow_pairs']=pairs
    # Observable quiet eligibility: reset at telemetry gaps rather than assume
    # an unobserved interval was quiet. This is a conservative lower bound.
    quiet=np.zeros(len(t));count=0
    for k in range(len(t)):
        if not valid[k] or gate[k] or not continuous[k]:count=0
        else:count=min(count+2,c['slow.quiet_ms'])
        quiet[k]=count
    d['quiet_confirmed']=quiet>=c['slow.quiet_ms']
    return dict(output_max_error_nominal_nm=err,slow_freeze_max_step_deg=fe,
                slow_reconstructed_range_deg=span(slow[usable]),slow_step_max_deg=float(max(abs(ds[pairs]))))

def spectral(d,mask):
    ix=np.flatnonzero(mask);segs=np.split(ix,np.flatnonzero(np.diff(d['tick'][ix])!=1)+1)
    N=1024;h=np.hanning(N);f=np.fft.rfftfreq(N,.002);powers=[]
    for seg in segs:
        for st in range(0,len(seg)-N+1,N):
            ids=seg[st:st+N]
            yy=np.column_stack([d['rate_rad_s'][ids]*DEG,d['torque_cmd_nm'][ids]])
            ps=abs(np.fft.rfft((yy-yy.mean(axis=0))*h[:,None],axis=0))**2/(500*np.sum(h*h));ps[1:-1]*=2;powers.append(ps)
    if not powers:return dict(contiguous_windows=0)
    p=np.mean(powers,axis=0)
    return dict(contiguous_windows=len(powers),bands={f'{lo}_{hi}_hz':np.sqrt(p[(f>=lo)&(f<hi)].sum(axis=0)*500/N).tolist() for lo,hi in [(0.5,3),(3,10),(10,40),(20,30)]},
                raw_rate_peak_3_80_hz=float(f[(f>=3)&(f<80)][np.argmax(p[(f>=3)&(f<80),0])]))

def window(d,c,lo,hi):
    t=d['t'];mask=d['valid']&(t>=lo)&(t<hi);ix=np.flatnonzero(mask)
    if len(ix)<20:return None
    angle=d['observer_estimate_rad']*DEG;q=d['rate_filtered_rad_s']*DEG;rpm=d['wheel_rpm'];u=d['torque_cmd_nm'];flags=d['dynamic_flags'].astype(int)
    start=t[ix[0]];end=t[ix[-1]];first=mask&(t<start+min(1,(end-start)/4));last=mask&(t>end-min(1,(end-start)/4))
    x=t[mask]-np.mean(t[mask]);coef=np.polyfit(x,rpm[mask],1);ad=np.polyfit(x,angle[mask],1)
    sm=mask&d['slow_usable'];pair=mask&d['slow_pairs'];obs=d['observer_flags'].astype(int)
    out=dict(start_s=float(start),end_s=float(end),received_s=float(mask.sum()*.002),
        roll_deg=span(angle[mask]),roll_std_deg=float(np.std(angle[mask])),roll_detrended_rms_deg=rms(angle[mask]-np.polyval(ad,x)),
        roll_ref_deg=span(d['dynamic_roll_ref_rad'][mask]*DEG),feedback_error_deg=span((d['observer_estimate_rad'][mask]-d['dynamic_roll_ref_rad'][mask])*DEG),
        qf_rms_deg_s=rms(q[mask]),qf_abs_peak_deg_s=float(max(abs(q[mask]))),raw_q_rms_deg_s=rms(d['rate_rad_s'][mask]*DEG),
        wheel_rpm=span(rpm[mask]),wheel_first1_median_rpm=float(np.median(rpm[first])),wheel_last1_median_rpm=float(np.median(rpm[last])),
        wheel_slope_rpm_s=float(coef[0]),wheel_fit_residual_rms_rpm=rms(rpm[mask]-np.polyval(coef,x)),
        torque_mean_nominal_nm=float(np.mean(u[mask])),torque_rms_nominal_nm=rms(u[mask]),torque_abs_peak_nominal_nm=float(max(abs(u[mask]))),
        iq_rms_A=rms(d['iq_ma'][mask]*.001),actual_torque_clip_received_s=float(np.sum(mask&((flags&16)!=0))*.002),
        rate_ref_clip_received_s=float(np.sum(mask&((flags&8)!=0))*.002),nominal_shadow_clip_received_s=float(np.sum(mask&((flags&32)!=0))*.002),
        slow_deg=span(d['slow_deg'][sm]),slow_at_limit_fraction=float(np.mean(abs(d['slow_deg'][sm])>=c['slow.limit_deg']-1e-5)) if sm.any() else None,
        slow_gate_rate_fraction=float(np.mean(d['gate_rate'][mask])),slow_gate_angle_fraction=float(np.mean(d['gate_angle'][mask])),
        slow_gate_any_fraction=float(np.mean(d['gate'][mask])),quiet_eligible_confirmed_fraction=float(np.mean(d['quiet_confirmed'][mask])),
        observed_slow_moving_fraction=float(np.mean(abs(d['slow_step_deg'][pair])>3e-7)) if pair.any() else None,
        observer_raw_difference_deg=span((d['observer_estimate_rad'][mask]-d['roll_rad'][mask])*DEG),
        observer_angle_updated_fraction=float(np.mean((obs[mask]&1024)!=0)),observer_held_correction_fraction=float(np.mean((obs[mask]&8192)!=0)),
        observer_warning_fraction=float(np.mean((obs[mask]&4096)!=0)),observer_hard_limit_received_s=float(np.sum(mask&((obs&256)!=0))*.002),
        spectral=spectral(d,mask),max_gap_ms=float(max(np.diff(t[mask]))*1000))
    return out

def main():
    OUT.mkdir(exist_ok=True);rows=[];arrays={};notes=read(OUT/'operation_notes.json') if (OUT/'operation_notes.json').exists() else {}
    previous=read(ROOT/'experiments/2026-11-9_model_candidates/analysis/results.json')['records'][3]['config']
    fig,axs=plt.subplots(6,2,figsize=(15,14),layout='constrained');main_index=0
    for p in sorted(EXP.glob('*.csv')):
        savedq=read(p.with_suffix('.quality.json'));hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']}
        if not savedq['metadata_complete'] or savedq['received_samples']<500:
            rows.append(dict(file=p.name,classification='startup_attempt_excluded',quality=savedq,hashes=hashes));continue
        print('Audit',p.name,flush=True)
        lines,d,quality,end=load_audited(p);meta=ConfigMetadata()
        for line in lines:meta.feed(line)
        assert meta.complete()
        assert all(s in lines for s in read(p.with_suffix('.config.json'))['metadata'])
        for k in ['received_samples','crc_errors','unavailable_transmitted','mcu_dropped']:assert quality[k]==savedq[k]
        c=meta.values;t=(d['ms']-d['ms'][0])*.001;valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        d.update(t=t,valid=valid);audit=augment(d,c);ix=np.flatnonzero(valid);on=float(t[ix[0]]);last=float(t[ix[-1]])
        transitions=[dict(time_s=float(t[k]),mode=int(d['mode'][k])) for k in np.r_[0,np.flatnonzero(np.diff(d['mode'])!=0)+1]]
        off=next((tr['time_s'] for tr in transitions if tr['time_s']>on and tr['mode']!=2),None)
        label='R01' if 'R01_' in p.name else 'R02'
        # Exclude final 1 s even before mode changes from candidate steady windows;
        # contact/stop anticipation cannot be resolved without user timestamps.
        row=dict(name=label,file=p.name,classification='main_record',config=c,config_header=meta.header,
                 config_diff_from_old_M2={k:[previous.get(k),v] for k,v in c.items() if previous.get(k)!=v},
                 quality=quality,end=end,duration_s=float(t[-1]),missing_pct=100*quality['unavailable_transmitted']/end['samples'],
                 max_gap_ms=float(max(np.diff(t))*1000),mode_changes=transitions,fault_values=np.unique(d['faults']).tolist(),
                 balance_on_s=on,balance_last_valid_s=last,balance_off_s=off,audit=audit,
                 full_balance=window(d,c,on,last+.001),
                 time_blocks=[v for lo in np.arange(0,last,10) if (v:=window(d,c,float(lo),min(float(lo+10),last-1))) is not None],
                 actual_clip_intervals=intervals(t,valid&((d['dynamic_flags'].astype(int)&16)!=0)),
                 notes=notes.get(label,{}),hashes=hashes)
        if row['notes'].get('motion_start_s') is not None:
            start=row['notes']['motion_start_s'];row['stationary']=window(d,c,on+5,start-2);row['moving']=window(d,c,start+3,last-1)
        arrays.update({f'{main_index}_{k}':v for k,v in d.items()})
        col=main_index;show=np.flatnonzero((t>=on)&(t<=(off or last)+1))[::2]
        ys=[d['observer_estimate_rad']*DEG,d['rate_filtered_rad_s']*DEG,d['wheel_rpm'],d['torque_cmd_nm'],d['slow_deg'],(d['observer_estimate_rad']-d['roll_rad'])*DEG]
        for ax,y,lab in zip(axs[:,col],ys,['Observer angle (deg)','LP8 rate (deg/s)','Flywheel (rpm)','Command (nominal Nm)','Reconstructed slow ref (deg)','Observer - raw roll (deg)']):
            # Invalid controller states after STOP are not connected to the valid trace.
            plot=y.copy();plot[~valid]=np.nan;ax.plot(t[show],plot[show],lw=.65);ax.set_ylabel(lab);ax.grid(alpha=.2)
            if off is not None:ax.axvline(off,color='red',ls='--',lw=.9,label='Balance stopped')
            if row['notes'].get('motion_start_s') is not None:ax.axvline(row['notes']['motion_start_s'],color='green',ls='--',lw=.9,label='User motion start')
        axs[0,col].set_title(label+' — motion start unconfirmed' if not row['notes'] else label)
        axs[-1,col].set_xlabel('Seconds from first telemetry sample');axs[0,col].legend(fontsize=8)
        rows.append(row);main_index+=1
        print(json.dumps({k:row[k] for k in ['name','duration_s','missing_pct','max_gap_ms','mode_changes','fault_values','audit','config_diff_from_old_M2','full_balance']},indent=2),flush=True)
        print('BLOCKS',json.dumps([{k:b[k] for k in ['start_s','end_s','roll_deg','qf_rms_deg_s','wheel_rpm','wheel_slope_rpm_s','torque_rms_nominal_nm','slow_deg','slow_gate_any_fraction','observed_slow_moving_fraction']} for b in row['time_blocks']]),flush=True)
    np.savez_compressed(OUT/'audited_arrays.npz',**arrays)
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
    result=dict(records=rows,context='User reports stationary for tens of seconds, then low speed straight travel, finally direct balance stop. No post-stop autonomous recovery.',
                missing_channels=['rear_actual_speed','steering_actual_angle','gyro_xyz','explicit_motion_start'],
                uncertainty='No inferred motion-change timestamp is treated as ground truth. Fixed time blocks are descriptive, not known stationary/moving labels.')
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
