"""Per-event comparisons, retaining duration and pre-load state differences."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import analyze as a

# Contact transitions inferred from q/torque/angle trajectories. +/-0.2 s is
# evaluated below; these are not externally timestamped force measurements.
EVENTS={'shadow_light':[(62.38,82.81),(112.93,132.94)],
        'shadow_heavy':[(70.36,75.50),(108.01,112.95)],
        'on_heavy':[(60.76,71.57),(92.18,101.79)]}

def stat(y):
    return dict(mean=float(np.mean(y)),median=float(np.median(y)),std=float(np.std(y)),
                p05=float(np.quantile(y,.05)),p95=float(np.quantile(y,.95)),min=float(min(y)),max=float(max(y)))

def recover(t,good,start,stop,hold=5):
    ids=np.flatnonzero((t>=start)&(t<stop));begin=None
    for k in ids:
        if not good[k] or (k and t[k]-t[k-1]>.1):begin=None;continue
        if begin is None:begin=t[k]
        if t[k]-begin>=hold:return float(begin-start)
    return None

def event(d,q,info,start,end,stop):
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002
    pre=(t>=start-8)&(t<start-2);hold=(t>=end-2)&(t<end-.5)
    whole=(t>=start)&(t<min(stop,end+15));load=(t>=start)&(t<end)
    ep=(te>=start-8)&(te<start-2);eh=(te>=end-2)&(te<end-.5)
    theta=d['observer_estimate_rad']*a.DEG;ref=d['lqr_reference_rad']*a.DEG
    gyro=d['rate_filtered_rad_s']*a.DEG;rpm=d['wheel_rpm'];beta=q['beta_rad']*a.DEG
    w0=float(np.median(rpm[pre]));theta0=float(np.median(theta[pre]));b0=float(np.median(beta[ep]))
    b1=float(np.median(beta[eh]));shift=b1-b0
    wt=np.polyfit(t[hold]-end,rpm[hold],1)
    track=(theta-ref);f=d['slow_flags'].astype(int);eqf=q['flags'].astype(int)
    ref0=float(np.median(ref[pre]));ref1=float(np.median(ref[hold]))
    ref_shift=ref1-ref0
    ninety=(t>=start)&(t<end)&((ref-ref0)*np.sign(ref_shift)>=abs(ref_shift)*.9)
    ninety_time=float(t[ninety][0]-start) if abs(ref_shift)>.01 and np.any(ninety) else None
    good=(abs(rpm)<=100)&(abs(gyro)<=.3)&(abs(track)<=.05)
    good_relative=(abs(rpm-w0)<=100)&(abs(gyro)<=.3)&(abs(track)<=.05)
    return dict(start_s=start,release_s=end,hold_duration_s=end-start,followup_s=stop-end,
                pre_rpm=w0,pre_theta_deg=theta0,pre_beta_deg=b0,load_beta_deg=b1,beta_shift_deg=shift,
                ref_shift_deg=ref_shift,reference_90pct_s=ninety_time,
                load_peak_abs_rpm=float(max(abs(rpm[load]))),
                event_peak_abs_rpm=float(max(abs(rpm[whole]))),
                event_peak_delta_rpm=float(max(abs(rpm[whole]-w0))),
                hold_mean_rpm=float(np.mean(rpm[hold])),hold_mean_abs_rpm=float(np.mean(abs(rpm[hold]))),
                hold_delta_mean_rpm=float(np.mean(rpm[hold]-w0)),hold_slope_rpm_s=float(wt[0]),
                hold_track_rms_deg=float(np.sqrt(np.mean(track[hold]**2))),
                angle_peak_delta_deg=float(max(abs(theta[whole]-theta0))),
                load_angle_mean_delta_deg=float(np.mean(theta[hold]-theta0)),
                torque_peak_nm=float(max(abs(d['torque_cmd_nm'][whole]))),
                current_peak_a=float(max(abs(d['iq_ma'][whole]))/1000),
                slow_update_fraction=float(np.mean((f[load]&4)>0)),
                slow_motion_fraction=float(np.mean((f[load]&16)>0)),
                eq_update_fraction=float(np.mean((eqf[(te>=start)&(te<end)]&16)>0)),
                eq_residual_held_fraction=float(np.mean((eqf[(te>=start)&(te<end)]&16384)>0)),
                eq_guard_fraction=float(np.mean((eqf[(te>=start)&(te<end)]&32768)>0)),
                recovery_5s_absolute=recover(t,good,end,stop),
                recovery_5s_relative=recover(t,good_relative,end,stop),
                recovery_3s_absolute=recover(t,good,end,stop,3))

def main():
    baseline=[];events=[]
    fig,ax=plt.subplots(4,2,figsize=(13,10),layout='constrained')
    for label,stem in a.FILES.items():
        d,q,r=a.load(label,stem);t=(d['tick']-d['tick'][0])*.002
        theta=d['observer_estimate_rad']*a.DEG;ref=d['lqr_reference_rad']*a.DEG
        for lo,hi in ([(30,55),(30,150)] if label=='on_baseline' else [(30,55)]):
            mask=(t>=lo)&(t<hi)
            z=theta[mask];tt=t[mask];detr=z-np.polyval(np.polyfit(tt-lo,z,1),tt-lo)
            baseline.append(dict(label=label,window_s=[lo,hi],wheel=stat(d['wheel_rpm'][mask]),angle=stat(z),
                angle_detrended_std_deg=float(np.std(detr)),track_rms_deg=float(np.sqrt(np.mean((theta[mask]-ref[mask])**2))),
                rate_std_dps=float(np.std(d['rate_filtered_rad_s'][mask]*a.DEG)),
                torque_rms_nm=float(np.sqrt(np.mean(d['torque_cmd_nm'][mask]**2)))))
        if label not in EVENTS:continue
        for j,(start,end) in enumerate(EVENTS[label]):
            stop=EVENTS[label][j+1][0]-1 if j+1<len(EVENTS[label]) else t[-1]-1
            met=event(d,q,r,start,end,stop);met.update(label=label,event=j+1)
            sensitivity=[event(d,q,r,start+ds,end+de,stop) for ds in [-.2,0,.2] for de in [-.2,0,.2]]
            met['boundary_sensitivity']={k:[float(min(z[k] for z in sensitivity)),float(max(z[k] for z in sensitivity))]
                for k in ['event_peak_delta_rpm','beta_shift_deg','hold_mean_abs_rpm','hold_slope_rpm_s']}
            events.append(met)
            if label=='shadow_light':continue
            color='#c46b28' if label=='shadow_heavy' else '#2466a4'
            take=np.flatnonzero((t>=start-3)&(t<min(stop,end+28)))[::15]
            rel=t[take]-start
            lines=[d['wheel_rpm'][take]-met['pre_rpm'],theta[take]-met['pre_theta_deg'],
                   ref[take]-float(np.median(ref[(t>=start-8)&(t<start-2)])),d['torque_cmd_nm'][take]]
            for row,y in enumerate(lines):
                ax[row,j].plot(rel,y,label=label,color=color,lw=1)
                ax[row,j].axvline(end-start,color=color,ls=':',lw=1)
                ax[row,j].grid(alpha=.2)
            ax[0,j].set_title(f'Heavy object placement {j+1} (dotted: each removal)')
    for row,label in enumerate(['Wheel change from preload (rpm)','Angle change from preload (deg)','Reference change (deg)','Command torque (Nm)']):
        for j in range(2):ax[row,j].set_ylabel(label)
    for j in range(2):ax[0,j].legend();ax[3,j].set_xlabel('Time since placement (s)')
    fig.savefig(a.OUT/'heavy_compare.png',dpi=160);plt.close(fig)
    result=dict(events=events,baseline=baseline,boundary_uncertainty_s=.2,
                recovery_definition='Within 100rpm, rate .3deg/s and angle-reference error .05deg continuously 5s. Missing intervals >.1s break continuity. Followup censored at next event minus1s or record end minus1s.')
    (a.OUT/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    for x in events:
        print(x['label'],x['event'],{k:round(x[k],4) if isinstance(x[k],float) else x[k] for k in [
            'hold_duration_s','pre_rpm','event_peak_abs_rpm','event_peak_delta_rpm','hold_mean_rpm','hold_slope_rpm_s','beta_shift_deg','ref_shift_deg','angle_peak_delta_deg','recovery_5s_absolute','recovery_5s_relative','slow_update_fraction']})
    print('baseline')
    for x in baseline:print(x['label'],x['window_s'],'rpm',round(x['wheel']['mean'],2),round(x['wheel']['std'],2),'angle_std',round(x['angle_detrended_std_deg'],5),'track_rms',round(x['track_rms_deg'],5))

if __name__=='__main__':main()
