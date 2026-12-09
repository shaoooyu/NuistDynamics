"""Offline observer/shadow-command study. Never changes control or raw logs.

All alternatives see the same recorded trajectory. Counterfactual commands are
one-step shadow calculations, NOT a simulation of the changed closed loop.
"""
from pathlib import Path
import io
import json
import re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
DEG=180/np.pi

def observer(t,angle,rate,tau,kind='hold_aware'):
    result=np.empty(len(t));result[0]=angle[0]
    resets=0;gap_steps=0
    for i in range(1,len(t)):
        dt=t[i]-t[i-1]
        if dt<=0 or dt>.02:
            result[i]=angle[i];resets+=1;continue
        if dt>.0021:gap_steps+=1
        alpha=dt/(tau+dt)
        if kind=='angle_lowpass':
            result[i]=result[i-1]+alpha*(angle[i]-result[i-1])
        else:
            # Across <=20ms transport gaps this is an explicit trapezoidal
            # approximation, not a recovered sample or sensor ground truth.
            prediction=result[i-1]+.5*(rate[i]+rate[i-1])*dt
            use_angle=(kind=='ordinary_complementary' or angle[i]!=angle[i-1])
            result[i]=prediction+(alpha*(angle[i]-prediction) if use_angle else 0)
    return result,dict(resets_after_large_gap=resets,short_gap_trapezoid_steps=gap_steps)

def read(path):
    lines=path.read_text(encoding='utf-8-sig').splitlines()
    header=next(x for x in lines if x.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
    d=dict(zip(header,a.T))
    tuning_line=next((x for x in lines if x.startswith('# tuning ')),None)
    tuning={k:float(v) for k,v in re.findall(r'(\w+)=([^ ]+)',tuning_line)} if tuning_line else {}
    if 'ident_phase' in d:
        mask=(d['run_id']==9003)&np.isin(d['ident_phase'],[2,3,4])&(d['mode']==2)&(d['faults']==0)
    else:
        mask=np.isfinite(d['roll_rad'])&np.isfinite(d['rate_rad_s'])
    return {k:v[mask] for k,v in d.items()},tuning

def rms(y):return float(np.sqrt(np.mean(y*y)))

def replay(path):
    d,tuning=read(path)
    t=(d['tick']-d['tick'][0])*.002
    angle,rate=d['roll_rad'],d['rate_rad_s']
    continuous=np.diff(d['tick'])==1
    release=continuous&(abs(np.diff(angle))*DEG>=.03)
    k=tuning.get('rate_kp',0)*tuning.get('roll_kp',0)
    balancing=bool(np.all(d['mode']==2))
    record=dict(source=str(path.relative_to(ROOT)),samples=len(t),duration_s=float(t[-1]),
        balance_record=balancing,angle_gain_nm_per_rad=k,
        large_angle_updates_count=int(release.sum()),
        raw_max_angle_increment_deg=float(max(abs(np.diff(angle)[continuous]))*DEG),
        alternatives={})
    estimates={}
    for tau in [.1,.3,1.]:
        for kind in ['angle_lowpass','ordinary_complementary','hold_aware']:
            name=f'{kind}_tau_{tau}'
            estimate,gaps=observer(t,angle,rate,tau,kind)
            estimates[name]=estimate
            item=dict(tau_s=tau,kind=kind,gaps=gaps,
                angle_disagreement_rms_deg=rms((estimate-angle)*DEG),
                angle_disagreement_mean_deg=float(np.mean(estimate-angle)*DEG),
                angle_disagreement_max_deg=float(np.max(abs(estimate-angle))*DEG),
                max_angle_increment_deg=float(max(abs(np.diff(estimate)[continuous]))*DEG))
            if balancing:
                measured=d['torque_cmd_nm']
                shadow=measured+k*(estimate-angle)
                item.update(shadow_peak_abs_nm=float(max(abs(shadow))),raw_peak_abs_nm=float(max(abs(measured))),
                    shadow_raw_difference_rms_nm=rms(shadow-measured),
                    shadow_raw_difference_mean_nm=float(np.mean(shadow-measured)),
                    raw_max_contiguous_torque_increment_nm=float(max(abs(np.diff(measured)[continuous]))),
                    shadow_max_contiguous_torque_increment_nm=float(max(abs(np.diff(shadow)[continuous]))))
                if release.any():
                    item.update(raw_release_torque_increment_median_nm=float(np.median(abs(np.diff(measured)[release]))),
                        shadow_release_torque_increment_median_nm=float(np.median(abs(np.diff(shadow)[release]))),
                        raw_release_angle_increment_median_deg=float(np.median(abs(np.diff(angle)[release]))*DEG),
                        observer_release_angle_increment_median_deg=float(np.median(abs(np.diff(estimate)[release]))*DEG))
            record['alternatives'][name]=item
    name=path.stem
    chosen=estimates['hold_aware_tau_0.3']
    if balancing and release.any():
        event=np.flatnonzero(release)[np.argmax(abs(np.diff(angle)[release]))]+1
        mask=(t>=t[event]-2)&(t<=t[event]+2)
        fig,ax=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
        for label,y in [('Received Euler',angle),('Gyro prediction + gated correction',chosen),
                        ('Euler lowpass, tau=0.3s',estimates['angle_lowpass_tau_0.3'])]:
            ax[0].plot(t[mask],y[mask]*DEG,label=label)
        ax[0].legend(fontsize=8);ax[0].set_ylabel('Angle (deg)')
        ax[1].plot(t[mask],rate[mask]*DEG,lw=.7);ax[1].set_ylabel('Recorded gyro (deg/s)')
        ax[2].plot(t[mask],d['torque_cmd_nm'][mask],label='Recorded command')
        ax[2].plot(t[mask],(d['torque_cmd_nm']+k*(chosen-angle))[mask],label='Shadow command (same recorded trajectory)')
        ax[2].set_ylabel('Command (Nm)');ax[2].legend(fontsize=8)
        for a in ax:a.grid(alpha=.25)
        ax[0].set_title(name+' | offline shadow replay, not closed-loop improvement')
        ax[-1].set_xlabel('Time since selected data start (s)')
        fig.savefig(OUT/(name+'_observer.png'),dpi=150);plt.close(fig)
    return record

def synthetic_checks():
    t=np.arange(0,20,.002);dt=.002
    truth=.12/DEG*np.sin(2*np.pi*.6*t)
    rate=.12/DEG*2*np.pi*.6*np.cos(2*np.pi*.6*t)
    angle=np.empty(len(t));angle[0]=truth[0]
    for i in range(1,len(t)):
        angle[i]=truth[i] if abs(truth[i]-angle[i-1])>.08/DEG else angle[i-1]
    estimate,_=observer(t,angle,rate,.3)
    # Boundary interpolation is numerical trapezoidal integration, known truth
    # here only. A synthetic win is not an accuracy claim for the real sensor.
    result=dict(held_angle_raw_rms_error_deg=rms((angle-truth)*DEG),
                hold_aware_rms_error_deg=rms((estimate-truth)*DEG))
    assert result['hold_aware_rms_error_deg']<result['held_angle_raw_rms_error_deg']
    held=np.zeros(len(t));biased_rate=np.full(len(t),.02/DEG)
    drift,_=observer(t,held,biased_rate,.3)
    result['constant_angle_gyro_bias_0_02deg_s_drift_after_20s_deg']=float(drift[-1]*DEG)
    assert abs(drift[-1]*DEG-.02*t[-1])<1e-9
    return result

def main():
    sources=[ROOT/'experiments/2026-11-1_identification_next/raw'/f'{name}.csv' for name in ['profile_003-2','profile_003-3']]
    sources += [ROOT/'experiments/2026-11-1_multisine/raw'/f'profile_{p:03}.csv' for p in [7,8,9,10]]
    sources += [ROOT/'experiments/2026-11-1_imu_check/raw/manual_tilt_001.csv']
    result=dict(status='OFFLINE PROTOTYPE ONLY',bias_estimation='None; gyro bias is assumed zero in this prototype.',
        assumptions=['Exact repeated Euler values are not reused as independent correction observations in the gated alternative.',
                     'Identical values may also be valid static output; the bias stress case exposes resulting drift.',
                     'Initial angle is anchored to the first received Euler. Gaps <=20ms use explicit trapezoidal approximation; larger gaps reset.',
                     'All alternative commands use the recorded old-loop trajectory. They cannot establish improved closed-loop stability or RMS.',
                     'The manual-motion comparison is not independent ground truth; both signals originate in the same IMU.'],
        synthetic_checks=synthetic_checks(),records=[])
    for path in sources:
        print('Replay',path.stem,flush=True)
        result['records'].append(replay(path))
    (OUT/'observer_summary.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    for r in result['records']:
        print(Path(r['source']).stem,r['alternatives']['hold_aware_tau_0.3'])
    print('Synthetic stress check',result['synthetic_checks'])

if __name__=='__main__':main()
