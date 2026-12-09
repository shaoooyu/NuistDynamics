"""Low-frequency periodicity on real timestamps; no fabricated motion onset.

Spectra use 20 ms bins of received observations, no gap-filled values. All
frequency-fit residuals are descriptive; these are closed-loop outputs without
measured rear wheel speed/phase, external force or actual steering.
"""
import json,hashlib
import numpy as np
import analyze_moving as a
from scipy.signal import find_peaks
import matplotlib.pyplot as plt

def longest_hold(t,raw,mask):
    ids=np.flatnonzero(mask);runs=np.split(ids,np.flatnonzero((np.diff(raw[ids])!=0)|(np.diff(t[ids])>.034))+1)
    r=max(runs,key=lambda x:t[x[-1]]-t[x[0]])
    return dict(start_s=float(t[r[0]]),end_s=float(t[r[-1]]),duration_s=float(t[r[-1]]-t[r[0]]),raw_roll_deg=float(raw[r[0]]*a.DEG),
                meaning='Constant received Euler values; brief missing intervals do not prove constant unobserved values.')

def fit_frequency(d,mask):
    ix=np.flatnonzero(mask);t=d['t'];angle=d['observer_estimate_rad']*a.DEG
    ids=np.floor(t[ix]/.02).astype(int);_,starts=np.unique(ids,return_index=True);ends=np.r_[starts[1:],len(ix)]
    tt=np.array([np.mean(t[ix[s:e]]) for s,e in zip(starts,ends)])
    yy=np.array([[np.mean(v[ix[s:e]]) for v in [angle,d['rate_filtered_rad_s']*a.DEG,d['wheel_rpm'],d['torque_cmd_nm'],d['roll_rad']*a.DEG,d['rate_rad_s']*a.DEG]] for s,e in zip(starts,ends)])
    x=tt-tt[0];trend=np.column_stack([np.ones(len(x)),x-x.mean()]);baseline=yy-trend@np.linalg.lstsq(trend,yy,rcond=None)[0]
    freqs=np.linspace(.1,1.5,1401);power=[]
    for f in freqs:
        X=np.column_stack([trend,np.cos(2*np.pi*f*x),np.sin(2*np.pi*f*x)])
        coef=np.linalg.lstsq(X,yy[:,0],rcond=None)[0];res=yy[:,0]-X@coef
        power.append(1-np.sum(res**2)/np.sum(baseline[:,0]**2))
    f=float(freqs[np.argmax(power)]);X=np.column_stack([trend,np.cos(2*np.pi*f*x),np.sin(2*np.pi*f*x)])
    co=np.linalg.lstsq(X,yy,rcond=None)[0];pred=X@co
    channels={name:dict(sine_amplitude=float(np.hypot(co[-2,j],co[-1,j])),variance_fraction_over_linear_trend=float(1-np.sum((yy[:,j]-pred[:,j])**2)/np.sum(baseline[:,j]**2))) for j,name in enumerate(['observer_deg','qf_deg_s','wheel_rpm','u_nominal_nm','raw_roll_deg','raw_q_deg_s'])}
    phasors=co[-2]-1j*co[-1]
    derivative=1j*2*np.pi*f*phasors[0]
    consistency={name:dict(amplitude_ratio_to_observer_derivative=float(abs(phasors[j]/derivative)),phase_error_deg=float(np.angle(phasors[j]/derivative)*a.DEG)) for name,j in [('filtered_rate',1),('raw_rate',5)]}
    pk,_=find_peaks(yy[:,0],prominence=.12,distance=50)
    return dict(frequency_hz=f,period_s=1/f,frequency_resolution_scale_hz=float(1/(tt[-1]-tt[0])),
                channels=channels,kinematic_consistency_at_fitted_frequency=consistency,angle_peak_times_s=tt[pk].tolist(),angle_peak_periods_s=np.diff(tt[pk]).tolist(),
                angle_peak_period_span_s=a.span(np.diff(tt[pk])),analysis_bins=len(tt)),(tt,yy,pred)

def main():
    src=a.read(a.OUT/'results.json');z=np.load(a.OUT/'audited_arrays.npz');rows=[]
    fig,axs=plt.subplots(4,2,figsize=(14,11),layout='constrained')
    for i,r in enumerate([r for r in src['records'] if r['classification']=='main_record']):
        d={k[2:]:z[k] for k in z.files if k.startswith(f'{i}_')};c=r['config'];t=d['t'];end=r['balance_last_valid_s']-1
        early=a.window(d,c,20,40);late=a.window(d,c,60,end)
        mask=d['valid']&(t>=60)&(t<end);spec,curves=fit_frequency(d,mask)
        # Corrected angle rate consistency is assessed against raw gyro, not
        # against the LP8 signal used only by the feedback branch.
        pairs=d['valid']&np.r_[False,d['valid'][:-1]]&np.r_[False,np.diff(d['tick'])==1]
        obs_error=d['observer_estimate_rad']-d['observer_predicted_rad']-d['observer_correction_rad']
        pred_error=d['observer_predicted_rad']-np.r_[d['observer_estimate_rad'][0],d['observer_estimate_rad'][:-1]]-(d['rate_rad_s']-d['observer_bias_rad_s'])*.002
        obsflags=d['observer_flags'].astype(int);warnings=np.flatnonzero(d['valid']&((obsflags&4096)!=0))
        row=dict(name=r['name'],early_window_basis='20..40 s, likely stationary based on user approximate >40 s onset',
                 late_window_basis='60 s..last balance sample minus 1 s, observed oscillatory late segment; not an independently measured rear-speed interval',
                 early=early,late=late,late_to_early_ratios={k:late[k]/early[k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm']},
                 frequency=spec,stationary_euler_hold=longest_hold(t,d['roll_rad'],d['valid']&(t>=20)&(t<40)),
                 observer_warning_first_s=float(t[warnings[0]]) if len(warnings) else None,
                 observer_estimate_identity_max_deg=float(np.max(abs(obs_error[pairs]))*a.DEG),
                 observer_prediction_identity_max_deg=float(np.max(abs(pred_error[pairs]))*a.DEG),
                 late_angle_span_deg=a.span(d['observer_estimate_rad'][mask]*a.DEG))
        assert row['observer_estimate_identity_max_deg']<1e-5 and row['observer_prediction_identity_max_deg']<1e-5
        row['window_sensitivity']=[]
        for start in [58,60,62]:
            mm=d['valid']&(t>=start)&(t<end)
            ss,_=fit_frequency(d,mm);win=a.window(d,c,start,end)
            row['window_sensitivity'].append(dict(start_s=start,frequency_hz=ss['frequency_hz'],qf_rms_deg_s=win['qf_rms_deg_s'],wheel_slope_rpm_s=win['wheel_slope_rpm_s'],slow_moving_fraction=win['observed_slow_moving_fraction']))
        tt,yy,pred=curves
        for j in range(4):
            ax=axs[j,i];ax.plot(tt,yy[:,j],lw=.8,label='Received data, 20 ms bins');ax.plot(tt,pred[:,j],lw=1,label='Common frequency + trend');ax.grid(alpha=.2)
        axs[0,i].set_title(f"{r['name']}: dominant {spec['frequency_hz']:.3f} Hz (descriptive fit)");axs[0,i].legend(fontsize=7)
        rows.append(row);print(json.dumps(row,indent=2),flush=True)
    for ax,lab in zip(axs[:,0],['Observer angle (deg)','LP8 rate (deg/s)','Flywheel (rpm)','Command (nominal Nm)']):ax.set_ylabel(lab)
    for ax in axs[-1]:ax.set_xlabel('Seconds from first telemetry sample')
    fig.savefig(a.OUT/'late_oscillation.png',dpi=140);plt.close(fig)
    output=dict(records=rows,notes=a.read(a.OUT/'operation_notes.json'),
                spectral_limit='Descriptive shared-frequency fits; not open-loop identification, not force attribution. No conversion of commanded 20 motor-shaft rpm into actual ground speed.',
                hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [a.OUT/'results.json',a.OUT/'audited_arrays.npz',a.OUT/'operation_notes.json']})
    (a.OUT/'oscillation.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
