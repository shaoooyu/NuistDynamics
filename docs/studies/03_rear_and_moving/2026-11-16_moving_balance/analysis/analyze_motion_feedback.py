"""Roll-defined moving proxy and measured feedback-component phasors.

Counterfactuals hold the recorded states fixed; they are NOT new closed-loop
trajectories, stability margins, or estimates of unmeasured disturbance force.
"""
import json
import hashlib
import numpy as np
import analyze_moving as a
import matplotlib.pyplot as plt


def fit(t, y, f, harmonics=1):
    x=t-t[0]
    cols=[np.ones(len(x)), x-x.mean()]
    for n in range(1,harmonics+1):
        cols.extend([np.cos(2*np.pi*n*f*x),np.sin(2*np.pi*n*f*x)])
    X=np.column_stack(cols)
    c=np.linalg.lstsq(X,y,rcond=None)[0]
    return c,X@c


def bin_data(d,mask,ys):
    ix=np.flatnonzero(mask)
    ids=np.floor(d['t'][ix]/.02).astype(int)
    _,starts=np.unique(ids,return_index=True)
    ends=np.r_[starts[1:],len(ix)]
    tt=np.array([np.mean(d['t'][ix[s:e]]) for s,e in zip(starts,ends)])
    yy=np.array([[np.mean(y[ix[s:e]]) for y in ys] for s,e in zip(starts,ends)])
    return tt,yy


def phasor_summary(d,c,lo,hi):
    theta=d['observer_estimate_rad'];q=d['rate_filtered_rad_s'];qs=d['rate_slow_rad_s']
    terms=[c['dynamic.k']*(theta-c['reference.trim_deg']/a.DEG),
           c['dynamic.rate_high']*q+(c['dynamic.rate_low']-c['dynamic.rate_high'])*qs,
           c['dynamic.w']*d['omega'],-c['dynamic.k']*d['slow_deg']/a.DEG]
    mask=d['valid']&d['slow_usable']&(d['t']>=lo)&(d['t']<hi)
    identity=float(np.max(abs(sum(terms)[mask]-d['torque_cmd_nm'][mask])))
    assert identity<1e-6
    ys=[theta,d['torque_cmd_nm'],*terms,q,qs,d['omega'],d['iq_ma']*.001]
    tt,yy=bin_data(d,mask,ys)
    fs=np.linspace(.20,.35,501)
    errors=[]
    for f in fs:
        _,pred=fit(tt,yy[:,0],f)
        errors.append(np.sum((yy[:,0]-pred)**2))
    f=float(fs[np.argmin(errors)])
    co,pred=fit(tt,yy,f)
    h=co[2]-1j*co[3]
    _,pred3=fit(tt,yy,f,3)
    _,trend=fit(tt,yy,0,harmonics=0)
    variance=np.sum((yy-trend)**2,axis=0)
    comps={}
    for j,name in enumerate(['angle','rate','wheel','slow'],start=2):
        rel=h[j]*np.exp(-1j*np.angle(h[0]))
        comps[name]=dict(amplitude_nominal_nm=float(abs(h[j])),phase_relative_angle_deg=float(np.angle(h[j]/h[0])*a.DEG),
                         in_phase_nominal_nm=float(rel.real),quadrature_nominal_nm=float(rel.imag))
    effective={}
    for name,scale,rl in [('current',1,c['dynamic.rate_low']),('W_0p0031',.0031/c['dynamic.w'],c['dynamic.rate_low']),('Rlow20',1,20)]:
        alt=h[1]+(scale-1)*h[4]+(rl-c['dynamic.rate_low'])*h[7]
        ratio=alt/h[0]
        delta=(scale-1)*terms[2]+(rl-c['dynamic.rate_low'])*qs
        effective[name]=dict(w=c['dynamic.w']*scale,rate_low=rl,
            amplitude_nominal_nm=float(abs(alt)),phase_relative_angle_deg=float(np.angle(ratio)*a.DEG),
            quadrature_coefficient=float(ratio.imag/(2*np.pi*f)),
            command_change_rms_nominal_nm=a.rms(delta[mask]),
            command_change_peak_nominal_nm=float(np.max(abs(delta[mask]))),
            meaning='Fixed measured state phasors only, not a predicted response after changing controller')
    bins=[]
    period=1/f
    for start in np.arange(lo,hi-period+.001,period):
        m=mask&(d['t']>=start)&(d['t']<start+period)
        bins.append(dict(start_s=float(start),roll_p2p_deg=float(np.ptp(theta[m])*a.DEG),
                         q_rms_deg_s=a.rms(q[m])*a.DEG,iq_rms_a=a.rms(d['iq_ma'][m]*.001)))
    return dict(start_s=lo,end_s=hi,frequency_hz=f,period_s=period,component_sum_max_error_nominal_nm=identity,
        components=comps,wheel_vs_rate_quadrature_cancellation_fraction=float(-comps['wheel']['quadrature_nominal_nm']/comps['rate']['quadrature_nominal_nm']),
        angle_single_frequency_variance_fraction=float(1-np.sum((yy[:,0]-pred[:,0])**2)/variance[0]),
        angle_three_harmonic_variance_fraction=float(1-np.sum((yy[:,0]-pred3[:,0])**2)/variance[0]),
        torque_single_frequency_variance_fraction=float(1-np.sum((yy[:,1]-pred[:,1])**2)/variance[1]),
        torque_three_harmonic_variance_fraction=float(1-np.sum((yy[:,1]-pred3[:,1])**2)/variance[1]),
        fixed_state_candidates=effective,cycle_length_windows=bins), (tt,yy,pred3)


def main():
    src=a.read(a.OUT/'results.json');z=np.load(a.OUT/'audited_arrays.npz')
    rows=[];fig,axs=plt.subplots(3,2,figsize=(14,10),layout='constrained')
    for i,r in enumerate(x for x in src['records'] if x['classification']=='main_record'):
        d={k[2:]:z[k] for k in z.files if k.startswith(f'{i}_')};t=d['t'];c=r['config'];raw=d['roll_rad']
        change=np.r_[False,np.diff(raw)!=0]
        onset=float(t[np.flatnonzero(d['valid']&(t>=40)&change)[0]])
        end=r['balance_last_valid_s']-1
        row=dict(name=r['name'],roll_defined_motion_proxy_s=onset,
                 proxy_definition='First received raw roll change after 40 s, followed by sustained updates; user-authorized motion proxy, not measured rear-speed onset',
                 stationary_reference=a.window(d,c,20,onset-5),
                 moving_including_transition=a.window(d,c,onset,end),
                 moving_after_3s=a.window(d,c,onset+3,end))
        base=float(np.median(raw[d['valid']&(t>=20)&(t<40)]))
        row['roll_threshold_crossings_s']={str(th):float(t[np.flatnonzero(d['valid']&(t>=40)&(abs(raw-base)*a.DEG>th))[0]]) for th in [.001,.005,.01,.02]}
        k=np.searchsorted(t,onset)
        row['first_change_step_deg']=dict(raw=float((raw[k]-raw[k-1])*a.DEG),observer=float((d['observer_estimate_rad'][k]-d['observer_estimate_rad'][k-1])*a.DEG))
        row['onset_context_1s']=[]
        for start in np.arange(49,59):
            m=d['valid']&(t>=start)&(t<start+1)
            row['onset_context_1s'].append(dict(start_s=float(start),q_rms_deg_s=a.rms(d['rate_filtered_rad_s'][m])*a.DEG,raw_span_deg=float(np.ptp(raw[m])*a.DEG)))
        obs=d['observer_estimate_rad']*a.DEG
        row['stationary_drift_20_50s']={}
        m=d['valid']&(t>=20)&(t<50)
        row['stationary_drift_20_50s']=dict(raw_gyro_mean_deg_s=float(np.mean(d['rate_rad_s'][m])*a.DEG),
            correction_mean_deg_s=float(np.mean(d['observer_correction_rad'][m])/.002*a.DEG),
            observer_fitted_slope_deg_s=float(np.polyfit(t[m],obs[m],1)[0]),
            meaning='Received-sample averages; nonzero gyro mean can include real slow roll, mounting coupling and bias; no bias identification')
        row['feedback'],curves=phasor_summary(d,c,onset+3,end)
        row['feedback_window_sensitivity']=[]
        for lo in [onset+1,onset+3,onset+5,60]:
            rr,_=phasor_summary(d,c,lo,end)
            row['feedback_window_sensitivity'].append({k:rr[k] for k in ['start_s','frequency_hz','wheel_vs_rate_quadrature_cancellation_fraction','fixed_state_candidates']})
        # R02 permits a descriptive early/late trend comparison on equal windows.
        row['equal_duration_moving_windows']=[a.window(d,c,start,start+10) for start in np.arange(onset+3,end-10+.001,10)]
        tt,yy,pred=curves
        m=d['valid']&(t>=40)&(t<end)
        axs[0,i].plot(t[m],obs[m],label='Observer');axs[0,i].plot(t[m],raw[m]*a.DEG,label='Raw Euler',alpha=.7)
        axs[0,i].axvline(onset,color='k',ls='--',label='Roll-defined motion proxy');axs[0,i].set_title(r['name']);axs[0,i].legend(fontsize=7)
        axs[1,i].plot(tt,yy[:,1],lw=.7,label='Command');axs[1,i].plot(tt,pred[:,1],lw=1,label='3-harmonic fit');axs[1,i].legend(fontsize=7)
        f=row['feedback']['frequency_hz']
        for name,sty in [('angle','C0'),('rate','C1'),('wheel','C2'),('slow','C3')]:
            comp=row['feedback']['components'][name]
            axs[2,i].arrow(0,0,comp['in_phase_nominal_nm'],comp['quadrature_nominal_nm'],head_width=min(.005,comp['amplitude_nominal_nm']*.3),length_includes_head=True,color=sty,label=name)
        axs[2,i].set_title(f'Fundamental components at {f:.3f} Hz');axs[2,i].legend(fontsize=8);axs[2,i].set_aspect('equal',adjustable='datalim')
        axs[2,i].set_xlabel('In phase with angle (nominal Nm)');axs[2,i].axhline(0,color='gray',lw=.5);axs[2,i].axvline(0,color='gray',lw=.5)
        rows.append(row)
    for ax in axs.flat:ax.grid(alpha=.2)
    for ax in axs[1]:ax.set_xlabel('Seconds from first sample')
    for ax,lab in zip(axs[:,0],['Angle (deg)','Command (nominal Nm)','Quadrature to angle (nominal Nm)']):ax.set_ylabel(lab)
    fig.savefig(a.OUT/'motion_feedback.png',dpi=150);plt.close(fig)
    out=dict(records=rows,user_clarification='40 s is only a stationary lower bound. User permits sustained roll changes as moving-segment proxy. Actual motion command time still unrecorded.',
        source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [a.OUT/'results.json',a.OUT/'audited_arrays.npz']})
    (a.OUT/'motion_feedback.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    for r in rows:
        print(json.dumps({k:r[k] for k in ['name','roll_defined_motion_proxy_s','roll_threshold_crossings_s','feedback','stationary_drift_20_50s']},indent=2))


if __name__=='__main__':main()
