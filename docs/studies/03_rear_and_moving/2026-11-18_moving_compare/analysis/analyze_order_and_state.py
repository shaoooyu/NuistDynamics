"""Measured rear-shaft order fits and working-point confounding.

Integration/interpolation is confined to the 20 Hz rear-speed phase proxy;
500 Hz balance observations are not gap-filled. No phase-lock causality claim.
"""
import json,hashlib
import numpy as np
import analyze_compare as a
import matplotlib.pyplot as plt


def linear_fit(tt,y,phase,orders):
    x=tt-tt.mean();cols=[np.ones(len(tt)),x]
    for order in orders:cols.extend([np.cos(order*phase),np.sin(order*phase)])
    X=np.column_stack(cols);co=np.linalg.lstsq(X,y,rcond=None)[0];pred=X@co
    trend=np.column_stack([np.ones(len(tt)),x]);res=y-trend@np.linalg.lstsq(trend,y,rcond=None)[0]
    fraction=1-np.sum((y-pred)**2,axis=0)/np.sum(res**2,axis=0)
    return co,pred,fraction


def at_frequency(d,lo,hi,f):
    tt,yy=a.feedback.bin_data(d,d['valid']&(d['t']>=lo)&(d['t']<hi),[d['observer_estimate_rad']*a.DEG,d['rate_filtered_rad_s']*a.DEG,d['torque_cmd_nm']])
    co,_,frac=linear_fit(tt,yy,2*np.pi*f*(tt-tt[0]),[1])
    return {name:dict(amplitude=float(np.hypot(co[2,j],co[3,j])),variance_fraction=float(frac[j])) for j,name in enumerate(['angle_deg','q_deg_s','u_nominal_nm'])}


def main():
    src=a.read(a.OUT/'results.json');z=np.load(a.OUT/'audited_arrays.npz');rows=[]
    fig,axs=plt.subplots(3,2,figsize=(14,10),layout='constrained')
    for i,r in enumerate(src['records']):
        n=r['name'];d={k[len(n)+1:]:z[k] for k in z.files if k.startswith(n+'_')}
        m={k[len(n)+8:]:z[k] for k in z.files if k.startswith(n+'_motion_')}
        c=r['config'];w=r['windows']['moving'];lo=r['rear_on_s']+5;hi=lo+30
        mask=d['valid']&(d['t']>=lo)&(d['t']<hi)
        tt,yy=a.feedback.bin_data(d,mask,[d['observer_estimate_rad']*a.DEG,d['rate_filtered_rad_s']*a.DEG,d['torque_cmd_nm']])
        fresh=((m['flags'].astype(int)&67)==67)&np.isfinite(m['rear_actual_rpm'])
        mt=m['t'][fresh];mr=m['rear_actual_rpm'][fresh]
        phase=np.r_[0,np.cumsum((mr[1:]+mr[:-1])*.5*np.diff(mt)/60*2*np.pi)]
        ip=np.interp(tt,mt,phase)
        # Order-0.5 is a candidate two-shaft-revolution period, not a measured encoder phase.
        co,pred,frac=linear_fit(tt,yy,ip,[.5,1,1.5,2])
        # Learn the periodic waveform on the first half, evaluate the second.
        cols=[np.ones(len(tt)),tt-tt.mean()]
        for order in [.5,1,1.5,2]:cols.extend([np.cos(order*ip),np.sin(order*ip)])
        design=np.column_stack(cols);train=tt<lo+15;test=~train
        learned=np.linalg.lstsq(design[train],yy[train],rcond=None)[0]
        prediction=design[test]@learned
        nuisance=np.column_stack([np.ones(test.sum()),tt[test]-tt[test].mean()])
        observed_dynamic=yy[test]-nuisance@np.linalg.lstsq(nuisance,yy[test],rcond=None)[0]
        predicted_dynamic=prediction-nuisance@np.linalg.lstsq(nuisance,prediction,rcond=None)[0]
        holdout=1-np.sum((observed_dynamic-predicted_dynamic)**2,axis=0)/np.sum(observed_dynamic**2,axis=0)
        order_amps={str(o):{name:float(np.hypot(co[2+2*j,k],co[3+2*j,k])) for k,name in enumerate(['angle_deg','q_deg_s','u_nominal_nm'])} for j,o in enumerate([.5,1,1.5,2])}
        freq=w['rear_actual_rpm']['mean']/60
        scans=[]
        for f in np.arange(.13,.201,.0005):
            cf,pf,vf=linear_fit(tt,yy,2*np.pi*f*(tt-tt[0]),[1,2,3,4]);scans.append((vf[0],f,cf,pf,vf))
        best=max(scans,key=lambda x:x[0]);v,f,cf,pf,vf=best
        harmonic={str(j+1):dict(angle_deg=float(np.hypot(cf[2+2*j,0],cf[3+2*j,0])),q_deg_s=float(np.hypot(cf[2+2*j,1],cf[3+2*j,1]))) for j in range(4)}
        # Compare the same temporal frequencies before/during/after motion.
        fixed={}
        for stage in ['stationary','moving','post_stop']:
            ww=r['windows'][stage]
            fixed[stage]={str(round(ff,5)):at_frequency(d,ww['start_s'],ww['end_s'],ff) for ff in [f,2*f]}
        state={}
        for stage,sl,sh in [('before_motion',r['rear_on_s']-5,r['rear_on_s']-1),('moving',lo,hi),('after_stop',r['rear_disabled_s']+10,r['rear_disabled_s']+40)]:
            ix=d['valid']&d['slow_usable']&(d['t']>=sl)&(d['t']<sh)
            state[stage]=dict(angle_mean_deg=float(np.mean(d['observer_estimate_rad'][ix])*a.DEG),raw_roll_mean_deg=float(np.mean(d['roll_rad'][ix])*a.DEG),
                observer_minus_raw_deg=float(np.mean(d['observer_estimate_rad'][ix]-d['roll_rad'][ix])*a.DEG),
                slow_mean_deg=float(np.mean(d['slow_deg'][ix])),wheel_mean_rpm=float(np.mean(d['wheel_rpm'][ix])),
                u_mean_nominal_nm=float(np.mean(d['torque_cmd_nm'][ix])),rate_term_mean_nominal_nm=float(np.mean(c['dynamic.rate_high']*d['rate_filtered_rad_s'][ix]+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s'][ix])))
        # First post-stop 5 s window meeting an engineering comparison threshold.
        stop_windows=[]
        for dt in np.arange(0,16,.5):
            sl=r['rear_disabled_s']+dt;ix=d['valid']&(d['t']>=sl)&(d['t']<sl+5)
            stop_windows.append(dict(seconds_after_disable=float(dt),q_rms_deg_s=a.old.rms(d['rate_filtered_rad_s'][ix])*a.DEG))
        low=next((x['seconds_after_disable'] for x in stop_windows if x['q_rms_deg_s']<.05),None)
        row=dict(name=n,mean_rear_revolutions_hz=freq,time_harmonic_base_hz=float(f),time_harmonic_variance_fractions=vf.tolist(),time_harmonic_amplitudes=harmonic,
            integrated_speed_order_variance_fractions=frac.tolist(),integrated_speed_order_amplitudes=order_amps,
            first15s_fit_last15s_detrended_holdout_fraction=holdout.tolist(),
            holdout_definition='First 15 s trains periodic coefficients, next 15 s tests using measured rear-speed phase. Actual and predicted test outputs each have their own linear trend removed. Not plant-model validation.',
            rear_phase_interpolation_max_gap_s=float(np.max(np.diff(mt[(mt>=lo)&(mt<=hi)]))),fixed_frequency_comparison=fixed,states=state,
            post_disable_first_5s_window_below_0p05_deg_s=low,post_disable_5s_windows=stop_windows)
        for j,lab in enumerate(['Angle (deg)','LP8 rate (deg/s)']):
            axs[j,i].plot(tt-r['rear_on_s'],yy[:,j],lw=.6,label='Observed')
            axs[j,i].plot(tt-r['rear_on_s'],pred[:,j],lw=.9,label='Rear-speed orders 0.5,1,1.5,2')
            axs[j,i].set_ylabel(lab);axs[j,i].grid(alpha=.2)
        axs[0,i].set_title(f'{n}: rear {freq:.3f} rev/s; two-revolution order fit');axs[0,i].legend(fontsize=7)
        axs[1,i].set_xlabel('Seconds after rear enabled')
        means=[]
        for st in np.arange(-15,36,1):
            sl=r['rear_disabled_s']+st;ix=d['valid']&(d['t']>=sl)&(d['t']<sl+1)
            means.append(a.old.rms(d['rate_filtered_rad_s'][ix])*a.DEG)
        axs[2,i].plot(np.arange(-15,36)+.5,means);axs[2,i].axvline(0,c='orange',ls='--');axs[2,i].axhline(.05,c='gray',ls=':');axs[2,i].grid(alpha=.2)
        axs[2,i].set_xlabel('Seconds after rear disabled');axs[2,i].set_ylabel('1 s LP8 rate RMS (deg/s)')
        rows.append(row)
    # Algebraic contrast at the same reference W; diagnostic, not causal attribution.
    sa,sb=[x['states']['moving'] for x in rows];cc=src['records'][1]['config']
    offsets={k:sb[k]-sa[k] for k in ['angle_mean_deg','slow_mean_deg','wheel_mean_rpm']}
    offsets['slow_difference_equivalent_rpm_at_B_W']=cc['dynamic.k']/cc['dynamic.w']*(sb['slow_mean_deg']-sa['slow_mean_deg'])/a.DEG*30/np.pi
    offsets['meaning']='Same-angle quasi-static reference algebra only; not percentage causally explained by slow reference'
    fig.savefig(a.OUT/'order_and_stop.png',dpi=140);plt.close(fig)
    out=dict(records=rows,moving_state_contrast=offsets,source_hashes={p.name:a.digest(p) for p in [a.OUT/'results.json',a.OUT/'audited_arrays.npz']})
    (a.OUT/'order_and_state.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    for r in rows:print(json.dumps({k:r[k] for k in ['name','mean_rear_revolutions_hz','time_harmonic_base_hz','time_harmonic_variance_fractions','time_harmonic_amplitudes','integrated_speed_order_variance_fractions','states','post_disable_first_5s_window_below_0p05_deg_s']},indent=2))
    print('WORKING POINT',offsets)

if __name__=='__main__':main()
