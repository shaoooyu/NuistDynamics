"""Actuator-side integral identification and slow-envelope diagnostics.

No vehicle COM assumption; no firmware edits. Models are fitted from logged
inputs and tested on withheld blocks and other recordings. They do not turn
closed-loop roll oscillations into an identified external disturbance.
"""
from pathlib import Path
import importlib.util
import json
import hashlib
import sys
import numpy as np
import pandas as pd

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
spec=importlib.util.spec_from_file_location('base',HERE/'analyze_v3.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
RPM=base.RPM


def load_main(path):
    return base.old.read(path)


def integrate_blocks(d,lo,hi,h=.5):
    # Reconstruct a uniform 2ms grid across observed gaps (max gap audited
    # separately); trapezoidal integrals avoid differentiating noisy rpm.
    n=round(h/.002);count=int(np.floor((hi-lo)/h+1e-9))
    t=lo+np.arange(count*n+1)*.002
    vals={k:np.interp(t,d.t,d[k]) for k in ['wheel_rpm','rate_rad_s','torque_cmd_nm','iq_ma']}
    w=vals['wheel_rpm']/RPM+vals['rate_rad_s']
    streams=[vals['torque_cmd_nm'],vals['iq_ma']/1000,w,np.sign(w)]
    avg=[]
    for v in streams:
        area=np.r_[0,np.cumsum(.5*(v[1:]+v[:-1])*.002)]
        avg.append(np.diff(area[::n])/h)
    return dict(t=t[:-1:n]+h/2,y=np.diff(w[::n])/h,u=avg[0],iq=avg[1],w=avg[2],sign=avg[3])


def design(z,kind='coulomb',input_key='u'):
    return np.column_stack([z[input_key]]+([z['w']] if kind=='linear_speed' else [])+
                           ([z['sign']] if kind!='offset' else [])+[np.ones(len(z['y']))])


def assess(z,c,kind='coulomb',input_key='u'):
    y=z['y'];res=y-design(z,kind,input_key)@c
    return dict(n=len(y),rmse_rad_s2=float(np.sqrt(np.mean(res**2))),
        r2=float(1-np.sum(res**2)/np.sum((y-y.mean())**2)),
        mean_error_rad_s2=float(np.mean(res)))


def fit(z,kind='coulomb',input_key='u'):
    # Constant sign at standstill makes Coulomb and offset columns dependent.
    # Treat integration roundoff as zero, not a huge cancelling coefficient.
    X=design(z,kind,input_key);c,_,rank,_=np.linalg.lstsq(X,z['y'],rcond=1e-8)
    return dict(coef=c.tolist(),rank=int(rank),**assess(z,c,kind,input_key))


def subset(z,mask):return {k:v[mask] for k,v in z.items()}


def decay(d,lo,hi,fit_end=None):
    t=np.arange(lo,hi,dtype=float)+.5
    y=np.array([d[(d.t>=a-.5)&(d.t<a+.5)].wheel_rpm.mean() for a in t])
    use=t<(fit_end if fit_end is not None else hi)
    fits=[]
    for tau in np.arange(2,100.01,.1):
        X=np.column_stack([np.exp(-(t-lo)/tau),np.ones(len(t))])
        c=np.linalg.lstsq(X[use],y[use],rcond=None)[0]
        fits.append((np.sum((y[use]-X[use]@c)**2),tau,c,X@c))
    sse,tau,c,pred=min(fits,key=lambda a:a[0])
    # A residual-cost plateau is reported as sensitivity, not statistical CI.
    near=[a[1] for a in fits if a[0]<=1.1*sse]
    return dict(window=[lo,hi],fit_end=fit_end,tau_s=float(tau),amplitude_rpm=float(c[0]),offset_rpm=float(c[1]),
        fit_rmse_rpm=float(np.sqrt(sse/use.sum())),cost_10pct_tau_range=[min(near),max(near)],
        test_rmse_rpm=float(np.sqrt(np.mean((y[~use]-pred[~use])**2))) if (~use).any() else None), (t,y,pred)


def transfer_waveform(path,wa,wb,calibration=None):
    d=load_main(path);m=load_main(path.with_suffix('.motion.csv'))
    m=m[(m.t>=wa[0]-.1)&(m.t<wb[1]+.1)]
    mt=m.t.to_numpy();rpm=m.rear_actual_rpm.to_numpy()
    turn=np.r_[0,np.cumsum(.5*(rpm[1:]+rpm[:-1])*np.diff(mt)/60)]
    coeff=[];parts=[]
    for lo,hi in [wa,wb]:
        z=d[(d.t>=lo)&(d.t<hi)].iloc[::5]
        t=z.t.to_numpy();phase=np.pi*np.interp(t,mt,turn)
        H=np.column_stack([v for k in range(1,5) for v in [np.sin(k*phase),np.cos(k*phase)]])
        L=np.column_stack([np.ones(len(t)),t-t.mean()]);y=z.observer_estimate_rad.to_numpy()*base.DEG
        coeff.append(np.linalg.lstsq(np.column_stack([L,H]),y,rcond=None)[0]);parts.append((L,H,y,phase))
    L,H,y,phase=parts[1]
    def detrend(z):return z-L@np.linalg.lstsq(L,z,rcond=None)[0]
    y=detrend(y);pred=detrend(H@coeff[0][2:])
    result=dict(train_window=wa,test_window=wb,orders=[.5,1,1.5,2],
        note='Continuous integrated rear phase; no harmonic refit on test. Each test waveform is detrended to exclude mean/drift prediction.',
        test_rms_deg=float(np.sqrt(np.mean(y*y))),prediction_rmse_deg=float(np.sqrt(np.mean((pred-y)**2))),
        prediction_r2=float(1-np.sum((pred-y)**2)/np.sum(y*y)))
    # Oracle phase/gain refit on TEST for diagnosis only, never validation.
    best=None
    for shift in np.linspace(-np.pi,np.pi,721):
        Hs=np.column_stack([v for k in range(1,5) for v in [np.sin(k*(phase+shift)),np.cos(k*(phase+shift))]])
        p=detrend(Hs@coeff[0][2:]);gain=np.dot(p,y)/np.dot(p,p)
        if gain<0:continue
        rmse=float(np.sqrt(np.mean((gain*p-y)**2)))
        if best is None or rmse<best['rmse_deg']:best=dict(phase_shift_deg=shift*180/np.pi,gain=gain,rmse_deg=rmse)
    result['test_fitted_phase_gain_diagnostic_only']=best
    if calibration is not None:
        shift=calibration['phase_shift_deg']*np.pi/180
        Hs=np.column_stack([v for k in range(1,5) for v in [np.sin(k*(phase+shift)),np.cos(k*(phase+shift))]])
        p=detrend(Hs@coeff[0][2:])*calibration['gain']
        result['other_record_calibration']=dict(phase_shift_deg=calibration['phase_shift_deg'],gain=calibration['gain'],
            rmse_deg=float(np.sqrt(np.mean((p-y)**2))),r2=float(1-np.sum((p-y)**2)/np.sum(y*y)))
    return result


def main():
    x=base.load();d=x['main']
    olddir=ROOT/'experiments/2026-11-19_moving_reference_on'
    cycle=ROOT/'experiments/2026-11-18_moving_cycle_check/20261118_224441_336475_A_20_30_20_069be6.csv'
    p1=next(p for p in olddir.glob('*120952*.csv') if '.' not in p.stem)
    p2=next(p for p in olddir.glob('*121313*.csv') if '.' not in p.stem)
    datasets={'v3':d,'v2_r1':load_main(p1),'v2_r2':load_main(p2),'old_s1':load_main(cycle)}
    windows={'v3_20':('v3',72.9,96.9),'v3_30':('v3',101.9,107.8),
        'v3_stop':('v3',107.9,120),'v3_static':('v3',120,170),
        'v2_r1_20':('v2_r1',87,99.5),'v2_r1_30':('v2_r1',104.5,112.8),
        'v2_r2_20':('v2_r2',96,114.5),'old_s1_20':('old_s1',62.57,82.57),
        'old_s1_30':('old_s1',92.088,108.088)}
    blocks={name:integrate_blocks(datasets[key],lo,hi) for name,(key,lo,hi) in windows.items()}
    train=blocks['v3_20'];fit0=fit(train);coef=np.array(fit0['coef'])
    out=dict(model='mean(d omega_absolute / dt) = a*mean(command_Nm) + c*mean(sign(omega_absolute)) + d',
        training_window=windows['v3_20'],block_s=.5,train=fit0,
        source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [x['path'],p1,p2,cycle]},
        validation={name:assess(z,coef) for name,z in blocks.items()},
        refits={name:fit(z) for name,z in blocks.items()},
        alternatives={kind:fit(train,kind) for kind in ['offset','linear_speed']},
        current_model=fit(train,input_key='iq'))
    out['window_and_block_sensitivity']={str(h):fit(integrate_blocks(d,lo,hi,h)) for h,lo,hi in
        [(h,72.9,96.9) for h in [.25,.5,1.0]]}
    out['moving_gain_sensitivity']={name:{str(h):fit(integrate_blocks(datasets[key],lo,hi,h))
        for h in [.25,.5,1]} for name,(key,lo,hi) in windows.items() if name.endswith('_20') or name.endswith('_30')}
    held=[]
    for lo in [72.9,78.9,84.9,90.9]:
        test=(train['t']>=lo)&(train['t']<lo+6)
        f=fit(subset(train,~test));held.append(dict(start=lo,coef=f['coef'],**assess(subset(train,test),np.array(f['coef']))))
    out['leave_one_6s_block_out']=held
    a=coef[0];J=.008352841
    out['physical_interpretation']=dict(nominal_gain_from_flywheel_only=1/J, fitted_gain=a,
        J_over_command_torque_gain=1/a, command_torque_gain_if_J_equals_flywheel=a*J,
        note='Only torque gain divided by total rotating inertia is identified. J includes motor and couplings; flywheel-only J is a lower bound, not a complete independent calibration.')
    out['decays']=[];curves=[]
    for lo,hi,fit_end in [(120,160,None),(120,170,None),(122,162,None),(125,165,None),(122,152,None),(120,170,150)]:
        r,c=decay(d,lo,hi,fit_end);out['decays'].append(r);curves.append(c)
    source_transfer=transfer_waveform(cycle,(62.57,82.57),(92.088,108.088))
    calibration=source_transfer['test_fitted_phase_gain_diagnostic_only']
    out['20_to_30_waveform_transfer']={
        'calibration_record':'old_s1; exploratory cross-record check, not prospectively blind validation',
        'v3':transfer_waveform(x['path'],(72.9,96.9),(101.9,107.8),calibration),
        'v2_r1':transfer_waveform(p1,(87,99.5),(104.5,112.8),calibration),
        'old_s1':source_transfer}
    # Reduced mean-loop candidates. Hold fast quasi-static gain at K/W;
    # compute crossover/phase for a rectangular T-second averaging kernel.
    # These are NOT full vehicle stability margins.
    out['reduced_mean_loop_candidates']=[]
    for ki in [2.2e-6,2.75e-6,3.3e-6,4.4e-6]:
        k=112*ki/.0036414;tau=1/k
        for T in [4,6,6.68]:
            w=np.linspace(.0001,2*np.pi/T*.999,100000)
            mag=k*np.sinc(w*T/(2*np.pi))/w
            ix=np.flatnonzero(mag<=1)[0];wc=float(w[ix])
            out['reduced_mean_loop_candidates'].append(dict(ki=ki,mean_window_s=T,tau_no_delay_s=tau,
                crossover_rad_s=wc,margin_deg_reduced_only=90-wc*T/2*180/np.pi))
    out['reserve_observed']=dict(max_abs_flywheel_rpm=float(d[d['mode']==2].wheel_rpm.abs().max()),
        max_abs_command_nm=float(d[d['mode']==2].torque_cmd_nm.abs().max()),
        wheel_trip_rpm=2000,command_limit_nm=1.6,
        flywheel_only_max_momentum_Nms=float(d[d['mode']==2].wheel_rpm.abs().max()/RPM*J),
        flywheel_only_trip_momentum_Nms=2000/RPM*J)
    def finite(v):
        if isinstance(v,dict):return {k:finite(z) for k,z in v.items()}
        if isinstance(v,list):return [finite(z) for z in v]
        if isinstance(v,np.generic):return v.item()
        if isinstance(v,float) and not np.isfinite(v):return None
        return v
    (HERE/'v3_deeper_results.json').write_text(json.dumps(finite(out),ensure_ascii=False,indent=2),encoding='utf-8')
    if '--no-plot' in sys.argv:
        print('Wrote deeper results, leaving existing figure unchanged.')
        return
    sys.path.insert(0,str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    for ax,name in zip(axs[0],['v3_20','old_s1_30']):
        z=blocks[name];ax.plot(z['t'],z['y'],label='Measured interval acceleration')
        ax.plot(z['t'],design(z)@coef,label='V3-20 fitted model',ls='--')
        ax.set_title(name+'; R2='+format(out['validation'][name]['r2'],'.4f'));ax.set_xlabel('Time (s)');ax.set_ylabel('rad/s2');ax.legend(fontsize=8)
    ax=axs[1,0];t,y,p=curves[1];ax.plot(t,y,label='1s flywheel average');ax.plot(t,p,label='Fit over 120-170s')
    t,y,p=curves[-1];ax.plot(t,p,ls='--',label='Fit only 120-150s; then predict');ax.axvline(150,color='grey',ls=':')
    ax.set_xlabel('Time (s)');ax.set_ylabel('Flywheel rpm');ax.legend(fontsize=8)
    ax=axs[1,1]
    for ki in [2.2e-6,2.75e-6,3.3e-6,4.4e-6]:
        tau=.0036414/(112*ki);t=np.linspace(0,60,301);ax.plot(t,np.exp(-t/tau),label=f'Ki={ki*1e6:g}e-6')
    ax.set_title('Assumed quasi-static mean-loop model; no gates/delay')
    ax.set_xlabel('Time (s)');ax.set_ylabel('Normalized mean-speed error');ax.legend(fontsize=8)
    for ax in axs.flat:ax.grid(alpha=.2)
    fig.savefig(HERE/'v3_deeper_models.png',dpi=150);plt.close(fig)
    print(json.dumps({k:out[k] for k in ['train','validation','refits','current_model','physical_interpretation','decays','reserve_observed']},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
