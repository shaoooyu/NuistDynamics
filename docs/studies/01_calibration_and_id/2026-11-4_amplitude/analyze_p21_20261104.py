"""Validate profile 21 against its frozen amplitude scenario and model pool.

Raw data and the 524 prior models are immutable. Threshold screens below are
explicit sensitivity scenarios, not confidence regions or replacement models.
"""
from pathlib import Path
import hashlib
import importlib.util
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
OLD = BASE.parent / '2026-11-4_dynamic'
spec = importlib.util.spec_from_file_location('validation_methods',
    BASE.parent / '2026-11-3_joint_gain/analyze_validation_20261104.py')
v = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v)
OUT = BASE / 'analysis/validation_20261104'


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def complex_mean(part):
    return complex(part['h_real'], part['h_imag'])


def periods(part):
    return np.array(part['period_h_real']) + 1j*np.array(part['period_h_imag'])


def aggregate(windows):
    keys = ['low_q_rms_deg_s','off_target_low_q_rms_deg_s','roll_std_deg',
            'iq_rms_A','torque_rms_nm','hf20_30','hf20_200','hf50_200']
    result = {key:rms([w[key] for w in windows]) for key in keys}
    result['mean_rpm'] = float(np.mean([w['mean_rpm'] for w in windows]))
    result['target_fraction_low_q_power'] = 1-(result['off_target_low_q_rms_deg_s']/result['low_q_rms_deg_s'])**2
    return result


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    raw = BASE / 'DYN100_p21.csv'
    phase_path = BASE / 'analysis/phase/DYN100_p21_blocks.json'
    previous_path = OLD / 'analysis/p17_validation_20261104/results.json'
    pool_path = ROOT / 'docs/research/model_ensemble_20261102/model_members.npz'
    reference_path = BASE.parent / '2026-11-3_joint_gain/analysis/validation_20261104/phase/R85_V35_p17_blocks.json'
    sources = [raw, raw.with_suffix('.bin'), raw.with_suffix('.quality.json'),
               phase_path, previous_path, pool_path, reference_path]
    hashes = {str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    result = read(phase_path)
    previous = read(previous_path)
    reference = read(reference_path)
    _,d,quality,end = v.load_audited(raw)
    active = ((d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
              &(d['filter_valid']==1)&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4]))
    t = d['ident_tick']*.002
    origin = float(np.mean(d['roll_rad'][active&(t<10)]))
    full = dict(samples=int(active.sum()),
        peak_total_nm=float(np.max(abs(d['torque_cmd_nm'][active]))),
        peak_base_nm=float(np.max(abs(d['base_nm'][active]))),
        peak_iq_A=float(np.max(abs(d['iq_ma'][active]))*.001),
        peak_rpm=float(np.max(abs(d['wheel_rpm'][active]))),
        rpm_span=v.span(d['wheel_rpm'][active]),
        peak_q_deg_s=float(np.max(abs(d['rate_rad_s'][active]))*180/np.pi),
        peak_roll_from_first10s_mean_deg=float(np.max(abs(d['roll_rad'][active]-origin))*180/np.pi),
        mean_vbus_V=float(np.mean(d['vbus_mv'][active])*.001),
        missing_fraction=quality['unavailable_transmitted']/end['samples'],
        work_max_us=end['work_max_cycles']/170,
        base_guard_headroom_nm=.8-float(np.max(abs(d['base_nm'][active]))),
        speed_guard_headroom_rpm=800-float(np.max(abs(d['wheel_rpm'][active]))))
    windows=[]
    intervals=[dict(b,group='background') for b in result['blocks'] if 'phase' not in b]
    intervals.extend(dict(p,name=p['block']+f"_{p['start_s']}",group=f"{p['tone_peak_nm']:g}") for p in result['periods'])
    for part in sorted(intervals,key=lambda w:w['start_s']):
        mask=active&(t>=part['start_s'])&(t<part['end_s'])
        assert mask.sum()>=9900
        hf=v.bm.hf_metrics(d,mask)
        coefficients=v.fourier_fit(t[mask],d['rate_rad_s'][mask,None]*180/np.pi)[:,0]
        row=dict(name=part['name'],start_s=part['start_s'],group=part['group'],**part['motion'],
            samples=int(mask.sum()),mean_roll_deg=float(np.mean(d['roll_rad'][mask])*180/np.pi),
            peak_base_nm=float(np.max(abs(d['base_nm'][mask]))),
            peak_total_nm=float(np.max(abs(d['torque_cmd_nm'][mask]))),
            peak_iq_A=float(np.max(abs(d['iq_ma'][mask]))*.001),
            peak_abs_rpm=float(np.max(abs(d['wheel_rpm'][mask]))),
            hf20_30=hf['bands']['20-30']['rms']['rate_rad_s'],
            hf20_200=hf['bands']['20-200']['rms']['rate_rad_s'],
            hf50_200=hf['bands']['50-200']['rms']['rate_rad_s'],
            q_spectrum_peak_deg_s=abs(coefficients).tolist())
        row['q_harmonic_2_3_over_fundamental'] = float(np.sqrt(np.sum(abs(coefficients[[21,32]])**2))/abs(coefficients[10]))
        windows.append(row)
    groups={key:aggregate([w for w in windows if w['group']==key]) for key in ['background','0.006','0.018']}
    comparisons={name:{key:groups[num][key]/groups[den][key] for key in groups[num]
                      if key not in ['mean_rpm','target_fraction_low_q_power']}
                 for name,num,den in [('high_over_low','0.018','0.006'),
                                     ('high_over_background','0.018','background')]}
    local=[]
    for name,before,after in [('tone_2','background_2','background_3'),('tone_3','background_3','background_4')]:
        tones=aggregate([w for w in windows if w['name'].startswith(name+'_')])
        backgrounds=aggregate([w for w in windows if w['name'] in [before,after]])
        local.append(dict(tone=name,off_target_ratio=tones['off_target_low_q_rms_deg_s']/backgrounds['off_target_low_q_rms_deg_s'],
            tone_off_target_q=tones['off_target_low_q_rms_deg_s'],background_off_target_q=backgrounds['off_target_low_q_rms_deg_s']))
    high=dict(schedule=result['schedule'],fourier={key:part['by_amplitude']['0.018'] for key,part in result['fourier'].items()})
    q,theta,omega,command=v.channels(high)
    s=2j*np.pi*.55
    qhigh=result['fourier']['rate_rad_s']['by_amplitude']['0.018']
    qlow=result['fourier']['rate_rad_s']['by_amplitude']['0.006']
    hh=complex_mean(qhigh)
    hl=complex_mean(qlow)
    hp=periods(qhigh)
    amps=np.array(result['input_peak_nm_by_period'])
    high_mask=np.array(result['schedule']['peak_nm_by_period'])==.018
    loo=[]
    for i in range(4):
        mask=np.arange(4)!=i
        value=np.average(hp[mask],weights=amps[high_mask][mask]**2)
        loo.append(v.pack(value))
    low_residual=abs(periods(qlow)-hh)*amps[~high_mask]
    background_tone=np.array([b['background_tone_peak']['rate_rad_s'] for b in result['blocks'] if 'phase' not in b])
    old_prediction=previous['comparison']['predicted_from_mean_B']
    predicted=complex(old_prediction['real'],old_prediction['imag'])
    repeat=dict(high_period_gain_span=v.span(abs(hp)),
        high_period_phase_span_deg=v.span(np.angle(hp,deg=True)),
        high_leave_one_out=loo,
        high_vs_previous_dynamic=v.pack(hh/complex_mean(previous['phase_summary'])),
        high_vs_old_B=v.pack(hh/v.h(reference,'rate_rad_s')),
        high_vs_frozen_prediction=v.pack(hh/predicted),
        frozen_prediction_complex_error=float(abs(hh/predicted-1)),
        predicted_high_scatter_from_previous=previous['additive_background_amplitude_scenario'][2]['expected_relative_scatter_if_background_unchanged'],
        predicted_high_scatter_from_this_low=qlow['relative_period_scatter']/3,
        low_residual_if_high_response_applies_deg_s=low_residual.tolist(),
        low_residual_peak_rms_deg_s=rms(low_residual),
        background_tone_peak_rms_deg_s=rms(background_tone),
        background_tone_peak_span_deg_s=v.span(background_tone))
    proxies=v.plant_proxies(high)
    proxies['iq_over_command_scaled']=v.pack(v.h(high,'iq_ma')/(31.25*command))
    pool=np.load(pool_path)['relaxed']
    controller=dict(K=100.,R=8.,Rlow=10.5,shelf_hz=1.5,V=.0036414/100)
    prediction=v.design.response(pool,[.55],controller)
    pq,pw,pt=v.design.components(pool,[s])
    errors=dict(closed_q=abs(prediction['q'][:,0]/q-1),
        plant_q=abs(pq[:,0]/(q/command)-1),plant_omega=abs(pw[:,0]/(omega/command)-1),
        angle_gyro=abs((s*pt[:,0]/pq[:,0])/(s*theta/q)-1))
    combined=np.maximum.reduce(list(errors.values()))
    screens={}
    names=['Ge','Je','Jwe','Tq','Tw','alpha','Tz','Tp']
    for tolerance in [.05,.10,.20]:
        mask=combined<=tolerance
        screens[str(tolerance)]=dict(count=int(mask.sum()),
            parameter_spans={name:v.span(pool[mask,j]) for j,name in enumerate(names)} if mask.any() else {},
            original_pool_indices=np.flatnonzero(mask).tolist())
    model=dict(high_input_condition='0.55 Hz, 18 mNm, current dynamic controller',
        count=len(pool),error_min_median_max={key:np.quantile(value,[0,.5,1]).tolist() for key,value in errors.items()},
        joint_sensitivity_screens=screens,
        meaning='User-selected complex-error budgets 5/10/20 percent; correlated channels, no independence likelihood and no statistical confidence. Original pool retained.')
    np.savez(OUT/'conditional_model_errors.npz',original_pool_indices=np.arange(len(pool)),
             joint_max_error=combined,**errors)
    saved=dict(operator_confirmation='User confirmed no contact, unchanged configuration and no noticeable anomaly throughout profile 21.',
        source_sha256=hashes,quality=quality,end=end,dynamic_audit=result['dynamic'],full_record=full,
        amplitude_responses={key:part['by_amplitude'] for key,part in result['fourier'].items()},
        grouped_motion=groups,motion_ratios=comparisons,local_background_comparison=local,
        repetition_and_frozen_prediction=repeat,high_amplitude_plant_proxies=proxies,
        model_validation=model,windows=windows,
        notes=['No period rejected, no raw-data interpolation or baseline subtraction.',
               '18 mNm normalized frequency response is repeatable within this record. 6 mNm estimate is background-sensitive; amplitude ratio alone is not proof of a nonlinear plant.',
               'Off-target motion changes with excitation. Additive stationary background is not a sufficient whole-record description.',
               'No calibrated external lateral impulse or moving-vehicle disturbance was applied. Motor injection is a different input channel.',
               'Equivalent parameters use nominal torque commands; one frequency cannot separate Ge/Je or identify physical COM height.'],
        sources_unchanged=all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items()))
    assert saved['sources_unchanged']
    (OUT/'results.json').write_text(json.dumps(saved,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(13,8.5),layout='constrained')
    frequency=np.arange(1,101)/20
    for group,label,color in [('background','Background','gray'),('0.006','6 mNm','tab:blue'),('0.018','18 mNm','tab:orange')]:
        curves=np.array([w['q_spectrum_peak_deg_s'] for w in windows if w['group']==group])
        axes[0,0].semilogy(frequency,np.sqrt(np.mean(curves**2,axis=0)),'.-',ms=3,color=color,label=label)
    axes[0,0].set(xlim=(.15,1.8),xlabel='Frequency (Hz)',ylabel='Fourier peak amplitude (deg/s)',title='Background and non-target motion retained')
    centers=[w['start_s']+10 for w in windows]
    axes[0,1].plot(centers,[w['peak_base_nm'] for w in windows],'.-',label='Peak base command')
    axes[0,1].axhline(.8,color='tab:red',ls='--',label='Identification abort threshold')
    axes[0,1].set(xlabel='Identification time (s)',ylabel='Nominal Nm',title='Observed command use, not impact capacity')
    for key,label in [('hf20_30','20-30 Hz'),('hf20_200','20-200 Hz'),('hf50_200','50-200 Hz')]:
        axes[1,0].plot(centers,[w[key] for w in windows],'.-',label=label)
    axes[1,0].set(xlabel='Identification time (s)',ylabel='Rate RMS (deg/s)',title='High-frequency motion across the same run')
    axes[1,1].scatter(prediction['q'][:,0].real*180/np.pi,prediction['q'][:,0].imag*180/np.pi,s=8,alpha=.25,color='gray',label='524 frozen models')
    axes[1,1].plot(hp.real,hp.imag,'o',color='tab:orange',label='18 mNm periods')
    axes[1,1].plot(hh.real,hh.imag,'k*',ms=12,label='18 mNm mean')
    axes[1,1].plot(predicted.real,predicted.imag,'bx',ms=9,label='Frozen B-based prediction')
    axes[1,1].set(xlabel='Real ((deg/s)/Nm)',ylabel='Imaginary ((deg/s)/Nm)',title='0.55 Hz prediction checked against new data')
    for ax in axes.flat:
        ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(full_record=full,groups=groups,motion_ratios=comparisons,local_background=local,
        repetition=repeat,proxies=proxies,model_counts={key:value['count'] for key,value in screens.items()}),indent=2))


if __name__=='__main__':
    main()
