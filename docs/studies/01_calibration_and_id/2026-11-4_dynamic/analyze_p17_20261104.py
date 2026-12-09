"""Validate the first dynamic p17 against frozen predictions and all periods."""
from pathlib import Path
import importlib.util
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
OLD=BASE.parent/'2026-11-3_joint_gain'
spec=importlib.util.spec_from_file_location('n1_methods',OLD/'analyze_n1_p17_20261104.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
v=m.v
OUT=BASE/'analysis/p17_validation_20261104'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    path=BASE/'DYN100_p17.csv'
    frozen_path=OLD/'analysis/static_dynamic_k100_20261104/results.json'
    saved=OLD/'analysis/N1_p17_validation_20261104/results.json'
    files=[path,path.with_suffix('.bin'),path.with_suffix('.quality.json'),frozen_path,saved]
    hashes={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    phase=v.read(BASE/'analysis/phase/DYN100_p17_blocks.json')
    old=v.read(saved)
    reference=v.read(OLD/'analysis/validation_20261104/phase/R85_V35_p17_blocks.json')
    n1=v.read(OLD/'analysis/N1_p17_validation_20261104/phase/N1_R85_V30_p17_blocks.json')
    lines,d,quality,end=v.load_audited(path)
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
    analysis=m.window_analysis(d,valid)
    q,t,w,u=v.channels(reference); np_q,nt,nw,nu=v.channels(phase)
    s=2j*np.pi*.55
    target=dict(K=100.,R=8.,Rlow=10.5,shelf_hz=1.5,V=.0036414/100)
    original=dict(K=104.04,R=8.5,V=35e-6)
    pred=q/(1-(100-104.04)*t-(v.design.cf(target,s)-v.design.cf(original,s))*q)
    h=v.h(phase,'rate_rad_s');hp=v.h(phase,'rate_rad_s',True);hb=v.h(reference,'rate_rad_s')
    weights=np.square(phase['input_peak_nm_by_period'])
    loo=[]
    for i in range(4):
        keep=np.arange(4)!=i
        hh=np.sum(hp[keep]*weights[keep])/np.sum(weights[keep])
        loo.append(dict(omitted=i,gain=float(abs(hh)),ratio_B=float(abs(hh/hb)),phase_deg=float(np.angle(hh,deg=True))))
    scatter=phase['fourier']['rate_rad_s']['relative_period_scatter']
    comparison=dict(measured_ratio_B=v.pack(h/hb),measured_ratio_N1=v.pack(h/v.h(n1,'rate_rad_s')),
        frozen_candidate=next(c for c in v.read(frozen_path)['candidates'] if c['name']=='dynamic_K100_fixed_W'),
        predicted_from_mean_B=v.pack(pred*180/np.pi),measured_over_prediction=v.pack(np_q/pred),
        complex_relative_prediction_error=float(abs(np_q/pred-1)),
        period_gain_span=v.span(abs(hp)),period_ratio_B_span=v.span(abs(hp/hb)),leave_one_out=loo,
        magnitude_average_ratio_B=float(np.average(abs(hp),weights=weights)/abs(hb)),
        magnitude_rms_ratio_B=float(np.sqrt(np.average(abs(hp)**2,weights=weights))/abs(hb)),
        all_periods_retained=True)
    comparisons={}
    for label,record in old['records'].items():
        comparisons[label]={group:{k:analysis['grouped'][group][k]/value for k,value in record['grouped'][group].items() if k!='mean_rpm'}
            for group in ['tone_steady','background']}
    ti=d['ident_tick']*.002;active=valid&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
    events=[]
    for label,start in m.WINDOWS:
        sel=active&(ti>=start)&(ti<start+20);ix=np.flatnonzero(sel)
        k=ix[np.argmax(abs(d['torque_cmd_nm'][sel]))]
        events.append(dict(window=label,time_s=float(ti[k]),base_nm=float(d['base_nm'][k]),
            injected_nm=float(d['applied_nm'][k]),total_nm=float(d['torque_cmd_nm'][k]),
            raw_rate_deg_s=float(d['rate_rad_s'][k]*180/np.pi),wheel_rpm=float(d['wheel_rpm'][k])))
    noise_scenario=[dict(injection_peak_nm=amplitude,
        expected_relative_scatter_if_background_unchanged=scatter*.006/amplitude,
        expected_repeat_consistency=1/(1+(scatter*.006/amplitude)**2),
        predicted_q_tone_peak_deg_s=float(abs(h)*amplitude),
        predicted_command_tone_peak_nm=float(abs(v.h(phase,'torque_cmd_nm'))*amplitude),
        predicted_wheel_tone_peak_rpm=float(abs(v.h(phase,'wheel_rpm'))*amplitude)) for amplitude in [.006,.012,.018]]
    result=dict(operator_confirmation='User confirmed shadow -> on baseline -> p17; no contact and no mechanical/motor/IMU changes.',
        source_sha256=hashes,phase_summary=phase['fourier']['rate_rad_s'],dynamic_audit=phase['dynamic'],
        quality=quality,end=end,window_analysis=analysis,reference_records=old['records'],
        comparison=comparison,window_ratios=comparisons,largest_command_by_window=events,
        additive_background_amplitude_scenario=noise_scenario,
        notes=['Four periods retained; no outlier deletion. Leave-one-out and magnitude summaries are sensitivity checks, not confidence intervals.',
            'Baseline and injected response are different outcomes; weak baseline improvement is not overwritten by a smaller coherent average.',
            'The amplitude scenario assumes linear response and unchanged additive background. It is not a guarantee or a hardware test.',
            'Do not shrink the frozen physical-model pool using the noisy mean of this run.'],
        sources_unchanged=all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items()))
    assert result['sources_unchanged']
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(13,8.5),layout='constrained')
    x=np.arange(4)
    for r,rec,label in [(reference,old['records']['R85_V35_p17'],'B static K104'),
                        (n1,old['records']['N1_R85_V30_p17'],'N1 static V30'),
                        (phase,analysis,'K100 dynamic')]:
        pp=v.h(r,'rate_rad_s',True)
        axes[0,0].plot(x,abs(pp),'.-',label=label)
        angles=np.angle(pp,deg=True);angles=np.where(angles>0,angles-360,angles)
        axes[0,1].plot(x,angles,'.-',label=label)
        axes[1,0].plot(np.arange(7),[w['low_q'] for w in rec['windows']],'.-',label=label)
        axes[1,1].plot(np.arange(7),[w['iq_rms_A'] for w in rec['windows']],'.-',label=label)
    axes[0,0].axhspan(.694857726251954*abs(hb),.7083713267070729*abs(hb),color='gray',alpha=.2,label='Frozen dynamic prediction')
    titles=['0.55 Hz gain: all four periods','Response phase, unwrapped near -180 deg','Total 0.15-3 Hz motion','Measured current']
    units=['(deg/s)/Nm','deg','Gyro RMS (deg/s)','Iq RMS (A)']
    for i,ax in enumerate(axes.flat):
        ax.set(title=titles[i],ylabel=units[i]);ax.grid(alpha=.25);ax.legend(fontsize=8)
    for ax in axes[0]:ax.set_xticks(x,['A1','A2','B1','B2'])
    for ax in axes[1]:ax.set_xticks(np.arange(7),[w[0] for w in m.WINDOWS])
    fig.suptitle('First dynamic p17: coherent mean is smaller, individual periods vary strongly')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(comparison=comparison,grouped=analysis['grouped'],ratios=comparisons,
        windows=[{k:x for k,x in r.items() if k!='q_spectrum_peak_deg_s'} for r in analysis['windows']],
        amplitude_scenario=noise_scenario),indent=2))


if __name__=='__main__':main()
