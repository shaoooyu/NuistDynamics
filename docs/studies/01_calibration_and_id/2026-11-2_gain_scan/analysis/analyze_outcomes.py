"""Audit completed and aborted gain trials; retain all observed failure data.

Full-period response is only reported for complete predetermined periods.
Time after DONE/ABORT uses capture ticks because ident_tick freezes at exit.
"""
from pathlib import Path
import importlib.util
import io,json,re,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
RAW=OUT.parent/'raw'
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
spec=importlib.util.spec_from_file_location('audit',ROOT/'tools/analyze_identification.py')
audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
spec=importlib.util.spec_from_file_location('models',ROOT/'experiments/2026-11-1_multisine/analysis/qualify_models.py')
models=importlib.util.module_from_spec(spec);spec.loader.exec_module(models)
completed={r['name']:r for r in json.loads((OUT/'completed/summary.json').read_text())['records']}
ORDER=['gain_A0_p11','gain_S1_p11','gain_S3_p11','gain_S2_p11']
EXPECTED=[(9,11.56),(10,10.404),(11,10.909),(11,9.458)]
KEYS=list(audit.CHANNELS)
SCALES=np.array([audit.CHANNELS[k][0] for k in KEYS])
records=[];raws={}

def summarize(d,t,valid,lo,hi):
    mask=valid&(t>=lo)&(t<hi)
    if mask.sum()<10:return None
    return dict(start_s=float(lo),end_s=float(hi),samples=int(mask.sum()),
        metrics={k:audit.stats(d[k][mask]*scale) for k,scale in zip(KEYS,SCALES)},
        max_base_nm=float(np.max(abs(d['base_nm'][mask]))),
        vbus_mean_v=float(d['vbus_mv'][mask].mean()*.001),
        high_band=audit.high_band(d,mask))

for name,(rate,roll) in zip(ORDER,EXPECTED):
    path=RAW/(name+'.csv');lines=path.read_text(encoding='utf-8-sig').splitlines()
    header=next(x for x in lines if x.startswith('tick,')).split(',')
    rows=[x for x in lines if x and x[0].isdigit()]
    arr=np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',');d=dict(zip(header,arr.T))
    sink=io.BytesIO();decoder=CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as h:
        while block:=h.read(65536):decoder.feed(block)
    assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]==rows
    quality=decoder.quality();saved=json.loads(path.with_suffix('.quality.json').read_text())
    assert quality['normal_end'] and quality['metadata_complete']
    assert quality['received_samples']==saved['received_samples']
    tuning={k:float(v) for k,v in re.findall(r'(\w+)=([^ ]+)',next(x for x in lines if x.startswith('# tuning ')))}
    assert abs(tuning['rate_kp']-rate)<1e-6 and abs(tuning['roll_kp']-roll)<1e-5
    assert abs(tuning['speed_kp']-5e-5)<1e-9
    assert all(tuning[f'{loop}_{term}']==0 for loop in ['speed','roll','rate'] for term in ['ki','kd'])
    schedule=audit.multisine_schedule(lines,11)
    start=np.flatnonzero(d['run_id']>0)[0];t=(d['tick']-d['tick'][start])*.002
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
    active=valid&np.isin(d['ident_phase'],[2,3,4])
    assert np.allclose(t[active],d['ident_tick'][active]*.002,atol=1e-8)
    terminal=np.flatnonzero(np.isin(d['ident_phase'],[5,6]))[0]
    ended=float(t[terminal]);aborted=bool(d['ident_phase'][terminal]==6)
    eventkeys=['tick','ms','ident_tick','mode','ident_phase','ident_reason','faults','flags',
        'roll_rad','rate_rad_s','wheel_rpm','base_nm','requested_nm','applied_nm',
        'torque_cmd_nm','iq_cmd_ma','iq_ma','vbus_mv','foc_status','imu_age_cycles','motor_age_ms']
    event={k:float(d[k][terminal]) for k in eventkeys}
    if aborted:
        assert event['ident_reason']==9 and abs(event['base_nm'])>=.8
        assert event['mode']==2 and event['faults']==0 and event['applied_nm']==0
    changes=np.r_[True,np.any(np.diff(arr[:,[header.index(k) for k in ['mode','ident_phase','ident_reason','faults']]],axis=0)!=0,axis=1)]
    intervals=[]
    for lo,hi in [(0,10),(10,30)]+[(x,min(x+20,ended)) for x in [30,50,70,90,110] if x<ended]+([(132,152)] if not aborted else []):
        row=summarize(d,t,valid,lo,hi)
        if row:intervals.append(row)
    periods=[]
    y=np.column_stack([d[k] for k in KEYS])*SCALES
    for lo in [30,50,70,90,110]:
        if lo+20>ended+1e-8:continue
        mask=valid&(d['ident_phase']==3)&(t>=lo)&(t<lo+20)
        assert mask.sum()>=9900
        c=audit.fourier_fit(t[mask],y[mask])
        low=np.sqrt(np.sum(abs(c[3:60])**2,axis=0)/2)
        tones=c[np.array([11,14,60])-1]
        low_power=low[2]**2;tone_power=float(np.sum(abs(tones[:,2])**2)/2)
        periods.append(dict(start_s=lo,samples=int(mask.sum()),
            low_rms=dict(zip(KEYS,map(float,low))),
            rate_other_low_rms=float(np.sqrt(max(0,low_power-tone_power))),
            tone_rate_peak_deg_s=abs(tones[:,2]).tolist(),
            tone_rate_h_real=(tones[:,2]/tones[:,0]).real.tolist(),
            tone_rate_h_imag=(tones[:,2]/tones[:,0]).imag.tolist(),
            high_band=audit.high_band(d,mask),
            mean_roll_deg=float(d['roll_rad'][mask].mean()*180/np.pi),mean_rpm=float(d['wheel_rpm'][mask].mean())))
    rolling=[]
    for lo in np.arange(0,ended,5):
        row=summarize(d,t,valid,float(lo),min(lo+5,ended))
        if row:rolling.append(row)
    prepared=valid&(t<0)
    row=dict(name=name,tuning=tuning,bin_csv_numeric_equal=True,quality=quality,
        sample_loss_fraction=float(quality['unavailable_transmitted']/(quality['received_samples']+quality['unavailable_transmitted'])),
        state='ABORTED' if aborted else 'DONE',exit_time_s=ended,terminal_event=event,
        time_recorded_after_exit_s=float(t[-1]-ended),
        balanced_pre_enter_s=float(prepared.sum()*.002),
        transitions=[dict(elapsed_s=float(t[i]),mode=int(d['mode'][i]),phase=int(d['ident_phase'][i]),reason=int(d['ident_reason'][i]),faults=int(d['faults'][i])) for i in np.flatnonzero(changes)],
        intervals=intervals,complete_periods=periods,rolling_5s=rolling,
        last_5s_before_exit=summarize(d,t,valid,ended-5,ended),
        after_exit=summarize(d,t,valid,ended,t[-1]+.002),
        max_motor_age_ms=float(d['motor_age_ms'][active].max()),max_imu_age_ms=float(d['imu_age_cycles'][active].max()/170000),
        control_sum_error_nm=float(np.max(abs(d['torque_cmd_nm'][active]-d['base_nm'][active]-d['applied_nm'][active]))))
    ids=np.flatnonzero(active);gap=np.diff(d['tick'][ids]);dt=np.diff(d['ms'][ids])
    row['consecutive_sample_dt_ms_range']=[float(dt[gap==1].min()),float(dt[gap==1].max())]
    records.append(row);raws[name]=(d,t,valid,terminal)
    # Full time traces include the actual post-abort sample times, not frozen ident_tick.
    fig,axes=plt.subplots(5,1,figsize=(12,11),sharex=True,layout='constrained')
    show=valid&(t>=0)
    for ax,key,scale,label in zip(axes,['rate_rad_s','base_nm','iq_ma','wheel_rpm','applied_nm'],
            [180/np.pi,1,.001,1,1],['Rate (deg/s)','Base command (Nm)','Iq feedback (A)','Wheel (rpm)','Injection (Nm)']):
        ax.plot(t[show],d[key][show]*scale,lw=.45);ax.set_ylabel(label);ax.grid(alpha=.2)
        ax.axvline(ended,color='red',ls='--',lw=.8)
    axes[1].axhline(.8,color='gray',ls=':');axes[1].axhline(-.8,color='gray',ls=':')
    axes[0].set_title(name+' | '+row['state']+f' at {ended:.3f} s')
    axes[-1].set_xlabel('Actual capture time relative to Enter (s)')
    fig.savefig(OUT/(name+'_outcome.png'),dpi=135);plt.close(fig)
    if aborted:
        show=valid&(t>=ended-.25)&(t<=ended+.15)
        fig,axes=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
        for ax,key,scale,label in zip(axes,['rate_rad_s','base_nm','iq_ma'],[180/np.pi,1,.001],['Rate (deg/s)','Base command (Nm)','Iq feedback (A)']):
            ax.plot(t[show]-ended,d[key][show]*scale,'.-',ms=2,lw=.8);ax.set_ylabel(label);ax.axvline(0,color='red');ax.grid(alpha=.2)
        axes[1].axhline(.8,color='gray',ls=':');axes[1].axhline(-.8,color='gray',ls=':')
        axes[0].set_title(name+' | identification abort; balance remains active')
        axes[-1].set_xlabel('Time relative to abort (s)')
        fig.savefig(OUT/(name+'_exit_zoom.png'),dpi=145);plt.close(fig)

comparisons=[]
for row in records:
    common=row['complete_periods'][0];base=records[0]['complete_periods'][0]
    comparisons.append(dict(name=row['name'],window_s=[30,50],
        low_rate_rms=common['low_rms']['rate_rad_s'],
        low_rate_rms_ratio=common['low_rms']['rate_rad_s']/base['low_rms']['rate_rad_s'],
        hf_rate_rms=common['high_band']['rate_rms_20_200_deg_s'],
        hf_iq_rms=common['high_band']['iq_rms_20_200_A'],
        tone_rate_peak_deg_s=common['tone_rate_peak_deg_s'],
        mean_rpm=common['mean_rpm'],mean_roll_deg=common['mean_roll_deg']))
full=[]
base_record=completed['gain_A0_p11']
for row in records[:2]:
    rec=completed[row['name']];pr=row['complete_periods'];tu=row['tuning']
    rate_low=float(np.sqrt(np.mean([p['low_rms']['rate_rad_s']**2 for p in pr])))
    d,t,valid,_=raws[row['name']];mask=valid&(t>=30)&(t<130)
    prediction=models.retune(base_record,tu['rate_kp'],tu['roll_kp'],tu['speed_kp'])
    observed=np.array([p['gain_abs']/b['gain_abs'] for p,b in zip(rec['fourier']['rate_rad_s'],base_record['fourier']['rate_rad_s'])])
    full.append(dict(name=row['name'],window_s=[30,130],low_rate_rms=rate_low,
        rate_other_low_rms=float(np.sqrt(np.mean([p['rate_other_low_rms']**2 for p in pr]))),
        high_band=audit.high_band(d,mask),
        mean_rpm=float(d['wheel_rpm'][mask].mean()),mean_roll_deg=float(d['roll_rad'][mask].mean()*180/np.pi),
        tone_rate_peak_deg_s=[p['coherent_output_peak'] for p in rec['fourier']['rate_rad_s']],
        measured_gain_ratio_to_A=observed.tolist(),retuned_from_current_A_predicted_ratio=prediction.tolist()))

result=dict(user_context='User confirmed actual order A -> S1 -> S3 -> S2; other external factors basically the same. No further individual claims about reflash or touch inferred.',
    method='All raw BIN numeric rows reproduced and matched to CSV. Fixed 30-50 s shared window; complete 20 s periods only for Fourier fits; all failure intervals preserved. No interpolation.',
    records=records,common_window_comparison=comparisons,completed_full_window=full,
    conclusions=['S2 and S3 aborted for base command >=0.8 Nm; not motor 1.6 Nm saturation or capture failure.',
        'The identification exit cancels injection, not balance control.',
        'Reject S2/S3 for current use; S1 completion alone is not an acceptance test.',
        'Low-frequency model screening did not constrain observed high-frequency dynamics; do not increase R or weaken protection based on that screen.'])
(OUT/'outcomes.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True,layout='constrained')
for row in records:
    b=[v for v in row['rolling_5s'] if v['high_band']]
    tt=[(v['start_s']+v['end_s'])/2 for v in b]
    for ax,key in zip(axes,['rate_rms_20_200_deg_s','torque_rms_20_200_nm','iq_rms_20_200_A']):
        ax.plot(tt,[v['high_band'][key] for v in b],'.-',label=row['name'].replace('gain_','').replace('_p11',''))
for ax,label in zip(axes,['20-200 Hz rate RMS (deg/s)','20-200 Hz command RMS (Nm)','20-200 Hz Iq RMS (A)']):
    ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend()
axes[-1].set_xlabel('Time from Enter (s)');axes[0].set_title('Observed high-frequency growth; root-cause diagnosis deferred')
fig.savefig(OUT/'high_frequency_growth.png',dpi=150);plt.close(fig)
print('Shared period',json.dumps(comparisons,indent=2))
print('Completed full window',json.dumps(full,indent=2))
for row in records:
    print(row['name'],row['state'],row['exit_time_s'],'last5',row['last_5s_before_exit']['high_band'])
