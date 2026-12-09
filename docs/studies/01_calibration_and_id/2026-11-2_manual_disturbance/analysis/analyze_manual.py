"""Manual pushes: descriptive event recovery, command limits, and contiguous PSD.
Unknown force/release timing precludes impulse normalization or unconditional pole identification.
"""
from pathlib import Path
import io,json,re,sys,importlib.util,argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];RAW=OUT.parent/'raw'
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--raw-dir',type=Path,default=RAW)
parser.add_argument('--output',type=Path,default=OUT)
args=parser.parse_args();RAW=args.raw_dir.resolve();OUT=args.output.resolve();OUT.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
spec=importlib.util.spec_from_file_location('audit',ROOT/'tools/analyze_identification.py')
audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)

def stat(x):
    return dict(mean=float(x.mean()),rms=float(np.sqrt(np.mean(x*x))),min=float(x.min()),max=float(x.max()),peak_abs=float(max(abs(x))))

records=[]
for path in sorted(RAW.glob('*.csv')):
    lines=path.read_text(encoding='utf-8-sig').splitlines();header=next(x for x in lines if x.startswith('tick,')).split(',')
    rows=[x for x in lines if x and x[0].isdigit()]
    a=np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',');d=dict(zip(header,a.T))
    sink=io.BytesIO();dec=CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as h:
        while block:=h.read(65536):dec.feed(block)
    assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]==rows
    quality=dec.quality();assert quality['normal_end'] and quality['metadata_complete']
    tuning={k:float(v) for k,v in re.findall(r'(\w+)=([^ ]+)',next(x for x in lines if x.startswith('# tuning ')))}
    stream={k:v for k,v in re.findall(r'(\w+)=([^ ]+)',next(x for x in lines if x.startswith('# debug_stream_v1 ')))}
    assert stream['divider']=='1' and stream['control_period_ms']=='2'
    assert all(tuning[f'{loop}_{term}']==0 for loop in ['speed','roll','rate'] for term in ['ki','kd'])
    t=(d['ms']-d['ms'][0])*.001
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
    assert valid.all()
    theta=d['roll_rad']*180/np.pi;q=d['rate_rad_s']*180/np.pi
    # 100 ms actual-time bin means for low-frequency descriptive event envelopes.
    # No missing samples are filled. No spectrum is computed from these bins.
    ids=np.floor(t/.1+1e-6).astype(int);counts=np.bincount(ids)
    assert np.all(counts>0)
    bt=np.bincount(ids,weights=t)/counts
    angle=np.bincount(ids,weights=theta)/counts
    rate=np.bincount(ids,weights=q)/counts
    candidates=[]
    for i in range(10,len(bt)-1):
        b=float(np.median(angle[i-10:i-2]))
        onset_jump=float(np.max(abs(np.diff(rate[i-3:i+2]))))
        if abs(rate[i])>.8 and abs(angle[i]-b)>.08 and onset_jump>.5 and (not candidates or bt[i]-bt[candidates[-1]]>3.2):
            candidates.append(i)
    events=[]
    for j,i in enumerate(candidates):
        start=float(bt[i]);end=min(float(bt[candidates[j+1]]) if j+1<len(candidates) else float(t[-1]),start+7)
        b=float(np.median(angle[i-10:i-2]))
        peaks=(bt>=start-.2)&(bt<min(start+2,end))
        peakid=np.flatnonzero(peaks)[np.argmax(abs(angle[peaks]-b))]
        peak=float(abs(angle[peakid]-b))
        # A fixed observed recovery band, not settling from known input release.
        search=np.flatnonzero((bt>=bt[peakid])&(bt<end))
        settle=None
        for z in search:
            if z+10>len(bt) or bt[z+9]>=end:break
            if np.all(abs(angle[z:z+10]-b)<=.05) and np.all(abs(rate[z:z+10])<=.3):
                settle=float(bt[z]-start);break
        mask=(t>=start-.2)&(t<end)
        events.append(dict(candidate_time_s=start,window_end_s=end,pre_angle_deg=b,
            max_binned_angle_change_deg=peak,main_peak_time_s=float(bt[peakid]),
            first_1s_in_fixed_band_after_candidate_s=settle,
            rate_peak_deg_s=float(max(abs(q[mask]))),wheel_peak_rpm=float(max(abs(d['wheel_rpm'][mask]))),
            command_peak_nm=float(max(abs(d['torque_cmd_nm'][mask]))),
            manual_contact_confirmed_individually=False))
    omega=d['wheel_rpm']*np.pi/30+d['rate_rad_s'];r=tuning['rate_kp'];k=r*tuning['roll_kp'];w=k*tuning['speed_kp']
    unclipped=k*(d['roll_rad']-tuning['upright_rad'])+r*d['rate_rad_s']+w*omega
    limit=tuning['rate_limit_nm']
    error=abs(np.clip(unclipped,-limit,limit)-d['torque_cmd_nm'])
    # Use recorded rate_ref to check the actual inner-loop output. The expanded
    # formula also uses wheel feedback, whose snapshot need not be simultaneous.
    inner_error=abs(np.clip(r*(d['rate_rad_s']-d['rate_ref_rad_s']),-limit,limit)-d['torque_cmd_nm'])
    sat=abs(d['torque_cmd_nm'])>=limit-1e-6
    feedback=dict(structure='raw',direct_identity_max_error_nm=float(inner_error.max()))
    if inner_error.max()>=2e-6:
        # Schema 1 has no filter metadata. Infer only when the actual unsaturated
        # inner-loop feedback obeys the known recurrence at every eligible pair.
        effective=d['torque_cmd_nm']/r+d['rate_ref_rad_s']
        pairs=(np.diff(d['tick'])==1)&(~sat[1:])&(~sat[:-1])
        residual=(effective[1:]-.04789820313*(d['rate_rad_s'][1:]+d['rate_rad_s'][:-1])
                  -.90420359374*effective[:-1])[pairs]
        assert len(residual)>1000 and np.max(abs(residual))<1e-6,'Unexplained controller structure'
        feedback=dict(structure='inferred_active_lp8',direct_identity_max_error_nm=float(inner_error.max()),
            consecutive_unsaturated_pairs=int(pairs.sum()),recurrence_max_error_rad_s=float(max(abs(residual))),
            recurrence_rms_error_rad_s=float(np.sqrt(np.mean(residual**2))),metadata_explicit=False)
    near=abs(d['torque_cmd_nm'])>=.9*limit
    intervals=[]
    duration=float(t[-1])
    for lo,hi in [(0,5),(5,75),(75,duration),(duration-5,duration)]:
        mask=(t>=lo)&(t<hi)
        intervals.append(dict(start_s=lo,end_s=hi,roll_deg=stat(theta[mask]),rate_deg_s=stat(q[mask]),
            wheel_rpm=stat(d['wheel_rpm'][mask]),command_nm=stat(d['torque_cmd_nm'][mask]),iq_A=stat(d['iq_ma'][mask]*.001),
            high_band=audit.high_band(d,mask)))
    rolling=[]
    for lo in np.arange(0,duration-1,2):
        mask=(t>=lo)&(t<lo+2)
        rolling.append(dict(start_s=float(lo),high_band=audit.high_band(d,mask)))
    known=[('A',9,11.56,.00005),('S1',10,10.404,.00005),('S2',11,9.458,.00005),('S3',11,10.909,.00005),
           ('V1',9,11.56,.000045),('V2',9,11.56,.00004),('V3',10,10.404,.000045),('S1_speed40',10,10.404,.00004)]
    matching=[label for label,rr,pp,ss in known if abs(r-rr)<1e-6 and abs(tuning['roll_kp']-pp)<1e-5 and abs(tuning['speed_kp']-ss)<1e-9]
    assert len(matching)==1,'Unknown recorded gains; do not infer label from rateP alone'
    rec=dict(name=path.stem,group=matching[0],tuning=tuning,quality=quality,
        bin_csv_equal=True,duration_s=float(t[-1]),all_samples_balance_no_fault=bool(valid.all()),
        sample_loss_fraction=float(quality['unavailable_transmitted']/(len(t)+quality['unavailable_transmitted'])),
        intervals=intervals,events=events,rolling_2s=rolling,feedback_audit=feedback,
        command_clamped_samples=int(sat.sum()),command_clamped_observed_ms=int(sat.sum()*2),
        command_clamped_times_s=t[sat].tolist(),command_near_90pct_samples=int(near.sum()),
        command_identity_max_error_nm=float(error.max()),
        recorded_rate_ref_identity_max_error_nm=float(inner_error.max()),
        raw_maxima=dict(roll_deg=float(max(abs(theta))),rate_deg_s=float(max(abs(q))),wheel_rpm=float(max(abs(d['wheel_rpm']))),
            command_nm=float(max(abs(d['torque_cmd_nm']))),iq_A=float(max(abs(d['iq_ma']))*.001)),
        record_end_5s_high_band=intervals[-1]['high_band'])
    records.append(rec)
    fig,axes=plt.subplots(5,1,figsize=(13,12),sharex=True,layout='constrained')
    axes[0].plot(t,theta,lw=.4,alpha=.5,label='Reported roll');axes[0].plot(bt,angle,lw=1,label='100 ms bin mean')
    for n,e in enumerate(events):axes[0].annotate(str(n+1),(e['candidate_time_s'],e['pre_angle_deg']),xytext=(0,22),textcoords='offset points',fontsize=8)
    axes[0].set_ylabel('Reported angle (deg)');axes[0].legend()
    axes[1].plot(t,q,lw=.4);axes[1].set_ylabel('Gyro rate (deg/s)')
    axes[2].plot(t,d['wheel_rpm'],lw=.6);axes[2].set_ylabel('Wheel (rpm)')
    axes[3].plot(t,d['torque_cmd_nm'],lw=.4);axes[3].set_ylabel('Command (Nm)')
    for val in [-1.6,1.6]:axes[3].axhline(val,color='red',ls=':')
    use=[v for v in rolling if v['high_band']]
    axes[4].plot([v['start_s']+1 for v in use],[v['high_band']['rate_rms_20_200_deg_s'] for v in use],'.-')
    axes[4].set_ylabel('20-200 Hz rate RMS\n(deg/s)');axes[4].set_xlabel('Time from recording start (s)')
    axes[0].set_title(path.stem+' / '+rec['group']+' | numbered marks are inferred events, not force measurements')
    for ax in axes:ax.grid(alpha=.2)
    fig.savefig(OUT/(path.stem+'_events.png'),dpi=145);plt.close(fig)
    # Local high-frequency zoom at a fixed final-time window, independent of maxima.
    mask=(t>=87)&(t<87.3)
    fig,axes=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
    for ax,key,scale,label in zip(axes,['rate_rad_s','torque_cmd_nm','iq_ma'],[180/np.pi,1,.001],['Rate (deg/s)','Command (Nm)','Iq feedback (A)']):
        ax.plot(t[mask],d[key][mask]*scale,'.-',ms=2,lw=.7);ax.set_ylabel(label);ax.grid(alpha=.2)
    axes[0].set_title(path.stem+' | fixed late-record window');axes[-1].set_xlabel('Time from recording start (s)')
    fig.savefig(OUT/(path.stem+'_late_zoom.png'),dpi=145);plt.close(fig)
result=dict(user_context='Short pushes on bicycle body, repeated after visually appearing recovered. Large initial angle movements may be used as disturbance candidates. Exact force and release times unknown.',
    method='Actual-time 100 ms means for descriptive envelopes; 20-200 Hz PSD only on contiguous 500 Hz samples; no gap interpolation. Event detector v2: |100ms rate|>0.8 deg/s, angle change>0.08 deg from preceding local median, local bin-to-bin rate jump>0.5 deg/s, 3.2s refractory. Jump rule added after A revealed two smooth ringdown lobes misclassified as pushes, reapplied to all files. Fixed recovery band: angle within 0.05deg of pre-event median and binned rate within 0.3deg/s for 1s, limited by next candidate or 7s. These are not calibrated settling times.',
    records=records)
(OUT/'manual_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
for rec in records:
    print(rec['name'],rec['group'],'maxima',rec['raw_maxima'],'sat',rec['command_clamped_samples'])
    print('events',[(round(v['candidate_time_s'],2),round(v['max_binned_angle_change_deg'],3),v['first_1s_in_fixed_band_after_candidate_s']) for v in rec['events']])
    for v in rec['intervals']:print('interval',v['start_s'],v['end_s'],v['high_band'])
