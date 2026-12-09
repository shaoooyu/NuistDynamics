"""STOP fixed-body gyro audit and temporally held-out constant-bias check.

The user confirmed ground vibration near 50--60 s; exclude 45--65 s.
Block ranges are sensitivity descriptions, not independent-sample confidence intervals.
"""
from pathlib import Path
import sys,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi

def main():
    p=next(OUT.parent.glob('*221038*_gyro_STOP_fixed_180s_*.csv'))
    cache=OUT/'stop_fixed_arrays.npz';ap=OUT/'stop_fixed_audit.json'
    if '--reaudit' in sys.argv or not cache.exists():
        from analyze_phase_blocks import load_audited
        _,d,quality,end=load_audited(p)
        np.savez_compressed(cache,**d)
        ap.write_text(json.dumps(dict(quality=quality,end=end,hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest()
            for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']}),indent=2),encoding='utf8')
    audit=json.loads(ap.read_text());d=np.load(cache)
    for ext,h in audit['hashes'].items():assert hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest()==h
    side=json.loads(p.with_suffix('.quality.json').read_text())
    for k,v in audit['quality'].items():assert side[k]==v
    t=(d['ms']-d['ms'][0])*.001;q=d['rate_rad_s']*DEG;raw=d['roll_rad']*DEG
    assert np.all(d['mode']==0) and np.all(d['faults']==0)
    assert np.all(d['torque_cmd_nm']==0) and np.all((d['flags'].astype(int)&16)==0)
    assert np.all((d['flags'].astype(int)&5)==5)
    def window(lo,hi):
        m=(t>=lo)&(t<hi);ix=np.flatnonzero(m);a,z=ix[0],ix[-1];duration=t[z]-t[a]
        integral=np.trapezoid(q[ix],t[ix])
        return dict(time_s=[float(t[a]),float(t[z])],duration_s=float(duration),samples=len(ix),
            gyro_time_mean_deg_s=float(integral/duration),gyro_sample_mean_deg_s=float(np.mean(q[ix])),
            gyro_std_deg_s=float(np.std(q[ix])),gyro_integral_deg=float(integral),
            angle_min_max_deg=[float(min(raw[ix])),float(max(raw[ix]))],angle_net_deg=float(raw[z]-raw[a]),
            angle_changes=int(np.sum(np.diff(raw[ix])!=0)),missing_ticks=int(d['tick'][z]-d['tick'][a]-len(ix)+1))
    full=window(0,181);clean=[window(0,45),window(65,181)]
    weighted=sum(w['gyro_integral_deg'] for w in clean)/sum(w['duration_s'] for w in clean)
    changed=np.flatnonzero(np.diff(raw)!=0)+1
    blocks={}
    for size in [5,10,20,30]:
        rows=[]
        for lo,hi in [(0,45),(65,180)]:
            for start in np.arange(lo,hi-size+1e-8,size):rows.append(window(float(start),float(start+size)))
        values=[r['gyro_time_mean_deg_s'] for r in rows]
        blocks[str(size)]=dict(count=len(rows),mean_min_median_max_deg_s=np.quantile(values,[0,.5,1]).tolist(),rows=rows)
    validation=[]
    for train in [(0,30),(0,40),(0,45)]:
        fit=window(*train);test=clean[1];bias=fit['gyro_time_mean_deg_s']
        after=test['gyro_integral_deg']-bias*test['duration_s']
        validation.append(dict(train_s=list(train),test_s=test['time_s'],bias_deg_s=bias,
            uncorrected_test_integral_deg=test['gyro_integral_deg'],corrected_test_integral_deg=after,
            absolute_integral_ratio=abs(after/test['gyro_integral_deg'])))
    dt=np.diff(t);integral=np.r_[0,np.cumsum((q[1:]+q[:-1])*.5*dt)]
    trainbias=validation[0]['bias_deg_s'];a=np.searchsorted(t,65)
    residual=integral-integral[a]-trainbias*(t-t[a])
    seqdiff=np.diff(d['imu_seq']);missing=np.diff(d['tick'])-1
    result=dict(file=p.name,audit=audit,user_context='Fixed chassis, STOP throughout. User confirms a brief ground vibration around 50--60 s. Physical support method not separately resolved; recorded attitude is about 9.34 deg.',
        duration_s=float(t[-1]),mode_values=np.unique(d['mode']).tolist(),fault_values=np.unique(d['faults']).tolist(),
        wheel_min_max_rpm=[float(min(d['wheel_rpm'])),float(max(d['wheel_rpm']))],
        max_command_nm=float(max(abs(d['torque_cmd_nm']))),motor_enabled_samples=int(np.sum((d['flags'].astype(int)&16)!=0)),
        observer_flag_values=np.unique(d['observer_flags']).tolist(),max_gap_ms=float(max(dt)*1000),
        same_imu_sequence_adjacent_pairs=int(np.sum(seqdiff==0)),imu_sequence_backwards_pairs=int(np.sum(seqdiff<0)),
        first_last_raw_change_s=[float(t[changed[0]]),float(t[changed[-1]])],full=full,
        clean_segments=clean,excluded_window_s=[45,65],excluded=window(45,65),
        clean_time_weighted_mean_deg_s=float(weighted),block_sensitivity=blocks,held_out_bias_validation=validation,
        equivalent_rpm_if_quasistatic_unsaturated=dict(full=float(-full['gyro_time_mean_deg_s']/(6*1.1e-6)),clean=float(-weighted/(6*1.1e-6))),
        interpretation='STOP mean is a finite-record offset estimate, not a proven transferable gyro bias. Held-out comparisons use the same later segment. Missing ticks bridged by trapezoidal integration. No body angle correction or firmware change applied.')
    (OUT/'stop_fixed_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    fig,axes=plt.subplots(4,1,figsize=(12,10),layout='constrained')
    axes[0].plot(t[::5],raw[::5]);axes[0].set_ylabel('CH040 angle (deg)')
    one=[window(s,s+1) for s in range(180)]
    axes[1].plot([s+.5 for s in range(180)],[w['gyro_time_mean_deg_s'] for w in one],lw=.7,label='1 s mean')
    for w in blocks['10']['rows']:
        axes[1].plot(w['time_s'],[w['gyro_time_mean_deg_s']]*2,color='tab:orange',lw=2)
    axes[1].plot([],[],color='tab:orange',lw=2,label='10 s mean, clean segments');axes[1].axhline(0,color='gray',lw=.5)
    axes[1].set_ylabel('Gyro mean (deg/s)');axes[1].legend()
    axes[2].plot(t,integral,label='Integrated raw gyro');axes[2].plot(t,raw-raw[0],label='CH040 angle change');axes[2].set_ylabel('Change (deg)');axes[2].legend()
    m=t>=65;axes[3].plot(t[m],(integral-integral[a])[m],label='No bias correction')
    axes[3].plot(t[m],residual[m],label='Subtract bias from first 30 s');axes[3].set_ylabel('Held-out integral (deg)');axes[3].legend()
    for ax in axes:
        ax.grid(alpha=.2);ax.set_xlabel('Time from first sample (s)')
    for ax in axes[:3]:ax.axvspan(45,65,color='gray',alpha=.15)
    axes[0].set_title('STOP, motor disabled: fixed-body record; gray = excluded ground vibration')
    fig.savefig(OUT/'stop_fixed_overview.png',dpi=150);plt.close(fig)
    print(json.dumps({k:result[k] for k in ['full','clean_segments','clean_time_weighted_mean_deg_s','held_out_bias_validation','equivalent_rpm_if_quasistatic_unsaturated']},indent=2))
    print('BLOCK RANGES', {k:v['mean_min_median_max_deg_s'] for k,v in blocks.items()})

if __name__=='__main__':main()
