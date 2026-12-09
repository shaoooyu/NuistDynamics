"""Profile 1 hardware analysis. New object: no causal P0/P1 load comparison."""
from pathlib import Path
import hashlib, json, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from analyze_lqr import audit
from config_contract import ConfigMetadata

FILES={
    'p1_baseline':OUT.parent/'20261130_213622_636063_FAST_P1_on_baseline_852376.csv',
    'p1_hold':OUT.parent/'20261130_215048_040548_FAST_P1_on_hold60_4e59f9.csv',
    'p0_baseline':ROOT/'experiments/2026-11-30_fast_balance/20261130_190219_661022_FAST_on_baseline_8fcac8.csv',
    'p0_hold':ROOT/'experiments/2026-11-30_fast_balance/20261130_190853_255873_FAST_on_hold20_11a6e0.csv',
}

def load(path):
    with path.open(encoding='utf-8-sig') as f:
        for line in f:
            if line.startswith('tick,'):
                cols=line.strip().split(','); break
        arr=np.loadtxt(f,delimiter=',',comments='#',ndmin=2)
    return dict(zip(cols,arr.T))

def config(path):
    c=ConfigMetadata()
    with path.open(encoding='utf8') as f:
        for line in f:
            if line.startswith('#'):c.feed(line.strip())
            if line.startswith('tick,'):break
    assert c.complete()
    return c.values

def time(d,origin=None):return (d['tick']-(d['tick'][0] if origin is None else origin))*.002
def rms(x):return float(np.sqrt(np.mean(x*x)))
def mask(d,lo,hi):return (time(d)>=lo)&(time(d)<hi)&(d['mode']==2)

def metric(d,lo,hi):
    m=mask(d,lo,hi);t=time(d)[m];w=d['wheel_rpm'][m]
    e=np.degrees(d['observer_estimate_rad'][m]-d['lqr_reference_rad'][m])
    raw_e=np.degrees(d['roll_rad'][m]-d['lqr_reference_rad'][m])
    # Temporal block slopes are sensitivity descriptions, not independent CI.
    slopes=[]
    for start in np.arange(lo,hi-4.999,5):
        bm=mask(d,start,start+5)
        slopes.append(float(np.polyfit(time(d)[bm],d['wheel_rpm'][bm],1)[0]))
    return dict(window_s=[lo,hi],samples=int(m.sum()),
        wheel_mean_rpm=float(w.mean()),wheel_abs_p95_rpm=float(np.percentile(abs(w),95)),
        wheel_peak_rpm=float(max(abs(w))),wheel_slope_rpm_s=float(np.polyfit(t,w,1)[0]),
        wheel_5s_slopes_rpm_s=slopes,
        control_error_rms_deg=rms(e),control_error_peak_deg=float(max(abs(e))),
        raw_roll_error_rms_deg=rms(raw_e),raw_roll_error_peak_deg=float(max(abs(raw_e))),
        reference_mean_deg=float(np.degrees(d['lqr_reference_rad'][m]).mean()),
        torque_rms_nm=rms(d['torque_cmd_nm'][m]),torque_peak_nm=float(max(abs(d['torque_cmd_nm'][m]))),
        raw_rate_peak_deg_s=float(max(abs(np.degrees(d['rate_rad_s'][m])))),
        filtered_rate_peak_deg_s=float(max(abs(np.degrees(d['rate_filtered_rad_s'][m])))),
        clip_samples=int(np.sum((d['lqr_flags'][m].astype(int)&8)!=0)),
        sample_missing_fraction=float(1-len(t)/(d['tick'][m][-1]-d['tick'][m][0]+1)))

def recovery(d,start,window=30,dwell=5):
    t=time(d)
    e=abs(np.degrees(d['observer_estimate_rad']-d['lqr_reference_rad']))
    criteria={'wheel100':abs(d['wheel_rpm'])<=100,'angle005':e<=.05,
              'rate_raw03':abs(np.degrees(d['rate_rad_s']))<=.3,
              'rate_filtered03':abs(np.degrees(d['rate_filtered_rad_s']))<=.3}
    criteria['joint_raw']=criteria['wheel100']&criteria['angle005']&criteria['rate_raw03']
    criteria['joint_filtered']=criteria['wheel100']&criteria['angle005']&criteria['rate_filtered03']
    out={}
    for name,ok in criteria.items():
        beginning=previous=None;value=None
        ids=np.flatnonzero((t>=start)&(t<start+window))
        for i in ids:
            if not ok[i] or d['mode'][i]!=2:beginning=None
            else:
                if beginning is None or (previous is not None and t[i]-previous>.05):beginning=t[i]
                if t[i]-beginning>=dwell:value=float(beginning-start);break
            previous=t[i]
        out[name]=dict(recovery_s=value,observed_bad_fraction=float(np.mean(~ok[ids])))
    return out

def spectrum(d,lo=30,hi=80):
    t=time(d);grid=np.arange(lo,hi,.002)
    y=np.interp(grid,t,d['torque_cmd_nm'])
    # Non-overlapping five-second Hann windows; interpolation disclosed.
    blocks=[]
    for start in range(0,len(y)-2499,2500):
        v=y[start:start+2500];w=np.hanning(len(v));fft=np.fft.rfft((v-v.mean())*w)
        power=abs(fft)**2*2/(len(v)*np.sum(w*w));power[0]/=2;power[-1]/=2
        f=np.fft.rfftfreq(len(v),.002)
        blocks.append([float(np.sqrt(power[f>=cut].sum())) for cut in (8,20)])
    a=np.asarray(blocks)
    return dict(window_s=[lo,hi],hf8_rms_nm=float(np.sqrt(np.mean(a[:,0]**2))),
        hf20_rms_nm=float(np.sqrt(np.mean(a[:,1]**2))),
        hf8_block_min_max_nm=[float(a[:,0].min()),float(a[:,0].max())],
        hf8_blocks_nm=a[:,0].tolist(),method='5s Hann blocks, 2ms interpolated grid; gaps bias HF estimates, no statistical CI')

def main():
    data={k:load(p) for k,p in FILES.items()}
    result={'files':{},'events':{},'plateaus':{},'event_estimation':'first |torque_cmd|>0.12Nm in manually isolated transition window; NOT contact timestamps',
        'object':'User confirmed new object vs P0 and same new object for both sides; mass/lever arm unknown.',
        'recovery_definition':'First start of 5s valid observed run within 30s; any threshold violation resets; gaps>50ms reset. Times estimated, missing values not certified.'}
    for name,p in FILES.items():
        d=data[name];q=json.loads(p.with_suffix('.quality.json').read_text())
        result['files'][name]=dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
            duration_s=float(time(d)[-1]),config=config(p),
            quality={k:q[k] for k in ('normal_end','metadata_complete','received_samples','mcu_dropped','crc_errors','sample_tick_gaps','max_sample_gap_ms')},
            faults=sorted(set(map(int,d['faults']))),
            full_balance_clips=int(np.sum((d['mode']==2)&((d['lqr_flags'].astype(int)&8)!=0))))
        if 'baseline' in name:
            result['files'][name]['steady']=metric(d,30,80)
            result['files'][name]['spectrum']=spectrum(d)
        if name.startswith('p1'):result['files'][name]['audit']=audit(p)
    a,b=result['files']['p1_baseline']['config'],result['files']['p1_hold']['config']
    result['p1_config_differences']={k:[a[k],b[k]] for k in a if a[k]!=b[k]}
    d=data['p1_hold'];t=time(d);p=FILES['p1_hold']
    aux={suffix:load(p.with_suffix('.'+suffix+'.csv')) for suffix in ('fast','equilibrium')}
    for name,(lo,hi) in {'load_L':(82,92),'release_L':(141,153),'load_R':(182,194),'release_R':(241,253)}.items():
        onset=float(t[np.flatnonzero(mask(d,lo,hi)&(abs(d['torque_cmd_nm'])>.12))[0]])
        r=metric(d,lo,hi);r['estimated_onset_s']=onset
        r['onset_threshold_sensitivity_s']=[float(t[np.flatnonzero(mask(d,lo,hi)&(abs(d['torque_cmd_nm'])>thr))[0]]) for thr in (.08,.12,.16)]
        r['recovery']=recovery(d,onset)
        f=aux['fast'];m=(time(f,d['tick'][0])>=lo)&(time(f,d['tick'][0])<hi)
        r['fast_peak_nm']=float(max(abs(f['applied_nm'][m])))
        r['fast_clip_samples']=int(np.sum((f['flags'][m].astype(int)&16)!=0))
        eq=aux['equilibrium'];m=(time(eq,d['tick'][0])>=lo)&(time(eq,d['tick'][0])<hi)
        r['reference_range_flag_samples']=int(np.sum((eq['flags'][m].astype(int)&512)!=0))
        result['events'][name]=r
    windows={'pre_first':(60,78),'hold_L_tail':(115,138),'between':(160,178),
             'hold_R_tail':(215,238),'post':(255,280)}
    for name,(lo,hi) in windows.items():result['plateaus'][name]=metric(d,lo,hi)
    result['reference_shifts_deg']={side:result['plateaus'][hold]['reference_mean_deg']-result['plateaus'][pre]['reference_mean_deg'] for side,hold,pre in [('L','hold_L_tail','pre_first'),('R','hold_R_tail','between')]}
    result['duration_between_estimated_onsets_s']={side:result['events']['release_'+side]['estimated_onset_s']-result['events']['load_'+side]['estimated_onset_s'] for side in ('L','R')}
    f=aux['fast'];lookup={int(v):i for i,v in enumerate(d['tick'])};res=[]
    for i,tick in enumerate(f['tick']):
        j=lookup.get(int(tick))
        if j is None or not int(f['flags'][i])&4:continue
        base=.9624025050933873*d['lqr_previous_nm'][j]+4.814332377644679*(d['observer_estimate_rad'][j]-d['lqr_reference_rad'][j])+1.1485699847787554*d['rate_filtered_rad_s'][j]+.00014253052374603898*1.5*d['lqr_wheel_rad_s'][j]
        res.append(abs((d['lqr_raw_nm'][j]-base)/(1-.9624025050933873)-f['applied_nm'][i]))
    result['same_tick_fast_check']=dict(samples=len(res),max_residual_nm=float(max(res)))
    assert not result['p1_config_differences']
    assert all(result['files'][k]['audit']['passed'] for k in ('p1_baseline','p1_hold'))
    assert max(res)<1e-5
    (OUT/'metrics.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
    fig,axes=plt.subplots(4,1,figsize=(12,10),sharex=True,layout='constrained')
    m=mask(d,20,float(t[-1]));ids=np.flatnonzero(m)[::10]
    axes[0].plot(t[ids],d['wheel_rpm'][ids]);axes[0].set_ylabel('Wheel (rpm)')
    axes[1].plot(t[ids],np.degrees(d['observer_estimate_rad'][ids]),label='Observer angle')
    axes[1].plot(t[ids],np.degrees(d['lqr_reference_rad'][ids]),label='Reference');axes[1].legend();axes[1].set_ylabel('Angle (deg)')
    axes[2].plot(t[ids],d['torque_cmd_nm'][ids],label='Command')
    axes[2].plot(time(f,d['tick'][0]),f['applied_nm'],label='Fast target');axes[2].legend();axes[2].set_ylabel('Torque (Nm)')
    axes[3].plot(t[ids],np.degrees(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids]));axes[3].set_ylabel('Control error (deg)');axes[3].set_xlabel('Seconds from capture first tick')
    for ax in axes:
        for name,e in result['events'].items():ax.axvline(e['estimated_onset_s'],color='gray',linestyle=':',alpha=.6)
        ax.grid(alpha=.25);ax.set_xlim(20,t[-1])
    axes[0].set_title('Profile 1, new object: 60 s hold on each side; no equal-load P0 comparison')
    fig.savefig(OUT/'hold_overview.png',dpi=150);plt.close(fig)
    print(json.dumps({k:result[k] for k in ('events','plateaus','reference_shifts_deg','duration_between_estimated_onsets_s','same_tick_fast_check')},indent=2))

if __name__=='__main__':main()
