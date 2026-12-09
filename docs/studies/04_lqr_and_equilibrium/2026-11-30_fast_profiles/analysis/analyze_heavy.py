"""Heavier-object P2 run: recorded bounds, sustained unloading and saturation."""
import json,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import analyze as a

FILE=a.OUT.parent/'20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv'

def main():
    d=a.load(FILE);t=a.time(d);c=a.config(FILE)
    prev=json.loads((a.OUT/'p2_comparison.json').read_text())
    assert c==prev['files']['p2_hold']['config']
    eq=a.load(FILE.with_suffix('.equilibrium.csv'));f=a.load(FILE.with_suffix('.fast.csv'))
    et=a.time(eq,d['tick'][0]);ft=a.time(f,d['tick'][0])
    q=json.loads(FILE.with_suffix('.quality.json').read_text())
    result=dict(path=str(FILE),sha256=hashlib.sha256(FILE.read_bytes()).hexdigest(),config=c,
        duration_s=float(t[-1]),quality={k:q[k] for k in ('normal_end','metadata_complete','received_samples','sample_tick_gaps','max_sample_gap_ms','mcu_dropped','crc_errors')},
        faults=sorted(set(map(int,d['faults']))),audit=a.audit(FILE),events={},holds={},
        source_confirmation='User confirms same heavier object on both sides at same positions ~60s, no other touches/config changes; mass and lever arm unknown.',
        method='Same event-relative windows and observer-angle definition as P1/P2 comparison; no equal-input comparison across different objects.')
    assert result['audit']['passed']
    for name,lo,hi in [('load_L',64,74),('release_L',124,134),('load_R',164,174),('release_R',220,230)]:
        starts=[float(t[np.flatnonzero(a.mask(d,lo,hi)&(abs(d['torque_cmd_nm'])>v))[0]]) for v in (.08,.12,.16)]
        start=starts[1];v=a.metric(d,start-2,start+8)
        v.update(onset_s=start,onset_threshold_sensitivity_s=starts,pre=a.metric(d,start-12,start-2),recovery=a.recovery(d,start))
        sensitivity=[a.recovery(d,s) for s in starts]
        v['recovery_onset_sensitivity_s']={key:[min(r[key]['recovery_s'] for r in sensitivity),max(r[key]['recovery_s'] for r in sensitivity)] for key in ('wheel100','angle005','joint_filtered','joint_raw')}
        m=a.mask(d,start-2,start+8)
        v['body_angle_abs_peak_deg']=float(max(abs(np.degrees(d['observer_estimate_rad'][m]))))
        v['raw_command_peak_nm']=float(max(abs(d['lqr_raw_nm'][m])))
        v['current_measured_abs_peak_a']=float(max(abs(d['iq_ma'][m]))/1000)
        fm=(ft>=start-2)&(ft<start+8)
        v['fast_target_peak_nm']=float(max(abs(f['applied_nm'][fm])))
        v['fast_limit_samples']=int(np.sum((f['flags'][fm].astype(int)&16)!=0))
        em=(et>=start-2)&(et<start+8);flags=eq['flags'][em].astype(int)
        v['reference_flags']={key:int(np.sum((flags&bit)!=0)) for key,bit in [('range',512),('slew',1024),('torque_guard',32768),('wheel_reserve',65536)]}
        result['events'][name]=v
    for side in ('L','R'):
        load=result['events']['load_'+side];release=result['events']['release_'+side]
        h=a.metric(d,release['onset_s']-25,release['onset_s']-5)
        h['reference_shift_deg']=h['reference_mean_deg']-load['pre']['reference_mean_deg']
        h['hold_duration_s']=release['onset_s']-load['onset_s']
        h['tail_window_sensitivity']={str(length):a.metric(d,release['onset_s']-5-length,release['onset_s']-5) for length in (15,25,30)}
        result['holds'][side]=h
    end=result['events']['release_R']['onset_s']
    result['post']=a.metric(d,end+12,min(end+37,t[-1]))
    ids=np.flatnonzero((d['mode']==2)&((d['lqr_flags'].astype(int)&8)!=0))
    runs=[]
    for i in ids:
        if not runs or d['tick'][i]!=d['tick'][runs[-1][-1]]+1:runs.append([int(i)])
        else:runs[-1].append(int(i))
    result['saturation']=dict(observed_samples=len(ids),sample_occupancy_s=len(ids)*.002,
        segments=[dict(first_s=float(t[r[0]]),last_s=float(t[r[-1]]),observed_samples=len(r),sample_occupancy_s=len(r)*.002,
                       first_to_last_span_s=float(t[r[-1]]-t[r[0]])) for r in runs],
        note='Each sample counted as nominal 2ms, not exact continuous duration. Missing tick splits runs, no filling saturation through gaps.')
    result['comparison_to_lighter_p2']={side:dict(
        reference_shift_magnitude_ratio=abs(result['holds'][side]['reference_shift_deg']/prev['holds']['p2'][side]['reference_shift_deg']),
        wheel_peak_ratio=result['events']['load_'+side]['wheel_peak_rpm']/prev['events']['p2']['load_'+side]['wheel_peak_rpm']) for side in ('L','R')}
    # Verify recorded fast term at same tick independently of increment bound.
    ix={int(x):i for i,x in enumerate(d['tick'])};errors=[]
    for i,tick in enumerate(f['tick']):
        j=ix.get(int(tick))
        if j is None or not int(f['flags'][i])&4:continue
        base=.9624025050933873*d['lqr_previous_nm'][j]+4.814332377644679*(d['observer_estimate_rad'][j]-d['lqr_reference_rad'][j])+1.1485699847787554*d['rate_filtered_rad_s'][j]+.00014253052374603898*1.5*d['lqr_wheel_rad_s'][j]
        errors.append(abs((d['lqr_raw_nm'][j]-base)/(1-.9624025050933873)-f['applied_nm'][i]))
    result['fast_main_aux_check']=dict(samples=len(errors),max_error_nm=float(max(errors)))
    assert max(errors)<1e-5
    (a.OUT/'heavy_metrics.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
    fig,axs=plt.subplots(4,1,figsize=(12,10),sharex=True,layout='constrained')
    idx=np.flatnonzero(a.mask(d,20,t[-1]))[::5]
    axs[0].plot(t[idx],d['wheel_rpm'][idx]);axs[0].set_ylabel('Wheel rpm')
    axs[1].plot(t[idx],np.degrees(d['observer_estimate_rad'][idx]),label='Observer angle')
    axs[1].plot(t[idx],np.degrees(d['lqr_reference_rad'][idx]),label='Reference');axs[1].legend();axs[1].set_ylabel('Angle deg')
    axs[2].plot(t[idx],d['torque_cmd_nm'][idx],label='Command');axs[2].plot(ft,f['applied_nm'],label='Fast target');axs[2].legend();axs[2].set_ylabel('Nm')
    for val in (-1.6,1.6):axs[2].axhline(val,color='red',linestyle='--',alpha=.4)
    axs[3].plot(t[idx],np.degrees(d['observer_estimate_rad'][idx]-d['lqr_reference_rad'][idx]));axs[3].set_ylabel('Control error deg');axs[3].set_xlabel('Seconds from capture first tick')
    for ax in axs:
        ax.grid(alpha=.2);ax.set_xlim(20,t[-1])
        for ev in result['events'].values():ax.axvline(ev['onset_s'],linestyle=':',color='gray',alpha=.5)
    axs[0].set_title('P2 heavier object: sustained unloading, brief command clipping on right load')
    fig.savefig(a.OUT/'heavy_overview.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
