"""Complete constant-angle episodes, gyro accumulation and feedback releases.

No gaps are bridged. All complete holds >=100 ms are retained. Confidence
resampling uses records, not the many control samples or events as independent.
"""
from analyze import *
from audit import io


def fit_bias_adjusted(events):
    # Jump = slope*integrated gyro + record-specific coefficient*duration.
    # Project out duration per run to allow an unknown constant gyro bias.
    nums=[];dens=[]
    for name in sorted({v['record'] for v in events}):
        es=[v for v in events if v['record']==name]
        x=np.array([v['integral_deg'] for v in es]);y=np.array([v['jump_deg'] for v in es]);t=np.array([v['duration_s'] for v in es])
        xr=x-t*(t@x)/(t@t);yr=y-t*(t@y)/(t@t)
        nums.append(float(xr@yr));dens.append(float(xr@xr))
    return np.array(nums),np.array(dens)


def main():
    rr=read_records();audits=json.loads((PARENT/'raw_audit.json').read_text())
    lookup={Path(v['source']).parent.parent.name+'/'+Path(v['source']).stem:v for v in audits}
    events=[];records=[];example=None
    for name,r in rr.items():
        if not ('three_tone/' in name or '2026-11-2_rate_filter/' in name or 'phase_blocks/' in name):continue
        src=lookup[name];path=ROOT/src['source']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==src['csv_sha256']
        lines=path.read_text(encoding='utf-8-sig').splitlines()
        header=next(x for x in lines if x.startswith('tick,')).split(',')
        a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
        d=dict(zip(header,a.T));t=d['ident_tick']*.002
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
        ids=np.flatnonzero(valid);parts=np.split(ids,np.flatnonzero((np.diff(ids)!=1)|(np.diff(d['tick'][ids])!=1))+1)
        K=r['tuning']['rate_kp']*r['tuning']['roll_kp'];R=r['tuning']['rate_kp'];W=K*r['tuning']['speed_kp']
        qf=d.get('rate_filtered_rad_s',d['rate_rad_s']) if r['rate_filter'].get('mode')=='2' else d['rate_rad_s']
        starts=[w['start'] for w in r['windows'] if w['label']!='background']
        record_events=[]
        for part in parts:
            for ix in np.split(part,np.flatnonzero(np.diff(d['roll_rad'][part])!=0)+1):
                if len(ix)<50 or ix[0]==part[0] or ix[-1]==part[-1]:continue
                release=ix[-1]+1
                if not (d['tick'][release]-d['tick'][ix[-1]]==1):continue
                whole=np.r_[ix,release]
                jump=float((d['roll_rad'][release]-d['roll_rad'][ix[0]])*180/np.pi)
                integral=float(np.trapezoid(d['rate_rad_s'][whole],dx=.002)*180/np.pi)
                du=d['base_nm'][release]-d['base_nm'][ix[-1]]
                angle=K*jump*np.pi/180
                gyro=R*(qf[release]-qf[ix[-1]])
                # roll_ref directly records the speed/reference branch, with correct timing.
                speed=-K*(d['roll_ref_rad'][release]-d['roll_ref_rad'][ix[-1]])
                row=dict(record=name,profile=r['profile'],start_s=float(t[ix[0]]),release_s=float(t[release]),
                    duration_s=float(len(ix)*.002),jump_deg=jump,integral_deg=integral,
                    implied_bias_deg_s=float((integral-jump)/(len(ix)*.002)),
                    fresh_imu_fraction=float(np.mean(np.diff(d['imu_seq'][ix])>0)),
                    torque_angle_nm=float(angle),torque_gyro_nm=float(gyro),torque_speed_nm=float(speed),
                    base_torque_change_nm=float(du),control_identity_error=float(du-angle-gyro-speed),
                    in_steady_excitation=any(t[ix[0]]>=s and t[release]<s+20 for s in starts),
                    entire_episode_zero_injection=bool(np.all(d['applied_nm'][whole]==0)))
                events.append(row);record_events.append(row)
                if name.endswith('A_lp8_p13') and (example is None or row['duration_s']>example['duration_s']):
                    subset=np.flatnonzero((t>=t[ix[0]]-.2)&(t<=t[release]+.2)&valid)
                    example=dict(**row,t=t[subset],theta=d['roll_rad'][subset]*180/np.pi,
                        q=d['rate_rad_s'][subset]*180/np.pi,base=d['base_nm'][subset],
                        event_time=t[whole],integrated_angle=(d['roll_rad'][ix[0]]+np.r_[0,np.cumsum((d['rate_rad_s'][whole][1:]+d['rate_rad_s'][whole][:-1])*.001)])*180/np.pi)
        steady_mask=np.zeros(len(a),dtype=bool)
        for s0 in starts:steady_mask|=(t>=s0)&(t<s0+20)
        zero=valid&(d['applied_nm']==0)
        records.append(dict(record=name,total_valid_seconds=float(valid.sum()*.002),
            steady_seconds=float(np.sum(valid&steady_mask)*.002),zero_injection_seconds=float(zero.sum()*.002),
            complete_events=len(record_events),complete_steady_events=sum(v['in_steady_excitation'] for v in record_events),
            complete_zero_injection_events=sum(v['entire_episode_zero_injection'] for v in record_events),
            complete_hold_time_s=float(sum(v['duration_s'] for v in record_events)),
            max_duration_s=max([v['duration_s'] for v in record_events],default=0.)))
    # Primary episode relationship: LP8 data only, across both waveform families.
    es=[v for v in events if 'three_tone/' not in v['record']]
    names=sorted({v['record'] for v in es});num,den=fit_bias_adjusted(es)
    draws=RNG.integers(0,len(names),(30000,len(names)))
    beta=num.sum()/den.sum();bs=num[draws].sum(1)/den[draws].sum(1)
    integral=np.array([v['integral_deg'] for v in es]);jump=np.array([v['jump_deg'] for v in es]);duration=np.array([v['duration_s'] for v in es])
    # One statistic per record for uncertainty in event size, keeping clusters intact.
    med_jump=np.array([np.median([abs(v['jump_deg']) for v in es if v['record']==n]) for n in names])
    med_torque=np.array([np.median([abs(v['torque_angle_nm']) for v in es if v['record']==n]) for n in names])
    qlow=np.array([np.mean([v['fresh_imu_fraction'] for v in es if v['record']==n]) for n in names])
    res=dict(events=events,records=records,primary=dict(records=names,event_count=len(es),
        bias_adjusted_slope=float(beta),cluster_bootstrap95=np.quantile(bs,[.025,.975]),
        jump_integral_correlation=float(np.corrcoef(jump,integral)[0,1]),
        direct_jump_minus_integral_rmse_deg=float(np.sqrt(np.mean((jump-integral)**2))),
        duration_quantiles=np.quantile(duration,[0,.25,.5,.75,1]),
        absolute_jump_quantiles_deg=np.quantile(abs(jump),[0,.25,.5,.75,1]),
        record_median_abs_jump_t_interval=ci(med_jump),record_median_angle_torque_t_interval=ci(med_torque),
        mean_fresh_imu_fraction=float(qlow.mean()),
        max_control_identity_error=float(max(abs(v['control_identity_error']) for v in es))),
        example={k:v for k,v in example.items() if k not in ['t','theta','q','base','event_time','integrated_angle']},
        caveats=['Only complete constant-angle episodes >=100 ms bounded by angle changes and contiguous samples. Censored and gap-crossing episodes are excluded from episode regressions, but not from earlier all-window kinematic diagnostics.',
                 'A constant gyro bias is allowed separately for each record in the jump/integral regression.',
                 'This identifies channel hold/release behavior, not true external angle or a specific IMU firmware mechanism.',
                 'Release torque components are an algebraic decomposition of the recorded controller. They do not measure the causal effect on later physical motion.'])
    save('hold_statistics.json',res)
    fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    axes[0,0].scatter(integral,jump,s=12,alpha=.55);lim=max(abs(jump).max(),abs(integral).max())
    axes[0,0].plot([-lim,lim],[-lim,lim],'k--');axes[0,0].set(xlabel='Gyro integral during complete hold (deg)',ylabel='Angle jump at release (deg)',title='All complete LP8 holds, including background')
    axes[0,1].hist(duration,bins=20);axes[0,1].set(xlabel='Hold duration (s)',ylabel='Events',title='Complete holds only')
    axes[1,0].plot(example['t'],example['theta'],label='Reported angle')
    axes[1,0].plot(example['event_time'],example['integrated_angle'],label='Gyro integral from hold start')
    axes[1,0].axvspan(example['start_s'],example['release_s'],color='orange',alpha=.15)
    axes[1,0].set(xlabel='Identification time (s)',ylabel='Angle (deg)',title='Longest complete hold in P13 (illustration only)');axes[1,0].legend()
    axes[1,1].plot(example['t'],example['base']);axes[1,1].axvline(example['release_s'],color='gray',ls='--')
    axes[1,1].set(xlabel='Identification time (s)',ylabel='Base torque command (nominal Nm)',title='Recorded controller response at the same event')
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.savefig(HERE/'hold_events.png',dpi=170);plt.close(fig)
    print('PRIMARY',json.dumps(pack(res['primary'])),flush=True)
    print('COUNTS',json.dumps(pack([r for r in records if 'three_tone/' not in r['record']])),flush=True)


if __name__=='__main__':main()
