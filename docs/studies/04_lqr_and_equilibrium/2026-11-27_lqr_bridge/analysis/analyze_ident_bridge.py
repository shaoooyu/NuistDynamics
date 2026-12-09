"""Audited new-FOC p21/p22 frequency-domain bridge; no hardware access.

Actual received timestamps, no interpolation or background subtraction.
Plant estimates are injected-reference coherent ratios, not broadband Y/U fits.
"""
from pathlib import Path
import sys,json,hashlib,re,itertools
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'));sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited,expected_wave,response_summary
from analyze_identification import fourier_fit
from identification_blocks import block_schedule
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def pack(z):return dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
def unpack(x):return complex(x['real'],x['imag'])
def span(v):return np.quantile(v,[0,.5,1]).tolist()
def write(name,o):(OUT/name).write_text(json.dumps(o,indent=2,allow_nan=False),encoding='utf8')
def read(p):return json.loads(p.read_text(encoding='utf8'))
CHANNELS=['applied_nm','torque_cmd_nm','rate_rad_s','wheel_rpm','roll_rad','observer_estimate_rad','rate_filtered_rad_s','iq_ma','observer_correction_rad','rate_slow_rad_s']

def extract(p):
    print('Audit BIN and CSV',p.name,flush=True)
    lines,d,quality,end=load_audited(p)
    assert all(l in lines for l in read(p.with_suffix('.config.json'))['metadata'])
    config={m[1]:float(m[2]) for l in lines if (m:=re.match(r'# cfg (\S+)=(\S+)',l))}
    profile=int(d['ident_profile'][0]);sch=block_schedule(next(l for l in lines if l.startswith('# identify ')),next(l for l in lines if l.startswith('# identify_wave ')),profile)
    runs=np.unique(d['run_id'][d['run_id']>0]);assert len(runs)==1
    run=d['run_id']==runs[0];active=run&np.isin(d['ident_phase'],[2,3,4]);t=d['ident_tick']*.002
    valid=active&(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
    assert np.all(d['ident_reason'][run]==0) and d['ident_phase'][-1]==5
    assert abs(t[run&(d['ident_phase']==5)][0]-sch['end_s'])<.02
    assert np.array_equal(np.diff(d['tick'][active]),np.diff(d['ident_tick'][active]))
    expected_phase=np.where(t<10,2,4)
    for block in sch['blocks']:
        if 'phase' in block:expected_phase[(t>=block['start_s'])&(t<block['end_s'])]=3
    assert np.array_equal(d['ident_phase'][active],expected_phase[active])
    wave_error=max(abs(d['requested_nm'][active]-expected_wave(t,sch)[active]))
    assert wave_error<2e-6 and max(abs(d['applied_nm'][active]-d['requested_nm'][active]))<1e-8
    qf=d['rate_filtered_rad_s'];qs=d['rate_slow_rad_s'];theta=d['observer_estimate_rad']
    rr=np.clip(config['dynamic.k']/config['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-theta),-config['limit.rate_ref_rad_s'],config['limit.rate_ref_rad_s'])
    base=config['dynamic.rate_high']*(qf-rr)+(config['dynamic.rate_low']-config['dynamic.rate_high'])*qs
    replay=max(abs(np.clip(base,-config['limit.torque_nm'],config['limit.torque_nm'])[valid]-d['base_nm'][valid]))
    total=max(abs(d['torque_cmd_nm'][valid]-d['base_nm'][valid]-d['applied_nm'][valid]))
    assert replay<1e-6 and total<1e-6
    omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    slow=d['dynamic_roll_ref_rad']-config['reference.trim_deg']*np.pi/180+config['dynamic.w']/config['dynamic.k']*omega
    periods=[];ys=np.column_stack([d[k] for k in CHANNELS]);bi=sch['bin']-1
    for start,phase,amp in zip(sch['period_starts_s'],sch['phase_by_period'],sch['peak_nm_by_period']):
        m=valid&(t>=start)&(t<start+20);assert sum(m)>=9900
        cs=fourier_fit(t[m],ys[m])[bi];cs0=fourier_fit(t[m],ys[m],False)[bi];v=dict(zip(CHANNELS,cs));v0=dict(zip(CHANNELS,cs0))
        assert abs(abs(v['applied_nm'])-amp)<2e-6
        q,u,w=v['rate_rad_s'],v['torque_cmd_nm'],v['wheel_rpm']*np.pi/30
        pp=dict(q=q/u,omega=(w+q)/u,theta=v['observer_estimate_rad']/u,euler=v['roll_rad']/u)
        pp0=dict(q=v0['rate_rad_s']/v0['torque_cmd_nm'],omega=(v0['wheel_rpm']*np.pi/30+v0['rate_rad_s'])/v0['torque_cmd_nm'])
        # observer discrete integral consistency, correction measured separately.
        z=np.exp(2j*np.pi*sch['frequency_hz']*.002)
        correction_equiv=(1-1/z)*v['observer_estimate_rad']-.002*q
        record=dict(start_s=start,phase=phase,amp=amp,samples=int(sum(m)),mean_rpm=float(np.mean(d['wheel_rpm'][m])),bus_mv=span(d['vbus_mv'][m]),
            max_abs_rpm=float(max(abs(d['wheel_rpm'][m]))),slow_deg_span=float(np.ptp(slow[m])*180/np.pi),
            h={k:pack(v[k]/v['applied_nm']) for k in CHANNELS},plant={k:pack(x) for k,x in pp.items()},
            no_trend_plant={k:pack(x) for k,x in pp0.items()},
            observer_over_discrete_integrated_q=pack(v['observer_estimate_rad']/(q*.002/(1-1/z))),
            observer_correction_peak_rad=float(abs(v['observer_correction_rad'])),observer_identity_residual_rad=float(abs(correction_equiv-v['observer_correction_rad'])))
        periods.append(record)
        print('Window',profile,start,'q gain deg/Nm',abs(q/v['applied_nm'])*180/np.pi,'plant',pack(pp['q']),flush=True)
    figures,axs=plt.subplots(4,1,figsize=(13,10),sharex=True,layout='constrained')
    for ax,key,scale,label in zip(axs,['applied_nm','rate_rad_s','wheel_rpm','observer_estimate_rad'],[1,180/np.pi,1,180/np.pi],['Injection (nominal Nm)','Raw rate (deg/s)','Wheel (rpm)','Observer roll (deg)']):
        ax.plot(t[active][::5],d[key][active][::5]*scale,lw=.7);ax.set_ylabel(label);ax.grid(alpha=.2)
        for v in periods:ax.axvspan(v['start_s'],v['start_s']+20,alpha=.12,color='green')
    axs[-1].set_xlabel('Seconds after excitation start');figures.savefig(OUT/f'p{profile}_audited.png',dpi=150);plt.close(figures)
    result=dict(source=p.name,profile=profile,frequency=sch['frequency_hz'],config=config,schedule=sch,quality=quality,
        loss_fraction=quality['sample_tick_gaps']/(len(d['tick'])+quality['sample_tick_gaps']),wave_max_error_nm=float(wave_error),replay_max_error_nm=float(replay),
        sum_max_error_nm=float(total),max_abs_rpm=float(max(abs(d['wheel_rpm'][active]))),max_abs_torque_nm=float(max(abs(d['torque_cmd_nm'][active]))),
        clipped_samples=int(sum((d['dynamic_flags'][valid].astype(int)&30)!=0)),periods=periods,
        source_sha256={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json']})
    np.savez_compressed(OUT/f'p{profile}_arrays.npz',**d)
    write(f'p{profile}_frequency.json',result)
    return result

def summarize(r):
    rows=[]
    for amp in sorted({p['amp'] for p in r['periods']}):
        periods=[p for p in r['periods'] if p['amp']==amp];row=dict(profile=r['profile'],frequency=r['frequency'],amplitude=amp)
        for family,key in [('h','rate_rad_s'),('h','torque_cmd_nm'),('plant','q'),('plant','omega')]:
            v=np.array([unpack(p[family][key]) for p in periods]);mean=v.mean()
            pa=np.mean([unpack(p[family][key]) for p in periods if p['phase']=='A']);pb=np.mean([unpack(p[family][key]) for p in periods if p['phase']=='B'])
            row[family+'_'+key]=dict(mean=pack(mean),scatter=float(np.sqrt(np.mean(abs(v-mean)**2))/abs(mean)),
                AB_complex_difference=float(abs(pa-pb)/((abs(pa)+abs(pb))/2)),AB_phase_deg=float(np.angle(pb/pa,deg=True)))
        row['observer_integrator_ratio']=[p['observer_over_discrete_integrated_q'] for p in periods]
        rows.append(row)
    return rows

def main():
    records=[];excluded=[]
    for qp in sorted(OUT.parent.glob('*_p2*.quality.json')):
        q=read(qp);p=Path(str(qp).replace('.quality.json','.csv'))
        if not(q.get('identification_completed') and q['normal_end'] and q['metadata_complete']):
            excluded.append(dict(file=p.name,reason=q.get('identification_startup_error') or 'No complete identification'));continue
        records.append(extract(p))
    baseline=read(OUT/'bridge_results.json')['config'];assert all(r['config']==baseline for r in records)
    out=dict(records=[r['source'] for r in records],excluded=excluded,config_matches_baseline=True,groups=[g for r in records for g in summarize(r)])
    write('identification_summary.json',out)
    for g in out['groups']:print('SUMMARY',g['profile'],g['amplitude'],{k:v for k,v in g.items() if k not in ['observer_integrator_ratio']})

if __name__=='__main__':main()
