"""Audit synchronized captures; compare matched rear-enabled/disabled phases.

Raw files are immutable. No gap filling. Motor speed is FOC shaft rpm.
One run per setting: window sensitivity is not repeatability/confidence.
"""
from pathlib import Path
import sys,io,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;EXP=OUT.parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'experiments/2026-11-16_moving_balance/analysis'))
import analyze_moving as old
import analyze_motion_feedback as feedback
from debug_binary import CaptureDecoder
from config_contract import ConfigMetadata
import matplotlib.pyplot as plt
DEG=180/np.pi

def read(p):return json.loads(p.read_text(encoding='utf8'))
def table(p):
    v=np.genfromtxt(p,delimiter=',',names=True,ndmin=1)
    return {k:v[k] for k in v.dtype.names}
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def load(p):
    sinks=[io.BytesIO() for _ in range(4)]
    dec=CaptureDecoder(sinks[0],moving=True,motion_file=sinks[1],slow_file=sinks[2],event_file=sinks[3])
    with p.with_suffix('.bin').open('rb') as f:
        while chunk:=f.read(65536):dec.feed(chunk)
    lines=p.read_text(encoding='utf-8-sig').splitlines()
    keep=lambda ls:[x for x in ls if x and (x[0].isdigit() or x.startswith(('tick,','# identify','# rate_filter ','# dynamic ','# motor_config ','# tuning ','# config ','# cfg ','# moving_v1 ','# observer ','# slow_reference ')))]
    assert keep(lines)==keep(sinks[0].getvalue().decode('ascii').splitlines())
    for sink,suffix in zip(sinks[1:],['.motion.csv','.slow.csv','.events.csv']):
        assert p.with_suffix(suffix).read_text(encoding='utf-8-sig').splitlines()==sink.getvalue().decode('ascii').splitlines(),suffix
    q=dec.quality();saved=read(p.with_suffix('.quality.json'))
    for k in ['received_samples','crc_errors','unavailable_transmitted','mcu_dropped','moving']:assert q[k]==saved[k],k
    assert q['normal_end'] and q['metadata_complete'] and q['semantic_errors']==0 and dec.end['overruns']==0 and dec.end['dropped']==0
    meta=ConfigMetadata()
    for line in lines:meta.feed(line)
    assert meta.complete()
    assert all(x in lines for x in read(p.with_suffix('.config.json'))['metadata'])
    head=next(x for x in lines if x.startswith('tick,')).split(',')
    arr=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',',ndmin=2)
    assert np.all(np.isfinite(arr));d=dict(zip(head,arr.T));d['t']=(d['tick']-1)*.002
    assert np.max(abs(np.diff(d['ms'])*.001-np.diff(d['t'])))<1e-8
    d['valid']=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
    audit=old.augment(d,meta.values)
    aux=[table(p.with_suffix(s)) for s in ['.motion.csv','.slow.csv','.events.csv']]
    for x in aux:x['t']=(x['tick']-1)*.002
    return d,aux,meta,q,dec.end,audit

def summarize(d,m,s,c,lo,hi):
    out=old.window(d,c,lo,hi)
    mask=d['valid']&(d['t']>=lo)&(d['t']<hi)
    out['wheel_abs_p95_rpm']=float(np.quantile(abs(d['wheel_rpm'][mask]),.95))
    out['wheel_mean_rpm']=float(np.mean(d['wheel_rpm'][mask]))
    out['raw_roll_std_deg']=float(np.std(d['roll_rad'][mask])*DEG)
    pair=mask&np.r_[False,np.diff(d['tick'])==1]
    out['q_abs_p95_deg_s']=float(np.quantile(abs(d['rate_filtered_rad_s'][mask])*DEG,.95))
    mm=(m['t']>=lo)&(m['t']<hi)&((m['flags'].astype(int)&67)==67)
    actual=m['rear_actual_rpm'][mm]
    out['rear_actual_rpm']={'count':len(actual),'mean':float(np.mean(actual)),'std':float(np.std(actual)),'p05_p50_p95':np.quantile(actual,[.05,.5,.95]).tolist(),'min_max':[float(min(actual)),float(max(actual))]}
    out['rear_enabled_fraction']=float(np.mean((m['flags'][mm].astype(int)&8)!=0))
    sm=(s['t']>=lo)&(s['t']<hi)&((s['slow_flags'].astype(int)&1)!=0)
    sf=s['slow_flags'][sm].astype(int)
    out['slow_direct']={name:float(np.mean((sf&bit)!=0)) for name,bit in [('updating',4),('motion',16),('saturation',32),('settling',64),('limit',128),('slew',256)]}
    out['slow_direct']['range_deg']=old.span(s['slow_applied_rad'][sm]*DEG)
    out['slow_direct']['first_last_deg']=[float(s['slow_applied_rad'][sm][j]*DEG) for j in [0,-1]]
    return out

def periodic(d,lo,hi):
    mask=d['valid']&(d['t']>=lo)&(d['t']<hi)
    tt,yy=feedback.bin_data(d,mask,[d['observer_estimate_rad']*DEG,d['rate_filtered_rad_s']*DEG,d['torque_cmd_nm'],d['wheel_rpm']])
    fs=np.arange(.10,1.001,.001);power=[]
    _,trend=feedback.fit(tt,yy,0,0);var=np.sum((yy-trend)**2,axis=0)
    for f in fs:
        _,pred=feedback.fit(tt,yy[:,0],f);power.append(1-np.sum((yy[:,0]-pred)**2)/var[0])
    f=float(fs[np.argmax(power)]);co,pred=feedback.fit(tt,yy,f)
    result=dict(peak_hz=f,period_s=1/f,window_resolution_scale_hz=float(1/(tt[-1]-tt[0])),channels={})
    for j,n in enumerate(['angle_deg','q_deg_s','u_nominal_nm','wheel_rpm']):
        result['channels'][n]=dict(amplitude=float(np.hypot(co[2,j],co[3,j])),variance_fraction=float(1-np.sum((yy[:,j]-pred[:,j])**2)/var[j]))
    return result

def main():
    rows=[];excluded=[];arrays={};fig,axs=plt.subplots(7,2,figsize=(15,17),layout='constrained')
    for p in sorted(EXP.glob('*.csv')):
        if any(p.name.endswith(s) for s in ['.motion.csv','.slow.csv','.events.csv']):continue
        q=read(p.with_suffix('.quality.json'))
        hashes={x.name:digest(x) for x in sorted(EXP.glob(p.stem+'.*')) if x.is_file()}
        if q['received_samples']<1000 or not q['metadata_complete']:
            excluded.append(dict(file=p.name,quality=q,hashes=hashes));continue
        print('Auditing',p.name,flush=True)
        d,(m,s,e),meta,q,end,audit=load(p);c=meta.values
        events=[dict(time_s=float(t),event=int(ev),a=int(aa),b=int(bb),c=int(cc)) for t,ev,aa,bb,cc in zip(e['t'],e['event'],e['a'],e['b'],e['c']) if ev in (1,2,4,6)]
        on=next(x['time_s'] for x in events if x['event']==1 and x['b']&8)
        off=next(x['time_s'] for x in events if x['event']==1 and x['time_s']>on and not x['b']&8)
        ids=np.flatnonzero(d['valid']);bon=float(d['t'][ids[0]]);blast=float(d['t'][ids[-1]])
        # First observed fresh speed below 1 rpm followed by >=1 s of low readings.
        fresh=(m['flags'].astype(int)&67)==67;stopped=None
        for k in np.flatnonzero(fresh&(m['t']>=off)&(abs(m['rear_actual_rpm'])<1)):
            mm=fresh&(m['t']>=m['t'][k])&(m['t']<m['t'][k]+1)
            if mm.sum()>=15 and np.all(abs(m['rear_actual_rpm'][mm])<1):stopped=float(m['t'][k]);break
        windows={'stationary':(on-40,on-10),'moving':(on+5,on+35),'post_stop':(off+10,off+40),'late_post_stop':(off+30,min(off+60,blast-2)),
                 'moving_all':(on+5,off-2),'post_all':(off+10,blast-2)}
        # Auxiliary slow telemetry is a same-tick independent check of reconstruction.
        j=np.searchsorted(d['tick'],s['tick']);ok=j<len(d['tick']);j=np.clip(j,0,len(d['tick'])-1)
        ok &= (d['tick'][j]==s['tick'])&d['slow_usable'][j]&((s['slow_flags'].astype(int)&1)!=0)
        slow_err=float(np.max(abs(d['slow_deg'][j[ok]]-s['slow_applied_rad'][ok]*DEG)))
        assert slow_err<2e-6
        name='A' if '_A_' in p.name else 'B';i=len(rows)
        row=dict(name=name,file=p.name,config=c,config_header=meta.header,quality=q,end=end,hashes=hashes,audit=audit,
            slow_crosscheck_max_deg=slow_err,duration_s=float(d['t'][-1]),balance_on_s=bon,balance_last_s=blast,
            rear_on_s=on,rear_disabled_s=off,rear_stopped_observed_s=stopped,events=events,
            main_missing_pct=100*q['unavailable_transmitted']/end['samples'],fault_values=np.unique(d['faults']).tolist(),
            steering_actual_valid_count=int(np.sum((m['flags'].astype(int)&32)!=0)),steering_command_valid_count=int(np.sum((m['flags'].astype(int)&16)!=0)),
            windows={key:summarize(d,m,s,c,*v) for key,v in windows.items()},
            periodic={key:periodic(d,*windows[key]) for key in ['stationary','moving','post_stop','late_post_stop']},
            moving_window_sensitivity=[summarize(d,m,s,c,on+shift,on+shift+30) for shift in [3,5,7]],
            time_blocks=[summarize(d,m,s,c,float(lo),float(lo+10)) for lo in np.arange(10,blast-12,10)])
        row['full_valid']=summarize(d,m,s,c,bon,blast+.001)
        # Frequency decomposition is restricted to the previously found band.
        row['feedback_026'],_=feedback.phasor_summary(d,c,*windows['moving'])
        # Do not let the final commanded balance-stop edge dominate plot scale.
        plot_ids=np.flatnonzero(d['valid']&(d['t']<blast-1))[::4]
        for ax,y in zip(axs[:4,i],[d['observer_estimate_rad']*DEG,d['rate_filtered_rad_s']*DEG,d['torque_cmd_nm'],d['wheel_rpm']]):ax.plot(d['t'][plot_ids],y[plot_ids],lw=.6)
        mm=fresh;axs[4,i].plot(m['t'][mm],m['rear_actual_rpm'][mm],lw=.7,label='Fresh actual')
        axs[4,i].plot(m['t'],np.where((m['flags'].astype(int)&8)!=0,20,0),ls='--',lw=.7,label='Enabled x 20 (state marker)');axs[4,i].legend(fontsize=7)
        sm=(s['slow_flags'].astype(int)&1)!=0
        axs[5,i].plot(s['t'][sm],s['slow_applied_rad'][sm]*DEG,lw=.7)
        axs[6,i].plot(s['t'][sm],((s['slow_flags'][sm].astype(int)&4)!=0).astype(int),lw=.6)
        for ax in axs[:,i]:
            ax.axvline(on,c='green',ls='--',lw=.7);ax.axvline(off,c='orange',ls='--',lw=.7);ax.axvline(blast,c='red',ls=':',lw=.7)
            ax.axvspan(*windows['moving'],color='green',alpha=.06);ax.axvspan(*windows['post_stop'],color='orange',alpha=.07);ax.grid(alpha=.2)
        axs[0,i].set_title(f'{name}: W={c["dynamic.w"]:.7f}; rear on={on:.2f}s, off={off:.2f}s')
        arrays.update({f'{name}_{k}':v for k,v in d.items()})
        for prefix,aux in [('motion',m),('slow',s),('event',e)]:arrays.update({f'{name}_{prefix}_{k}':v for k,v in aux.items()})
        rows.append(row)
        print(json.dumps({k:row[k] for k in ['name','rear_on_s','rear_disabled_s','rear_stopped_observed_s','balance_last_s','main_missing_pct','fault_values']},indent=2))
    assert len(rows)==2
    for ax,lab in zip(axs[:,0],['Observer (deg)','LP8 rate (deg/s)','Command (nominal Nm)','Flywheel (rpm)','Rear shaft (rpm)','Slow reference (deg)','Slow updating, 10 Hz']):ax.set_ylabel(lab)
    for ax in axs[-1]:ax.set_xlabel('Capture tick time (s)')
    fig.savefig(OUT/'comparison_overview.png',dpi=140);plt.close(fig)
    diff={k:[rows[0]['config'][k],rows[1]['config'][k]] for k in rows[0]['config'] if rows[0]['config'][k]!=rows[1]['config'][k]}
    ratio={stage:{key:rows[1]['windows'][stage][key]/rows[0]['windows'][stage][key] for key in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','wheel_abs_p95_rpm']} for stage in ['stationary','moving','post_stop','late_post_stop']}
    output=dict(records=rows,excluded=excluded,config_differences_B_vs_A=diff,ratios_B_over_A=ratio,
        operation_notes='User confirmed A then B, no touching or steering/config changes. Rear stop was disabling motor, not enabled zero-speed regulation. Actual steering unavailable, host steering command also absent in these files.',
        limits='One run per gain. Matching relative-time windows; no independent repeats or force measurement. Events may be suppressed; speed/state snapshots cross-check boundaries.')
    (OUT/'results.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    np.savez_compressed(OUT/'audited_arrays.npz',**arrays)
    print('CONFIG DIFF',diff);print('RATIOS',json.dumps(ratio,indent=2))

if __name__=='__main__':main()
