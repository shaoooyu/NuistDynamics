"""30/40 rpm follow-up; explicit retained-prefix audit for disconnected 40 rpm.

Keep all prior results and raw captures immutable. Compare both matched 15 s
windows and all usable motion. Missing END is not a measured zero drop count.
"""
import io,json
import numpy as np
import analyze_compare as a
from analyze_order_and_state import linear_fit
from analyze_deeper import holdout
import matplotlib.pyplot as plt


def load_audited_new(p):
    sinks=[io.BytesIO() for _ in range(4)]
    dec=a.CaptureDecoder(sinks[0],moving=True,motion_file=sinks[1],slow_file=sinks[2],event_file=sinks[3])
    with p.with_suffix('.bin').open('rb') as f:
        while chunk:=f.read(65536):dec.feed(chunk)
    lines=p.read_text(encoding='utf-8-sig').splitlines()
    keep=lambda ls:[x for x in ls if x and (x[0].isdigit() or x.startswith(('tick,','# identify','# rate_filter ','# dynamic ','# motor_config ','# tuning ','# config ','# cfg ','# moving_v1 ','# observer ','# slow_reference ')))]
    replay=keep(sinks[0].getvalue().decode('ascii').splitlines());source=keep(lines)
    assert [x for x in source if not x[0].isdigit()]==[x for x in replay if not x[0].isdigit()]
    source_rows={int(x.split(',',1)[0]):x for x in source if x[0].isdigit()}
    replay_rows={int(x.split(',',1)[0]):x for x in replay if x[0].isdigit()}
    assert all(replay_rows.get(k)==v for k,v in source_rows.items())
    extra=sorted(set(replay_rows)-set(source_rows))
    header=next(x for x in lines if x.startswith('tick,')).split(',')
    # One current capture omitted a post-STOP sample from live CSV although
    # raw BIN retained it. Permit only exact matching rows plus inactive extras.
    assert all(int(replay_rows[k].split(',')[header.index('mode')])==0 for k in extra)
    for sink,suffix in zip(sinks[1:],['.motion.csv','.slow.csv','.events.csv']):
        assert p.with_suffix(suffix).read_text(encoding='utf-8-sig').splitlines()==sink.getvalue().decode('ascii').splitlines()
    q=dec.quality();saved=a.read(p.with_suffix('.quality.json'))
    for k in ['crc_errors','semantic_errors','normal_end','moving']:assert q[k]==saved[k],k
    assert saved['received_samples']==len(source_rows) and q['received_samples']==len(replay_rows)
    if saved['unavailable_transmitted'] is not None:
        assert saved['unavailable_transmitted']==q['unavailable_transmitted']+len(extra)
    assert q['begin_received'] and q['metadata_complete'] and not q['semantic_errors'] and not q['decode_failed']
    if dec.end is not None:assert q['normal_end'] and dec.end['overruns']==0 and dec.end['dropped']==0
    else:assert not q['normal_end']
    meta=a.ConfigMetadata()
    for x in lines:meta.feed(x)
    assert meta.complete() and all(x in lines for x in a.read(p.with_suffix('.config.json'))['metadata'])
    arr=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',',ndmin=2)
    assert np.all(np.isfinite(arr));d=dict(zip(header,arr.T));d['t']=(d['tick']-1)*.002
    assert np.max(abs(np.diff(d['ms'])*.001-np.diff(d['t'])))<1e-8
    d['valid']=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
    audit=a.old.augment(d,meta.values)
    aux=[a.table(p.with_suffix(x)) for x in ['.motion.csv','.slow.csv','.events.csv']]
    for x in aux:x['t']=(x['tick']-1)*.002
    audit['end_status']='Complete END verified' if dec.end else 'Missing main/aux END; only received prefix verified, MCU final counters unavailable'
    audit['inactive_bin_ticks_missing_from_live_csv']=extra
    audit['saved_csv_received_samples']=saved['received_samples']
    audit['binary_replay_received_samples']=q['received_samples']
    return d,aux,meta,q,dec.end,audit


def order_analysis(d,m,lo,hi):
    tt,yy=a.feedback.bin_data(d,d['valid']&(d['t']>=lo)&(d['t']<hi),[d['observer_estimate_rad']*a.DEG,d['rate_filtered_rad_s']*a.DEG,d['torque_cmd_nm']])
    fresh=(m['flags'].astype(int)&67)==67;mt=m['t'][fresh];mr=m['rear_actual_rpm'][fresh]
    phase=np.r_[0,np.cumsum(.5*(mr[1:]+mr[:-1])*np.diff(mt)*2*np.pi/60)];ip=np.interp(tt,mt,phase)
    co,pred,frac=linear_fit(tt,yy,ip,[.5,1,1.5,2]);ci,pi,vi=linear_fit(tt,yy,ip,[1,2,3,4])
    legacy_phase=2*np.pi*.1665*(tt-tt[0]);cl,pl,vl=linear_fit(tt,yy,legacy_phase,[1,2,3,4])
    cut=(lo+hi)/2
    data=dict(start_s=lo,end_s=hi,duration_s=hi-lo,half_order_variance_fraction=frac.tolist(),integer_order_variance_fraction=vi.tolist(),
        fixed_0p1665_variance_fraction=vl.tolist(),half_order_holdout=holdout(tt,yy,ip,[.5,1,1.5,2],cut),integer_order_holdout=holdout(tt,yy,ip,[1,2,3,4],cut),
        fixed_0p1665_holdout=holdout(tt,yy,legacy_phase,[1,2,3,4],cut),
        amplitudes={str(o):{n:float(np.hypot(co[2+2*j,k],co[3+2*j,k])) for k,n in enumerate(['angle_deg','q_deg_s','u_nominal_nm'])} for j,o in enumerate([.5,1,1.5,2])},
        rear_phase_max_gap_s=float(np.max(np.diff(mt[(mt>=lo)&(mt<=hi)]))))
    return data,(tt,yy,pred)


def main():
    base=a.read(a.OUT/'results.json');rep=a.read(a.OUT/'A_repeat_results.json');bz=np.load(a.OUT/'audited_arrays.npz');rz=np.load(a.OUT/'A_repeat_arrays.npz')
    rows=[];arrays={};excluded=[]
    paths=sorted(a.EXP.glob('*_stop_on_next_[23]_*.quality.json'))
    for qualitypath in paths:
        p=qualitypath.with_name(qualitypath.name.replace('.quality.json','.csv'));q=a.read(qualitypath)
        hs={x.name:a.digest(x) for x in sorted(a.EXP.glob(p.stem+'.*')) if x.is_file()}
        if q['received_samples']<20000:
            excluded.append(dict(file=p.name,reason='No rear-enabled moving interval; short pre-test balance recording',quality=q,hashes=hs));continue
        print('Audit',p.name,flush=True)
        d,(m,s,e),meta,q,end,audit=load_audited_new(p);c=meta.values
        events=[dict(time_s=float(t),event=int(ev),a=int(aa),b=int(bb),c=int(cc)) for t,ev,aa,bb,cc in zip(e['t'],e['event'],e['a'],e['b'],e['c']) if ev in (1,2,4,6)]
        on=next(x['time_s'] for x in events if x['event']==1 and x['b']&8);off=next(x['time_s'] for x in events if x['event']==1 and x['time_s']>on and not x['b']&8)
        ix=np.flatnonzero(d['valid']);bon=float(d['t'][ix[0]]);blast=float(d['t'][ix[-1]])
        name='A30' if '_next_2_' in p.name else 'A40'
        windows={'stationary15':(on-25,on-10),'moving15':(on+5,on+20),'post15':(off+10,off+25),'stationary':(on-40,on-10),'moving_all':(on+5,off-2),'post_stop':(off+10,off+40)}
        assert on+20<off
        row=dict(name=name,file=p.name,config=c,config_header=meta.header,config_diff_from_A={k:[base['records'][0]['config'][k],v] for k,v in c.items() if base['records'][0]['config'][k]!=v},
            quality=q,end=end,audit=audit,hashes=hs,events=events,duration_s=float(d['t'][-1]),balance_on_s=bon,balance_last_s=blast,rear_on_s=on,rear_disabled_s=off,
            fault_values=np.unique(d['faults']).tolist(),observed_tick_gap_pct=100*np.sum(np.diff(d['tick'])-1)/(d['tick'][-1]-d['tick'][0]),
            final_missing_pct=100*q['unavailable_transmitted']/end['samples'] if end else None,
            windows={k:a.summarize(d,m,s,c,*v) for k,v in windows.items()},full_valid=a.summarize(d,m,s,c,bon,blast+.001),
            periodic={k:a.periodic(d,*windows[k]) for k in ['moving15','moving_all','post_stop']})
        row['order15'],_=order_analysis(d,m,*windows['moving15']);row['order_all'],_=order_analysis(d,m,*windows['moving_all'])
        row['moving_window_sensitivity']=[a.summarize(d,m,s,c,on+shift,on+shift+15) for shift in [3,5,7] if on+shift+15<off]
        j=np.searchsorted(d['tick'],s['tick']);ok=j<len(d['tick']);j=np.clip(j,0,len(d['tick'])-1);ok&=(d['tick'][j]==s['tick'])&d['slow_usable'][j]&((s['slow_flags'].astype(int)&1)!=0)
        row['slow_direct_crosscheck_max_deg']=float(np.max(abs(d['slow_deg'][j[ok]]-s['slow_applied_rad'][ok]*a.DEG)));assert row['slow_direct_crosscheck_max_deg']<2e-6
        rows.append(row);arrays.update({name+'_'+k:v for k,v in d.items()})
        for pre,aux in [('motion',m),('slow',s),('event',e)]:arrays.update({name+'_'+pre+'_'+k:v for k,v in aux.items()})
        print(json.dumps({k:row[k] for k in ['name','rear_on_s','rear_disabled_s','balance_last_s','config_diff_from_A','observed_tick_gap_pct']},indent=2))
    assert len(rows)==2
    # Re-evaluate previous 20 rpm runs using the same 15 s relative-time window.
    reference=[];datasets=[]
    for i,r in enumerate([base['records'][0],rep['record']]):
        if i==0:
            d={k[2:]:bz[k] for k in bz.files if k.startswith('A_')};m={k[9:]:bz[k] for k in bz.files if k.startswith('A_motion_')};s={k[7:]:bz[k] for k in bz.files if k.startswith('A_slow_')}
        else:d={k:rz[k] for k in rz.files};m={k[7:]:rz[k] for k in rz.files if k.startswith('motion_')};s={k[5:]:rz[k] for k in rz.files if k.startswith('slow_')}
        on=r['rear_on_s'];off=r['rear_disabled_s'];ref=dict(name=['A20_first','A20_repeat'][i],rear_on_s=on,rear_disabled_s=off,windows={k:a.summarize(d,m,s,r['config'],*v) for k,v in {'stationary15':(on-25,on-10),'moving15':(on+5,on+20),'post15':(off+10,off+25)}.items()})
        ref['order15'],_=order_analysis(d,m,on+5,on+20);ref['periodic15']=a.periodic(d,on+5,on+20)
        reference.append(ref);datasets.append((d,m,s,ref))
    for r in rows:
        n=r['name'];d={k[len(n)+1:]:v for k,v in arrays.items() if k.startswith(n+'_')};m={k[len(n)+8:]:v for k,v in arrays.items() if k.startswith(n+'_motion_')};s={k[len(n)+6:]:v for k,v in arrays.items() if k.startswith(n+'_slow_')};datasets.append((d,m,s,r))
    fig,axs=plt.subplots(5,4,figsize=(18,12),layout='constrained')
    for col,(d,m,s,r) in enumerate(datasets):
        on=r['rear_on_s'];off=r['rear_disabled_s'];valid=d['valid']&(d['t']>=on-15)&(d['t']<off+40)
        ids=np.flatnonzero(valid)[::3]
        for ax,y in zip(axs[:3,col],[d['observer_estimate_rad']*a.DEG,d['rate_filtered_rad_s']*a.DEG,d['wheel_rpm']]):ax.plot(d['t'][ids]-on,y[ids],lw=.6)
        mm=(m['flags'].astype(int)&67)==67;axs[3,col].plot(m['t'][mm]-on,m['rear_actual_rpm'][mm],lw=.6)
        sm=(s['slow_flags'].astype(int)&1)!=0;axs[4,col].plot(s['t'][sm]-on,s['slow_applied_rad'][sm]*a.DEG,lw=.8)
        for ax in axs[:,col]:ax.axvline(0,c='green',ls='--',lw=.7);ax.axvline(off-on,c='orange',ls='--',lw=.7);ax.axvspan(5,20,color='green',alpha=.07);ax.set_xlim(-15,85);ax.grid(alpha=.2)
        axs[0,col].set_title(r['name']);axs[-1,col].set_xlabel('Seconds after rear enabled')
    for ax,label in zip(axs[:,0],['Observer (deg)','LP8 rate (deg/s)','Flywheel (rpm)','Rear actual (shaft rpm)','Slow reference (deg)']):ax.set_ylabel(label)
    for panel in axs:
        yl=min(x.get_ylim()[0] for x in panel);yh=max(x.get_ylim()[1] for x in panel)
        for x in panel:x.set_ylim(yl,yh)
    fig.savefig(a.OUT/'speed_20_30_40.png',dpi=140);plt.close(fig)
    out=dict(records=rows,reference20=reference,excluded=excluded,
        notes='User confirmed 30 then 40 rpm, untouched/config unchanged. 40 rpm unplugged only after entire protocol; tail incomplete, observed operating intervals usable.',
        source_hashes={p.name:a.digest(p) for p in [a.OUT/'results.json',a.OUT/'audited_arrays.npz',a.OUT/'A_repeat_results.json',a.OUT/'A_repeat_arrays.npz']})
    (a.OUT/'speed30_40_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8');np.savez_compressed(a.OUT/'speed30_40_arrays.npz',**arrays)
    for r in reference+rows:
        w=r['windows']['moving15'];print(r['name'],json.dumps({k:w[k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','wheel_abs_p95_rpm','wheel_mean_rpm','rear_actual_rpm','slow_direct']}));print('ORDER',r['order15'])

if __name__=='__main__':main()
