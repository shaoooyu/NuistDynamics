"""A 20-rpm repeat; preserve previous two-run analysis and raw sources."""
import json
import numpy as np
import analyze_compare as a
from analyze_order_and_state import linear_fit
from analyze_deeper import holdout
import matplotlib.pyplot as plt


def main():
    paths=[p for p in sorted(a.EXP.glob('*_A_W3641_stop_on_next_*.csv')) if not any(p.name.endswith(x) for x in ['.motion.csv','.slow.csv','.events.csv'])]
    valid=[];excluded=[]
    for p in paths:
        q=a.read(p.with_suffix('.quality.json'));hs={x.name:a.digest(x) for x in sorted(a.EXP.glob(p.stem+'.*')) if x.is_file()}
        if q['received_samples']<1000 or not q['metadata_complete']:excluded.append(dict(file=p.name,quality=q,hashes=hs))
        else:valid.append((p,hs))
    assert len(valid)==1
    p,hs=valid[0];d,(m,s,e),meta,q,end,audit=a.load(p);c=meta.values
    events=[dict(time_s=float(t),event=int(ev),a=int(aa),b=int(bb),c=int(cc)) for t,ev,aa,bb,cc in zip(e['t'],e['event'],e['a'],e['b'],e['c']) if ev in (1,2,4,6)]
    on=next(x['time_s'] for x in events if x['event']==1 and x['b']&8)
    off=next(x['time_s'] for x in events if x['event']==1 and x['time_s']>on and not x['b']&8)
    ids=np.flatnonzero(d['valid']);bon=float(d['t'][ids[0]]);blast=float(d['t'][ids[-1]])
    windows={'stationary':(on-40,on-10),'moving':(on+5,on+35),'post_stop':(off+10,off+40),'late_post_stop':(off+30,min(off+60,blast-2)),
             'moving_all':(on+5,off-2),'post_all':(off+10,blast-2)}
    old=a.read(a.OUT/'results.json');oldz=np.load(a.OUT/'audited_arrays.npz')
    row=dict(name='A2',file=p.name,config=c,config_header=meta.header,quality=q,end=end,audit=audit,hashes=hs,events=events,
        balance_on_s=bon,balance_last_s=blast,rear_on_s=on,rear_disabled_s=off,duration_s=float(d['t'][-1]),
        main_missing_pct=100*q['unavailable_transmitted']/end['samples'],fault_values=np.unique(d['faults']).tolist(),
        config_diff_from_A={k:[old['records'][0]['config'][k],v] for k,v in c.items() if old['records'][0]['config'][k]!=v},
        windows={key:a.summarize(d,m,s,c,*v) for key,v in windows.items()},
        periodic={key:a.periodic(d,*windows[key]) for key in ['stationary','moving','post_stop']},
        moving_window_sensitivity=[a.summarize(d,m,s,c,on+shift,on+shift+30) for shift in [3,5,7]],
        full_valid=a.summarize(d,m,s,c,bon,blast+.001))
    lo,hi=windows['moving'];mask=d['valid']&(d['t']>=lo)&(d['t']<hi)
    tt,yy=a.feedback.bin_data(d,mask,[d['observer_estimate_rad']*a.DEG,d['rate_filtered_rad_s']*a.DEG,d['torque_cmd_nm']])
    fresh=(m['flags'].astype(int)&67)==67;mt=m['t'][fresh];mr=m['rear_actual_rpm'][fresh]
    phase=np.r_[0,np.cumsum(.5*(mr[1:]+mr[:-1])*np.diff(mt)/60*2*np.pi)];ip=np.interp(tt,mt,phase)
    co,pred,frac=linear_fit(tt,yy,ip,[.5,1,1.5,2]);ci,pi,vi=linear_fit(tt,yy,ip,[1,2,3,4])
    row['orders']=dict(half_integer_variance_fraction=frac.tolist(),integer_variance_fraction=vi.tolist(),
        half_integer_holdout=holdout(tt,yy,ip,[.5,1,1.5,2],lo+15),integer_holdout=holdout(tt,yy,ip,[1,2,3,4],lo+15),
        amplitudes={str(order):{name:float(np.hypot(co[2+2*j,k],co[3+2*j,k])) for k,name in enumerate(['angle_deg','q_deg_s','u_nominal_nm'])} for j,order in enumerate([.5,1,1.5,2])})
    row['states']={}
    for label,sl,sh in [('before_motion',on-5,on-1),('moving',lo,hi)]:
        mask=d['valid']&d['slow_usable']&(d['t']>=sl)&(d['t']<sh)
        row['states'][label]=dict(angle_mean_deg=float(np.mean(d['observer_estimate_rad'][mask])*a.DEG),raw_roll_mean_deg=float(np.mean(d['roll_rad'][mask])*a.DEG),slow_mean_deg=float(np.mean(d['slow_deg'][mask])),wheel_mean_rpm=float(np.mean(d['wheel_rpm'][mask])),observer_minus_raw_deg=float(np.mean(d['observer_estimate_rad'][mask]-d['roll_rad'][mask])*a.DEG))
    # Direct auxiliary slow-state verification at identical tick.
    ix=np.searchsorted(d['tick'],s['tick']);ok=ix<len(d['tick']);ix=np.clip(ix,0,len(d['tick'])-1)
    ok &= (d['tick'][ix]==s['tick'])&d['slow_usable'][ix]&((s['slow_flags'].astype(int)&1)!=0)
    row['slow_direct_crosscheck_max_deg']=float(np.max(abs(d['slow_deg'][ix[ok]]-s['slow_applied_rad'][ok]*a.DEG)))
    assert row['slow_direct_crosscheck_max_deg']<2e-6
    allrows=[old['records'][0],old['records'][1],row]
    fig,axs=plt.subplots(6,3,figsize=(17,14),layout='constrained')
    for col,rec in enumerate(allrows):
        if col<2:
            name=rec['name'];dd={k[len(name)+1:]:oldz[k] for k in oldz.files if k.startswith(name+'_')}
            mm={k[len(name)+8:]:oldz[k] for k in oldz.files if k.startswith(name+'_motion_')}
            ss={k[len(name)+6:]:oldz[k] for k in oldz.files if k.startswith(name+'_slow_')}
        else:dd,mm,ss=d,m,s
        pp=np.flatnonzero(dd['valid']&(dd['t']<rec['balance_last_s']-1))[::4];x=dd['t'][pp]-rec['rear_on_s']
        for ax,y in zip(axs[:4,col],[dd['observer_estimate_rad']*a.DEG,dd['rate_filtered_rad_s']*a.DEG,dd['torque_cmd_nm'],dd['wheel_rpm']]):ax.plot(x,y[pp],lw=.6)
        ff=(mm['flags'].astype(int)&67)==67;axs[4,col].plot(mm['t'][ff]-rec['rear_on_s'],mm['rear_actual_rpm'][ff],lw=.6)
        ff=(ss['slow_flags'].astype(int)&1)!=0;axs[5,col].plot(ss['t'][ff]-rec['rear_on_s'],ss['slow_applied_rad'][ff]*a.DEG,lw=.8)
        for ax in axs[:,col]:
            ax.axvline(0,c='green',ls='--',lw=.8);ax.axvline(rec['rear_disabled_s']-rec['rear_on_s'],c='orange',ls='--',lw=.8);ax.axvspan(5,35,color='green',alpha=.06);ax.grid(alpha=.2)
        axs[0,col].set_title(['A1: W=0.0036414','B: W=0.0031','A2: W=0.0036414 repeat'][col]);axs[-1,col].set_xlabel('Seconds relative to rear enabled')
    for ax,label in zip(axs[:,0],['Observer angle (deg)','LP8 rate (deg/s)','Command (nominal Nm)','Flywheel (rpm)','Rear actual (shaft rpm)','Slow reference (deg)']):ax.set_ylabel(label)
    # Equal ranges across conditions for meaningful visual comparison.
    for panel in axs:
        lo_y=min(ax.get_ylim()[0] for ax in panel);hi_y=max(ax.get_ylim()[1] for ax in panel)
        for ax in panel:
            ax.set_ylim(lo_y,hi_y)
            ax.set_xlim(-75,120)
    fig.savefig(a.OUT/'A_repeat_comparison.png',dpi=140);plt.close(fig)
    keys=['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','wheel_abs_p95_rpm']
    ratios={label:{k:row['windows']['moving'][k]/ref['windows']['moving'][k] for k in keys} for label,ref in [('A2_over_A1',old['records'][0]),('A2_over_B',old['records'][1])]}
    payload=dict(record=row,excluded=excluded,ratios=ratios,operation_notes='User confirms A20rpm repeat, untouched, unchanged configuration; rear disabled then balance continued.',source_hashes={p.name:a.digest(p) for p in [a.OUT/'results.json',a.OUT/'audited_arrays.npz',a.OUT/'order_and_state.json']})
    (a.OUT/'A_repeat_results.json').write_text(json.dumps(payload,indent=2,allow_nan=False),encoding='utf8')
    arrays=d.copy()
    for pre,aux in [('motion',m),('slow',s),('event',e)]:arrays.update({pre+'_'+k:v for k,v in aux.items()})
    np.savez_compressed(a.OUT/'A_repeat_arrays.npz',**arrays)
    print(json.dumps({k:row[k] for k in ['name','rear_on_s','rear_disabled_s','balance_last_s','config_diff_from_A','main_missing_pct','orders','states','periodic']},indent=2))
    print('WINDOWS',json.dumps({name:{k:w[k] for k in keys+['wheel_mean_rpm','rear_actual_rpm','slow_direct']} for name,w in row['windows'].items()},indent=2))
    print('RATIOS',json.dumps(ratios,indent=2))

if __name__=='__main__':main()
