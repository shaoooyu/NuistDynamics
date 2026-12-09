"""D6 two-start record: separate episodes, shared-state dependence explicit."""
import json,re,sys
from pathlib import Path
import numpy as np
import pandas as pd
import analyze_good_30_40 as common
import analyze_30_repeats as repeats
import analyze_shadow30_compare as compare

HERE=Path(__file__).resolve().parent
DATA=HERE.parent
STEM='20261120_130030_609486_on_30_D6_317fe7'
DEG=180/np.pi

def episodes(x):
    e=x['events'];e=e[e.event==1]
    spans=[];start=None
    for _,v in e.iterrows():
        if int(v.b)&8:
            if start is None:start=float(v.t)
        elif start is not None:
            spans.append((start,float(v.t)));start=None
    assert start is None and len(spans)==2,spans
    return spans

def stats(x,lo,hi):return compare.get_window(x,lo,hi)

def analyze_episode(x,start,stop,label,next_start=None):
    d,p,s,b=[x[k] for k in ('main','periodic','slow','bias')]
    end=float(d.t.iloc[-1])
    windows={'pre20':[start-22,start-2], 'startup':[start,start+8],
        'whole':[start,stop], 'stable12':[start+12,stop-.2],
        'aligned_12_19':[start+12,start+19],
        'post5_25':[stop+5,stop+25], 'post_last15':[min(next_start or end,end)-15,min(next_start or end,end)]}
    for lo,hi in ((8,20),(12,20),(12,24),(16,32),(20,32)):
        if start+hi<stop:windows[f'aligned_{lo}_{hi}']=[start+lo,start+hi]
    a=common.part(d,start,stop)
    pp=common.part(p,start,stop)
    changes=pp[(pp.cycles.diff().fillna(0)!=0)|((pp['flags'].astype(int)&8).diff().fillna(0)!=0)]
    out=dict(label=label,start=start,stop=stop,duration=stop-start,
        windows={k:stats(x,*v) for k,v in windows.items()},
        orders={k:common.prior.order_fit(x,*v) for k,v in windows.items() if k.startswith('aligned') or k=='stable12'},
        cycles=compare.cycle_metrics(x,start,stop),
        transitions=changes[['t','cycles','prediction_error_ratio','flags']].to_dict('records'),
        mean_rate_diagnostic={})
    for k in ('aligned_12_19','stable12'):
        lo,hi=windows[k];v=common.part(d,lo,hi)
        out['mean_rate_diagnostic'][k]=dict(raw_mean_deg_s=float(v.rate_rad_s.mean()*DEG),
            filtered_mean_deg_s=float(v.rate_filtered_rad_s.mean()*DEG),
            observer_endpoint_deg_s=float((v.observer_estimate_rad.iloc[-1]-v.observer_estimate_rad.iloc[0])*DEG/(v.t.iloc[-1]-v.t.iloc[0])),
            correction_deg_s=float(v.observer_correction_rad.mean()*DEG/.002))
    out['blocks']=[dict(relative_start=lo,**stats(x,start+lo,min(start+lo+5,stop))) for lo in np.arange(0,stop-start-1,5)]
    out['reset_snapshots']=pp[(pp.cycles.diff()<0)][['t','cycles','flags']].to_dict('records')
    out['startup_rear_range']=[float(common.part(x['motion'],start,start+12).rear_actual_rpm.min()),float(common.part(x['motion'],start,start+12).rear_actual_rpm.max())]
    out['max_torque_nm']=float(abs(a.torque_cmd_nm).max())
    out['fault_samples']=int((a.faults!=0).sum())
    u=a.torque_cmd_nm-a.base_nm-a.applied_nm
    first=float(a.t[abs(u)>1e-7].min())
    out['unactuated_pre4']=stats(x,first-4,first)
    out['missing_episode_ticks']=round((stop-start)/.002)-len(a)
    return out

def plot(x,results):
    sys.path.insert(0,str(common.ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d=x['main'];bal=d[d['mode']==2];m,p,s,b=[x[k] for k in ('motion','periodic','slow','bias')]
    fig,axs=plt.subplots(7,1,figsize=(14,17),sharex=True,layout='constrained')
    axs[0].plot(m.t,m.rear_actual_rpm,lw=.7,label='Measured');axs[0].plot(m.t,m.rear_target_rpm.where((m['flags'].astype(int)&8)!=0),lw=1,label='Enabled target')
    a=bal.iloc[::5]
    axs[1].plot(a.t,a.observer_estimate_rad*DEG,lw=.7)
    axs[2].plot(a.t,a.wheel_rpm,lw=.7,label='Instantaneous')
    axs[2].plot(b.t,b.mean_rad_s.where((b['flags'].astype(int)&4)!=0)*30/np.pi,lw=1.5,label='Two-turn mean')
    axs[3].plot(s.t,s.slow_applied_rad*DEG)
    for lim in (-.2,.2):axs[3].axhline(lim,color='grey',ls=':')
    axs[4].plot(a.t,a.rate_filtered_rad_s*DEG,lw=.7)
    u=bal.torque_cmd_nm-bal.base_nm-bal.applied_nm
    axs[5].plot(bal.t,u*1000,lw=.6)
    axs[6].plot(p.t,p.prediction_error_ratio,label='Validation RMSE')
    axs[6].step(p.t,(p['flags'].astype(int)&8)!=0,where='post',label='Ready')
    axs[6].axhline(.75,color='grey',ls=':')
    for ax,lab in zip(axs,['Rear shaft rpm','Observer (deg)','Flywheel rpm','Slow reference (deg)','Filtered rate (deg/s)','Periodic (mNm)','Validation / ready']):
        ax.set_ylabel(lab);ax.grid(alpha=.25)
        for ep,color in zip(results,('orange','blue')):
            ax.axvspan(ep['start'],ep['stop'],color=color,alpha=.08)
            ax.axvline(ep['start'],color='grey',ls='--',lw=.7);ax.axvline(ep['stop'],color='grey',ls='--',lw=.7)
    for i in (0,2,6):axs[i].legend(fontsize=8)
    axs[0].set_title('Damping 6: two starts in one balancing session (shared slow-reference state)')
    axs[-1].set_xlabel('Capture time (s)')
    fig.savefig(HERE/'d6_two_starts_diagnostics.png',dpi=140);plt.close(fig)

def main():
    x=common.load(DATA/(STEM+'.csv'));spans=episodes(x)
    audit=common.audit(x)
    res=[analyze_episode(x,s,e,f'D6-{i+1}',spans[i+1][0] if i+1<len(spans) else None) for i,(s,e) in enumerate(spans)]
    old=json.loads((HERE/'shadow30_compare_results.json').read_text(encoding='utf-8'))
    cfg=json.loads(x['path'].with_suffix('.config.json').read_text())
    now=dict(re.findall(r'# cfg (\S+)=(\S+)',' '.join(cfg['metadata'])))
    before=dict(re.findall(r'# cfg (\S+)=(\S+)',' '.join(old['trials'][1]['config']['metadata'])))
    diff={k:dict(old=before[k],new=now[k]) for k in before if before[k]!=now[k]}
    assert set(diff)=={'periodic.damping'}
    contrasts={}
    preact={}
    for oldres in old['trials']:
        ox=common.load(DATA/oldres['file']);os=oldres['start']
        if oldres['label'] in ('R30-A','R30-B'):
            first=oldres['periodic']['moving_all']['first_nonzero']
            preact[oldres['label']]=stats(ox,first-4,first)
        contrasts[oldres['label']]={}
        for key,lo,hi in [('aligned_12_19',12,19),('aligned_12_24',12,24),('aligned_16_32',16,32),('aligned_20_32',20,32)]:
            if os+hi>=oldres['stop']:continue
            v=stats(ox,os+lo,os+hi)
            contrasts[oldres['label']][key]=v
    ratios=[]
    for ep in res:
        for key in ('aligned_12_19','aligned_12_20','aligned_12_24','aligned_16_32','aligned_20_32'):
            if key not in ep['windows']:continue
            for label,rows in contrasts.items():
                if key not in rows:continue
                a=ep['windows'][key];b=rows[key]
                ratios.append(dict(episode=ep['label'],reference=label,window=key,
                    angle_pct=100*(a['angle_deg']['detrended_rms']/b['angle_deg']['detrended_rms']-1),
                    rate_pct=100*(a['rate_deg_s']['rms']/b['rate_deg_s']['rms']-1),
                    rate_ac_pct=100*(a['rate_ac_rms_deg_s']/b['rate_ac_rms_deg_s']-1),
                    torque_pct=100*(a['torque_nm']['rms']/b['torque_nm']['rms']-1)))
    d=x['main'];p=x['periodic'];bal=d[d['mode']==2]
    merged=bal[['tick','torque_cmd_nm','base_nm','applied_nm']].merge(p[['tick','applied_nm']],on='tick',suffixes=('_ident','_periodic'))
    output=dict(source=STEM,config_diff_from_D3=diff,audit=audit,episodes=res,comparators=contrasts,ratios=ratios,
        comparator_unactuated_pre4=preact,
        periodic_same_tick_error_nm=float(abs(merged.torque_cmd_nm-merged.base_nm-merged.applied_nm_ident-merged.applied_nm_periodic).max()),
        slow_limit_spans=common.prior.runs(x['slow'].t,(x['slow'].slow_flags.astype(int)&128)!=0),
        quality=json.loads(x['path'].with_suffix('.quality.json').read_text()))
    output['stop_checks']=[]
    for i,(_,stop) in enumerate(spans):
        end=spans[i+1][0] if i+1<len(spans) else float(d.t.iloc[-1])+.002
        v=common.part(bal,stop,end);pp=common.part(p,stop,end)
        output['stop_checks'].append(dict(window=[stop,end],
            max_added_nm=float(abs(v.torque_cmd_nm-v.base_nm-v.applied_nm).max()),
            periodic_valid_snapshots=int(((pp['flags'].astype(int)&4)!=0).sum())))
    (HERE/'d6_two_starts_results.json').write_text(json.dumps(repeats.clean(output),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    pd.DataFrame([dict(label=r['label'],**v) for r in res for v in r['cycles']]).to_csv(HERE/'d6_two_starts_cycles.csv',index=False)
    plot(x,res)
    print(json.dumps(repeats.clean(output['ratios']),indent=2))

if __name__=='__main__':main()
