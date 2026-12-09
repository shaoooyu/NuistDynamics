"""P2 stationary / moving-reference ON handover, measured 20 and 30 rpm."""
from pathlib import Path
import importlib.util,json,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('previous_moving',ROOT/'experiments/2026-11-30_moving_handover/analysis/analyze.py')
prev=importlib.util.module_from_spec(spec);spec.loader.exec_module(prev);a=prev.a
FILES={'20':OUT.parent/'20261130_225037_613433_P2_MOVE_on_20_twice_50d29b.csv',
       '30':OUT.parent/'20261130_225437_205854_P2_MOVE_on_30_twice_076a59.csv'}

def metric(d,lo,hi):
    v=prev.extended(d,lo,hi);m=a.mask(d,lo,hi);tt=a.time(d)[m];xx=np.column_stack([np.ones(len(tt)),tt-tt[0]])
    for field in ('wheel_rpm','torque_cmd_nm'):
        yy=d[field][m];v[field+'_time_detrended_rms']=a.rms(yy-xx@np.linalg.lstsq(xx,yy,rcond=None)[0])
    return v

def fit_periodic(d,motion,origin,start,stop,delay=5):
    lo=start+delay;hi=stop-.3;tt=np.arange(lo,hi,.02);ts=a.time(d)
    yy=np.interp(tt,ts,d['wheel_rpm']);mt=a.time(motion,origin)
    speed=abs(motion['rear_actual_rpm']);turns=np.r_[0,np.cumsum(.5*(speed[1:]+speed[:-1])*np.diff(mt)/60)]
    phase=2*np.pi*np.interp(tt,mt,turns);linear=np.column_stack([np.ones(len(tt)),tt-tt[0]])
    base=yy-linear@np.linalg.lstsq(linear,yy,rcond=None)[0];base_sse=float(base@base)
    out={'window_s':[lo,hi],'duration_s':hi-lo,'speed_mean_abs_rpm':float(np.mean(np.interp(tt,mt,speed))),'trend_removed_rms':a.rms(base)}
    for label,grid,axis in [('order',np.arange(.25,1.501,.0025),phase),('frequency',np.arange(.05,.801,.001),2*np.pi*(tt-tt[0]))]:
        loss=[];amps=[]
        for x in grid:
            design=np.column_stack([linear,np.sin(x*axis),np.cos(x*axis)])
            coeff=np.linalg.lstsq(design,yy,rcond=None)[0];err=yy-design@coeff
            loss.append(float(err@err));amps.append(float(np.hypot(*coeff[-2:])))
        best=int(np.argmin(loss));near=grid[np.asarray(loss)<=min(loss)*1.10]
        out[label]={'best':float(grid[best]),'amplitude_rpm':amps[best],'residual_rms':float(np.sqrt(loss[best]/len(tt))),
                    'detrended_variance_explained':float(1-loss[best]/base_sse),'sse_within10pct_best_range':[float(near.min()),float(near.max())]}
    # Fixed half rear-shaft order: descriptive phase-associated component.
    xx=np.column_stack([linear,np.sin(.5*phase),np.cos(.5*phase),np.sin(phase),np.cos(phase)])
    cf=np.linalg.lstsq(xx,yy,rcond=None)[0];err=yy-xx@cf
    out['fixed_half_and_full_order']={'half_amplitude_rpm':float(np.hypot(*cf[2:4])),'full_amplitude_rpm':float(np.hypot(*cf[4:6])),
       'detrended_variance_explained':float(1-err@err/base_sse),'residual_rms':a.rms(err)}
    return out

def main():
    old=json.loads((ROOT/'experiments/2026-11-30_moving_handover/analysis/metrics.json').read_text())
    result={'confirmation':'User confirms 20 then 30 rpm, unloaded, untouched, active rear stop, unchanged mechanical/other configuration.',
            'runs':{},'method':'Observed peaks, observed 5s recovery dwell; time-aligned telemetry; periodic fits are descriptive, not plant identification.'}
    fig,axs=plt.subplots(6,2,figsize=(14,15),layout='constrained')
    for col,(name,p) in enumerate(FILES.items()):
        d=a.load(p);t=a.time(d);origin=d['tick'][0]
        aux={k:a.load(p.with_suffix('.'+k+'.csv')) for k in ('motion','fast','equilibrium','bias')}
        ts={k:a.time(v,origin) for k,v in aux.items()};mo=aux['motion'];mt=ts['motion'];f=aux['fast'];ft=ts['fast'];eq=aux['equilibrium'];et=ts['equilibrium']
        enabled=(mo['flags'].astype(int)&8)!=0
        edges=np.flatnonzero(np.diff(np.r_[False,enabled,False].astype(int)))
        bouts=[(float(mt[edges[i]]),float(mt[min(edges[i+1],len(mt)-1)])) for i in range(0,len(edges),2)]
        assert len(bouts)==1,'Handle multiple actual bouts separately before proceeding'
        start,stop=bouts[0]
        q=json.loads(p.with_suffix('.quality.json').read_text());c=a.config(p)
        v={'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'config':c,'duration_s':float(t[-1]),
           'quality':{k:q[k] for k in ('normal_end','metadata_complete','received_samples','sample_tick_gaps','max_sample_gap_ms','crc_errors')},
           'rear_bouts_s':bouts,'moving_duration_s':stop-start,'faults':np.unique(d['faults']).tolist(),'audit':a.audit(p),'metrics':{},
           'differences_from_previous_fast_off_on':{k:[old['runs']['on']['config'][k],c[k]] for k in c if old['runs']['on']['config'][k]!=c[k]}}
        assert v['audit']['passed']
        ids=np.flatnonzero((d['mode']==2)&((d['lqr_flags'].astype(int)&8)!=0))
        groups=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1) if len(ids) else []
        v['clip_segments']=[{'start_s':float(t[g[0]]),'last_s':float(t[g[-1]]),'samples':len(g),'sample_occupancy_s':len(g)*.002} for g in groups]
        balance_start=float(t[np.flatnonzero(d['mode']==2)[0]])
        v['balance_start_s']=balance_start;v['startup']=metric(d,balance_start,balance_start+10)
        v['startup_recovery']=a.recovery(d,balance_start)
        windows={'pre':(start-23,start-3),'moving_all':(start,stop),'moving_common_5_15':(start+5,start+15),
          'moving_tail10':(stop-10,stop),'stop_transient':(stop,stop+10),'post_10_40':(stop+10,stop+40),'post_last20':(t[-1]-20,t[-1])}
        for k,(lo,hi) in windows.items():v['metrics'][k]=metric(d,lo,hi)
        v['moving_blocks5']= [metric(d,s,s+5) for s in np.arange(start+5,stop-4.999,5)]
        mm=(mt>=start+3)&(mt<stop)
        v['rear']={'target':np.unique(mo['rear_target_rpm'][mm]).tolist(),'mean':float(np.mean(mo['rear_actual_rpm'][mm])),
                   'std':float(np.std(mo['rear_actual_rpm'][mm])),'min_max':[float(min(mo['rear_actual_rpm'][mm])),float(max(mo['rear_actual_rpm'][mm]))],
                   'feedback_age_max_ms':float(max(mo['rear_age_ms'][mm]))}
        selected=(f['flags'].astype(int)&64)!=0
        si=np.flatnonzero(selected)[0];ei=np.flatnonzero((ft>ft[si])&~selected)[0]
        zero=np.flatnonzero((ft>=ft[si])&(f['blend']<=1e-6))[0]
        one=np.flatnonzero((ft>=ft[ei])&(f['blend']>=1-1e-6))[0]
        active=(ft>=ft[zero])&(ft<ft[ei])
        v['handover']={'source_first_observed_s':float(ft[si]),'source_off_first_observed_s':float(ft[ei]),
            'blend_zero_first_observed_s':float(ft[zero]),'blend_one_after_stop_first_observed_s':float(ft[one]),
            'fade_out_observed_s':float(ft[zero]-ft[si]),'fade_in_observed_s':float(ft[one]-ft[ei]),
            'first_zero_bracket_s':[float(ft[zero-1]),float(ft[zero])],'first_one_bracket_s':[float(ft[one-1]),float(ft[one])],
            'moving_fast_abs_peak_after_fade_nm':float(max(abs(f['applied_nm'][active]))),
            'moving_flags':prev.flag_stats(f,ft,start,stop,{'ready':256,'on':1024,'fallback':2048,'held':4096})}
        for label,center in [('start',start),('stop',stop),('source_off',float(ft[ei]))]:
            steps=np.degrees(np.diff(d['lqr_reference_rad']));m=(t[1:]>=center-1)&(t[1:]<center+5)&(np.diff(d['tick'])==1)
            v['handover'][label+'_max_reference_step_deg']=float(max(abs(steps[m])))
        v['stop_recovery']=a.recovery(d,stop,window=45)
        v['reference_moving_delta_deg']=float(np.degrees(d['lqr_reference_rad'][np.flatnonzero(t<stop)[-1]]-d['lqr_reference_rad'][np.flatnonzero(t>=start)[0]]))
        # Same-tick independent check of recorded applied fast target.
        lookup={int(x):i for i,x in enumerate(d['tick'])};errors=[];fade_errors=[];gain_errors=[]
        for i,tick in enumerate(f['tick']):
            j=lookup.get(int(tick))
            if j is None or d['mode'][j]!=2 or not int(f['flags'][i])&4:continue
            base=.9624025050933873*d['lqr_previous_nm'][j]+4.814332377644679*(d['observer_estimate_rad'][j]-d['lqr_reference_rad'][j])+1.1485699847787554*d['rate_filtered_rad_s'][j]+.00014253052374603898*1.5*d['lqr_wheel_rad_s'][j]
            err=abs((d['lqr_raw_nm'][j]-base)/(1-.9624025050933873)-f['applied_nm'][i]);errors.append(err)
            if 0<f['blend'][i]<1:fade_errors.append(err)
            gain_errors.append(abs(f['applied_nm'][i]-f['blend'][i]*np.clip(.85*59.9354934*(d['lqr_reference_rad'][j]-f['beta_rad'][i]),-.60,.60)))
        v['fast_audit']={'pairs':len(errors),'max_error_nm':float(max(errors)),'fade_pairs':len(fade_errors),
                         'fade_max_error_nm':float(max(fade_errors)),'gain_formula_max_error_nm':float(max(gain_errors))}
        assert max(errors)<1e-5 and max(gain_errors)<1e-5
        v['periodic']=fit_periodic(d,mo,origin,start,stop)
        v['periodic_start3_sensitivity']=fit_periodic(d,mo,origin,start,stop,delay=3)
        bm=(t>=start)&(t<stop)&(d['mode']==2);peak_id=np.flatnonzero(bm)[np.argmax(abs(d['torque_cmd_nm'][bm]))]
        v['moving_peak_time_s']=float(t[peak_id])
        result['runs'][name]=v
        ids=np.flatnonzero(a.mask(d,15,t[-1]))[::5]
        axs[0,col].plot(mt,mo['rear_actual_rpm']);axs[1,col].plot(t[ids],d['wheel_rpm'][ids])
        axs[2,col].plot(t[ids],np.degrees(d['observer_estimate_rad'][ids]),label='Observer');axs[2,col].plot(t[ids],np.degrees(d['lqr_reference_rad'][ids]),label='Reference');axs[2,col].legend()
        axs[3,col].plot(t[ids],d['torque_cmd_nm'][ids]);axs[3,col].plot(ft,f['applied_nm'],label='Fast target',alpha=.6);axs[3,col].legend()
        axs[4,col].plot(ft,f['blend']);axs[5,col].plot(t[ids],np.degrees(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids]))
        for row,label in enumerate(('Rear rpm','Flywheel rpm','Angle deg','Torque Nm','Fast blend','Control error deg')):
            ax=axs[row,col];ax.set_ylabel(label);ax.grid(alpha=.25);ax.axvspan(start,stop,color='orange',alpha=.1);ax.set_xlim(15,t[-1])
        axs[0,col].set_title(name+' rpm, P2 + moving ON');axs[-1,col].set_xlabel('Seconds from capture')
    for row in range(6):
        lo=min(ax.get_ylim()[0] for ax in axs[row]);hi=max(ax.get_ylim()[1] for ax in axs[row])
        for ax in axs[row]:ax.set_ylim(lo,hi)
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
    fig,axs=plt.subplots(3,2,figsize=(12,8),layout='constrained')
    for col,(name,p) in enumerate(FILES.items()):
        d=a.load(p);t=a.time(d);v=result['runs'][name];lo=v['balance_start_s'];m=a.mask(d,lo,lo+10)
        axs[0,col].plot(t[m]-lo,d['wheel_rpm'][m]);axs[1,col].plot(t[m]-lo,d['torque_cmd_nm'][m]);axs[1,col].axhline(1.6,color='red',ls='--')
        f=a.load(p.with_suffix('.fast.csv'));ft=a.time(f,d['tick'][0]);fm=(ft>=lo)&(ft<lo+10)
        axs[2,col].plot(ft[fm]-lo,f['blend'][fm],label='blend');axs[2,col].plot(ft[fm]-lo,f['applied_nm'][fm],label='Fast Nm');axs[2,col].legend()
        for row,label in enumerate(('Flywheel rpm','Command Nm','Blend / target')):axs[row,col].set_ylabel(label);axs[row,col].grid(alpha=.2)
        axs[0,col].set_title(name+' rpm run: balance startup, rear OFF');axs[2,col].set_xlabel('Seconds after balance starts')
    fig.savefig(OUT/'startup.png',dpi=140);plt.close(fig)
    # Historical fast-OFF moving-ON: same short window as new 20/30.
    p=Path(old['runs']['on']['path']);d=a.load(p);start=old['runs']['on']['rear_enable_s']
    result['previous_fast_off_20_common_5_15']=metric(d,start+5,start+15)
    result['config_difference_20_30']={k:[result['runs']['20']['config'][k],result['runs']['30']['config'][k]] for k in result['runs']['20']['config'] if result['runs']['20']['config'][k]!=result['runs']['30']['config'][k]}
    (OUT/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    for name,v in result['runs'].items():
        print(name,'bouts',v['rear_bouts_s'],'duration',v['moving_duration_s'],'config_diff',v['differences_from_previous_fast_off_on'])
        print('handover',v['handover'],'recovery',v['stop_recovery'],'periodic',v['periodic'])
        for k,m in v['metrics'].items():print(k,{z:round(m[z],5) for z in ('wheel_mean_rpm','wheel_peak_rpm','wheel_abs_p95_rpm','wheel_rpm_time_detrended_rms','control_error_rms_deg','torque_rms_nm','torque_peak_nm','reference_mean_deg')})

if __name__=='__main__':main()
