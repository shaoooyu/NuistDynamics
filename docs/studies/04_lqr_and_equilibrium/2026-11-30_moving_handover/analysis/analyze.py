"""20 rpm moving handover comparison; no hardware or firmware changes."""
from pathlib import Path
import importlib.util,json,hashlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('stationary_analysis',ROOT/'experiments/2026-11-30_fast_profiles/analysis/analyze.py')
a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
FILES={'shadow':OUT.parent/'20261130_223054_139332_MOVE_shadow_20_a71d30.csv',
       'on':OUT.parent/'20261130_223412_543206_MOVE_on_20_a6cccf.csv'}

def detrend(y):
    x=np.arange(len(y),dtype=float)
    return y-np.polyval(np.polyfit(x,y,1),x)

def extended(d,lo,hi):
    v=a.metric(d,lo,hi);m=a.mask(d,lo,hi)
    for field in ('wheel_rpm','lqr_reference_rad','observer_estimate_rad'):
        y=d[field][m]*(180/np.pi if field.endswith('_rad') else 1)
        v[field+'_min_max']=[float(y.min()),float(y.max())]
        v[field+'_std']=float(y.std())
    v['wheel_rms_rpm']=a.rms(d['wheel_rpm'][m])
    v['wheel_abs_over100_fraction']=float(np.mean(abs(d['wheel_rpm'][m])>100))
    for field in ('wheel_rpm','torque_cmd_nm'):
        v[field+'_detrended_rms']=a.rms(detrend(d[field][m]))
    error=np.degrees(d['observer_estimate_rad'][m]-d['lqr_reference_rad'][m])
    v['control_error_mean_deg']=float(error.mean())
    v['control_error_std_deg']=float(error.std())
    v['control_error_detrended_rms_deg']=a.rms(detrend(error))
    return v

def flag_stats(data,t,lo,hi,mapping):
    m=(t>=lo)&(t<hi);f=data['flags'][m].astype(int)
    return {key:float(np.mean((f&bit)!=0)) for key,bit in mapping.items()}

def segments(t,yes):
    ids=np.flatnonzero(yes)
    if not len(ids):return []
    groups=np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)
    return [[float(t[g[0]]),float(t[g[-1]])] for g in groups]

def main():
    result={'runs':{},'confirmation':'User confirms shadow then on, unloaded, untouched, active rear stop, otherwise unchanged.',
            'units':'time seconds from first main tick; angles degrees in summary, radians in raw CSV',
            'limitations':'One run per mode; different duration and initial states; no independent-trial confidence interval.'}
    fig,axs=plt.subplots(5,2,figsize=(14,13),layout='constrained')
    for col,(name,p) in enumerate(FILES.items()):
        d=a.load(p);t=a.time(d);origin=d['tick'][0]
        aux={k:a.load(p.with_suffix('.'+k+'.csv')) for k in ('motion','fast','equilibrium','bias')}
        ts={k:a.time(v,origin) for k,v in aux.items()}
        mo=aux['motion'];mt=ts['motion'];enabled=(mo['flags'].astype(int)&8)!=0
        start=float(mt[np.flatnonzero(enabled)[0]])
        stop=float(mt[np.flatnonzero((mt>start)&~enabled)[0]])
        q=json.loads(p.with_suffix('.quality.json').read_text())
        v={'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'config':a.config(p),
           'duration_s':float(t[-1]),'rear_enable_s':start,'rear_disable_s':stop,'enabled_duration_s':stop-start,
           'quality':{k:q[k] for k in ('normal_end','metadata_complete','received_samples','sample_tick_gaps','max_sample_gap_ms','crc_errors','mcu_dropped')},
           'faults':sorted(set(map(int,d['faults']))),'audit':a.audit(p),'metrics':{}}
        assert v['audit']['passed']
        windows={'pre':(start-23,start-3),'moving_all':(start,stop),'moving_common':(start+5,start+20),
                 'moving_tail10':(stop-10,stop),'stop_transient':(stop,stop+10),
                 'post_10_40':(stop+10,stop+40),'post_last20':(t[-1]-20,t[-1])}
        for key,(lo,hi) in windows.items():v['metrics'][key]=extended(d,lo,hi)
        mm=(mt>=start+5)&(mt<stop);actual=mo['rear_actual_rpm'][mm]
        v['rear']={'target_unique':np.unique(mo['rear_target_rpm'][mm]).tolist(),
            'actual_mean':float(actual.mean()),'actual_std':float(actual.std()),'actual_min_max':[float(actual.min()),float(actual.max())],
            'age_ms_max':float(max(mo['rear_age_ms'][mm]))}
        f=aux['fast'];ft=ts['fast'];eq=aux['equilibrium'];et=ts['equilibrium']
        v['source_segments_s']=segments(et,(eq['flags'].astype(int)&2048)!=0)
        v['moving_flags']=flag_stats(f,ft,start,stop,{'ready':256,'shadow':512,'on':1024,'fallback':2048,'held':4096})
        v['moving_eq_flags']=flag_stats(eq,et,start,stop,{'source':2048,'moving_update':131072,'torque_guard':32768,'reserve':65536,'range':512,'slew':1024})
        v['cycle_mean_segments_s']=segments(ts['bias'],(aux['bias']['flags'].astype(int)&4)!=0)
        v['fast_applied_abs_peak_nm']=float(max(abs(f['applied_nm'])))
        for key,field,data,tt in [('candidate','moving_candidate_rad',f,ft),('actual_reference','lqr_reference_rad',d,t)]:
            m=(tt>=start+2)&(tt<stop)
            y=np.degrees(data[field][m])
            v[key+'_moving']={'first_deg':float(y[0]),'last_deg':float(y[-1]),'delta_deg':float(y[-1]-y[0]),'min_max_deg':[float(y.min()),float(y.max())]}
        v['moving_reference_rate_abs_peak_deg_s']=float(max(abs(np.degrees(f['moving_rate_rad_s'][(ft>=start)&(ft<stop)]))))
        # Descriptive periodicity only: short records, not causal plant ID.
        grid=np.arange(start+5,stop,.02);wave=np.interp(grid,t,d['wheel_rpm'])
        kernel=np.exp(-.5*(np.arange(-15,16)/5)**2);kernel/=kernel.sum()
        smooth=np.convolve(np.pad(wave,(15,15),mode='edge'),kernel,mode='valid')
        candidates=np.flatnonzero((smooth[1:-1]<smooth[:-2])&(smooth[1:-1]<=smooth[2:]))+1
        peaks=[]
        for i in sorted(candidates,key=lambda i:smooth[i]):
            left=smooth[max(0,i-100):i+1];right=smooth[i:min(len(smooth),i+101)]
            if min(left.max(),right.max())-smooth[i]>=100 and all(abs(i-j)>=150 for j in peaks):peaks.append(int(i))
        peaks=np.asarray(sorted(peaks),dtype=int)
        v['wheel_trough_times_s']=grid[peaks].tolist()
        v['wheel_trough_periods_s']=np.diff(grid[peaks]).tolist()
        # Time-based least squares avoids treating missing ticks as evenly spaced.
        mm=a.mask(d,start+5,start+20);tt=t[mm]-(start+5)
        for field in ('wheel_rpm','torque_cmd_nm'):
            yy=d[field][mm];xx=np.column_stack([np.ones(len(tt)),tt])
            coeff=np.linalg.lstsq(xx,yy,rcond=None)[0]
            v['metrics']['moving_common'][field+'_time_detrended_rms']=a.rms(yy-xx@coeff)
        ixpeak=np.flatnonzero(a.mask(d,start,stop))[np.argmax(abs(d['torque_cmd_nm'][a.mask(d,start,stop)]))]
        peak=float(t[ixpeak]);pm=a.mask(d,peak-.5,peak+.5)
        em=(et>=peak-.5)&(et<peak+.5);fm=(ft>=peak-.5)&(ft<peak+.5)
        v['moving_torque_peak_event']={'time_s':peak,'command_nm':float(d['torque_cmd_nm'][ixpeak]),
            'reference_span_deg':float(np.ptp(np.degrees(d['lqr_reference_rad'][pm]))),
            'observer_span_deg':float(np.ptp(np.degrees(d['observer_estimate_rad'][pm]))),
            'raw_roll_span_deg':float(np.ptp(np.degrees(d['roll_rad'][pm]))),
            'raw_rate_peak_deg_s':float(max(abs(np.degrees(d['rate_rad_s'][pm])))),
            'filtered_rate_peak_deg_s':float(max(abs(np.degrees(d['rate_filtered_rad_s'][pm])))),
            'main_max_gap_ms':float(max(np.diff(t[pm]))*1000),
            'fast_flags':np.unique(f['flags'][fm]).tolist(),
            'eq_flags':np.unique(eq['flags'][em]).tolist()}
        v['moving_blocks5s']=[extended(d,lo,lo+5) for lo in np.arange(start+5,stop-4.999,5)]
        # Only consecutive ticks establish a per-control-step reference change.
        dtick=np.diff(d['tick']);dr=np.degrees(np.diff(d['lqr_reference_rad']))
        for label,center in [('start',start),('stop',stop)]:
            m=(t[1:]>=center-1)&(t[1:]<center+5)&(dtick==1)
            v[label+'_max_reference_step_deg']=float(max(abs(dr[m])))
        v['stop_recovery']=a.recovery(d,stop,window=45)
        v['source_exit_steps']=[]
        for _,last in v['source_segments_s']:
            m=(t[1:]>=last-.2)&(t[1:]<last+.5)&(dtick==1)
            v['source_exit_steps'].append({'near_s':last,'max_reference_step_deg':float(max(abs(dr[m])))})
        ix=np.flatnonzero(a.mask(d,15,t[-1]))[::5]
        axs[0,col].plot(mt,mo['rear_actual_rpm'],label='Actual rear');axs[0,col].plot(mt,mo['rear_target_rpm'],alpha=.4,label='Retained target')
        axs[1,col].plot(t[ix],d['wheel_rpm'][ix])
        axs[2,col].plot(t[ix],np.degrees(d['observer_estimate_rad'][ix]),label='Observer')
        axs[2,col].plot(t[ix],np.degrees(d['lqr_reference_rad'][ix]),label='Applied reference')
        fm=(ft>=start)&(ft<stop)
        axs[2,col].plot(ft[fm],np.degrees(f['moving_candidate_rad'][fm])+v['config']['reference.trim_deg'],label='Moving candidate',linestyle='--')
        axs[3,col].plot(t[ix],d['torque_cmd_nm'][ix])
        axs[4,col].plot(t[ix],np.degrees(d['observer_estimate_rad'][ix]-d['lqr_reference_rad'][ix]))
        for row,label in enumerate(('Rear rpm','Reaction wheel rpm','Angle deg','Torque Nm','Control error deg')):
            ax=axs[row,col];ax.set_ylabel(label);ax.grid(alpha=.25);ax.axvspan(start,stop,color='orange',alpha=.1)
            ax.set_xlim(15,t[-1])
        axs[0,col].set_title(name.upper()+' moving reference, fast OFF');axs[0,col].legend();axs[2,col].legend()
        axs[4,col].set_xlabel('Seconds from capture')
        result['runs'][name]=v
    c0=result['runs']['shadow']['config'];c1=result['runs']['on']['config']
    result['config_differences']={k:[c0[k],c1[k]] for k in c0 if c0[k]!=c1[k]}
    dd=[]
    for name,p in FILES.items():
        d=a.load(p);tt=a.time(d)-result['runs'][name]['rear_enable_s'];grid=np.arange(5,20,.02)
        y=np.interp(grid,tt,d['wheel_rpm']);dd.append(detrend(y))
    result['aligned_detrended_wheel_correlation_5_20s']=float(np.corrcoef(dd)[0,1])
    for row in range(5):
        low=min(ax.get_ylim()[0] for ax in axs[row]);high=max(ax.get_ylim()[1] for ax in axs[row])
        for ax in axs[row]:ax.set_ylim(low,high)
    fig.savefig(OUT/'moving_overview.png',dpi=150);plt.close(fig)
    # Align both recordings to rear-output enable, use identical time interval.
    fig,axs=plt.subplots(3,1,figsize=(11,9),layout='constrained',sharex=True)
    for name,p in FILES.items():
        d=a.load(p);v=result['runs'][name];t=a.time(d)-v['rear_enable_s'];m=(t>=-10)&(t<=22)
        ids=np.flatnonzero(m)[::5]
        axs[0].plot(t[ids],d['wheel_rpm'][ids],label=name)
        axs[1].plot(t[ids],np.degrees(d['lqr_reference_rad'][ids])-v['metrics']['pre']['reference_mean_deg'],label=name)
        axs[2].plot(t[ids],np.degrees(d['observer_estimate_rad'][ids]-d['lqr_reference_rad'][ids]),label=name)
    for ax,label in zip(axs,('Reaction wheel rpm','Reference change deg','Control error deg')):
        ax.set_ylabel(label);ax.grid(alpha=.25);ax.legend();ax.axvline(0,color='gray',linestyle=':')
    axs[-1].set_xlabel('Seconds from rear output enabled')
    fig.savefig(OUT/'moving_aligned.png',dpi=150);plt.close(fig)
    (OUT/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    for name,v in result['runs'].items():
        print(name,'time',v['rear_enable_s'],v['rear_disable_s'],'rear',v['rear'])
        print('source',v['source_segments_s'],'flags',v['moving_flags'],'delta',v['actual_reference_moving'],'stop recovery',v['stop_recovery'])
        for key,z in v['metrics'].items():
            print(key,{k:round(z[k],5) for k in ('wheel_mean_rpm','wheel_abs_p95_rpm','wheel_peak_rpm','wheel_slope_rpm_s','control_error_rms_deg','torque_rms_nm','torque_peak_nm')})
    print('config differences',result['config_differences'])

if __name__=='__main__':main()
