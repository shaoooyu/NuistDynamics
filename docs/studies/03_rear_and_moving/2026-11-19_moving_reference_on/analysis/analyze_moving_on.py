"""Read-only source analysis of the two 2026-11-19 moving-reference trials.
Time is (MCU capture tick - 1)*2 ms. No interpolation over mode changes.
"""
from pathlib import Path
import sys, json, io, hashlib
import numpy as np
import pandas as pd

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
DATA=HERE.parent
sys.path.insert(0,str(ROOT/'tools'))
DEG=180/np.pi
RPM=30/np.pi

def read(path):
    d=pd.read_csv(path,comment='#')
    d['t']=(d.tick-1)*.002
    return d

def runs(t,v):
    v=np.asarray(v); t=np.asarray(t)
    ix=np.r_[0,np.flatnonzero(v[1:]!=v[:-1])+1,len(v)]
    return [dict(start=float(t[a]),end=float(t[b]) if b<len(t) else float(t[-1]+np.median(np.diff(t))),
                 value=int(v[a]),n=int(b-a)) for a,b in zip(ix[:-1],ix[1:])]

def load_all():
    result=[]
    for i,p in enumerate(sorted(DATA.glob('*ON*.csv'))):
        if p.stem.count('.') or p.suffix!='.csv': continue
        d=read(p); side={k:read(p.with_suffix('.'+k+'.csv')) for k in ('motion','slow','bias','events')}
        head=[]
        with p.open() as f:
            for line in f:
                if line.startswith('tick,'): break
                head.append(line.strip())
        result.append(dict(label=f'R{len(result)+1}',path=p,main=d,head=head,**side))
    return result

def probe(trials):
    for x in trials:
        d,m,s,b=[x[k] for k in ('main','motion','slow','bias')]
        print('\n',x['label'],x['path'].name,'duration',d.t.iloc[-1])
        print('CFG',[h for h in x['head'] if any(f'# cfg {k}' in h for k in ('dynamic.','slow.','reference.'))])
        print('MODES',runs(d.t,d['mode']))
        print('REAR ENABLE',runs(m.t,(m['flags'].to_numpy(int)&8)!=0))
        print('TARGET',runs(m.t,m.rear_target_rpm.fillna(-999)))
        print('BIAS VALID',runs(b.t,(b['flags'].to_numpy(int)&4)!=0))
        print('BIAS FLAGS',b['flags'].value_counts().to_dict())
        print('SLOW FLAGS',s.slow_flags.value_counts().to_dict())
        print('LIMIT RANGE deg',s.slow_applied_rad.min()*DEG,s.slow_applied_rad.max()*DEG)
        print('5S BLOCKS t/rpm/angle/qRMS/slowdeg/biasrpm/updates%/rear')
        for t in range(0,int(d.t.iloc[-1]),5):
            a=d[(d.t>=t)&(d.t<t+5)&(d['mode']==2)]
            z=s[(s.t>=t)&(s.t<t+5)]; bb=b[(b.t>=t)&(b.t<t+5)]
            mm=m[(m.t>=t)&(m.t<t+5)]
            if len(a)<20: continue
            print(t,*(round(float(v),3) for v in [a.wheel_rpm.mean(),a.observer_estimate_rad.mean()*DEG,
                np.sqrt(np.mean(a.rate_filtered_rad_s**2))*DEG,z.slow_applied_rad.mean()*DEG,
                bb.mean_rad_s.mean()*RPM,100*np.mean((bb['flags'].to_numpy(int)&8)!=0),mm.rear_actual_rpm.mean()]))

def overview(trials):
    sys.path.insert(0,str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(6,2,figsize=(15,15),sharex='col',layout='constrained')
    for j,x in enumerate(trials):
        d,m,s,b=[x[k] for k in ('main','motion','slow','bias')]
        a=d[(d['mode']==2)&((d.observer_flags.to_numpy(int)&1)!=0)].iloc[::5]
        axs[0,j].plot(m.t,m.rear_target_rpm,label='target',lw=1)
        axs[0,j].plot(m.t,m.rear_actual_rpm,label='actual',lw=.8)
        axs[1,j].plot(a.t,a.observer_estimate_rad*DEG,lw=.8)
        axs[2,j].plot(a.t,a.wheel_rpm,lw=.6,label='instantaneous')
        axs[2,j].plot(b.t,b.mean_rad_s*RPM,lw=1.5,label='two-turn mean')
        axs[3,j].plot(s.t,s.slow_applied_rad*DEG,label='applied',lw=1.4)
        axs[3,j].axhline(.2,color='grey',ls='--');axs[3,j].axhline(-.2,color='grey',ls='--')
        axs[4,j].plot(a.t,a.rate_filtered_rad_s*DEG,lw=.7)
        flags=b['flags'].to_numpy(int)
        axs[5,j].step(b.t,(flags&4)!=0,label='mean valid',where='post')
        axs[5,j].step(b.t,((flags&8)!=0)*.8,label='updating (0.8)',where='post')
        axs[5,j].step(b.t,((flags&131072)!=0)*.6,label='moving selected (0.6)',where='post')
        for ax in axs[:,j]:
            ax.grid(alpha=.25)
            ax.axvspan(118 if j==0 else 160,d.t.iloc[-1],color='grey',alpha=.15)
            if j==1: ax.axvspan(118.704,125,color='orange',alpha=.12)
        for row in (0,2,3,5): axs[row,j].legend(fontsize=8,loc='upper left')
        axs[0,j].set_title(x['label']+' - grey: excluded touch/end; orange: rear-stop transient')
        axs[5,j].set_xlabel('Time (s)')
    for ax,label in zip(axs[:,0],['Rear shaft rpm','Observer angle (deg)','Flywheel rpm','Slow reference (deg)','Filtered rate (deg/s)','State']): ax.set_ylabel(label)
    fig.savefig(HERE/'moving_on_diagnostics_20261119.png',dpi=150);plt.close(fig)

def audit(x):
    from debug_binary import CaptureDecoder
    sinks=[io.BytesIO() for _ in range(5)]
    decoder=CaptureDecoder(sinks[0],moving=True,motion_file=sinks[1],slow_file=sinks[2],event_file=sinks[3],bias_file=sinks[4])
    with x['path'].with_suffix('.bin').open('rb') as f:
        while chunk:=f.read(65536): decoder.feed(chunk)
    equality={}
    for name,sink in zip(('main','motion','slow','events','bias'),sinks):
        rec=pd.read_csv(io.BytesIO(sink.getvalue()),comment='#')
        original=x[name].drop(columns=['t'])
        equality[name]=bool(rec.equals(original))
        assert equality[name],name+' binary/CSV mismatch'
    q=decoder.quality()
    saved=json.loads(x['path'].with_suffix('.quality.json').read_text())
    for key,val in q.items(): assert saved[key]==val,(key,saved[key],val)
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in DATA.glob(x['path'].stem+'.*')}
    return dict(csv_binary_equal=equality,quality_equal=True,quality=q,end=decoder.end,hashes=hashes)

def time_weights(t,end,cap=.1):
    return np.minimum(np.diff(np.r_[t,end]),cap)

def stats(x,lo,hi):
    d,m,s,b=[x[k] for k in ('main','motion','slow','bias')]
    d=d[(d.t>=lo)&(d.t<hi)&(d['mode']==2)&(d.faults==0)].copy()
    m=m[(m.t>=lo)&(m.t<hi)].copy();s=s[(s.t>=lo)&(s.t<hi)&((s.slow_flags.to_numpy(int)&1)!=0)].copy()
    b=b[(b.t>=lo)&(b.t<hi)].copy()
    result=dict(window=[lo,hi],samples=len(d))
    if len(d)<10: return result
    def rms(v):return float(np.sqrt(np.mean(v*v)))
    def trend(t,y):
        t=np.asarray(t);y=np.asarray(y);fit=np.polyfit(t-t.mean(),y,1)
        return float(fit[0]),rms(y-np.polyval(fit,t-t.mean()))
    for col,unit,k in [('observer_estimate_rad','angle_deg',DEG),('wheel_rpm','wheel_rpm',1),('rate_filtered_rad_s','rate_deg_s',DEG),('torque_cmd_nm','torque_nm',1)]:
        a=d[col].to_numpy()*k
        result[unit]=dict(mean=float(a.mean()),rms=rms(a),detrended_rms=trend(d.t,a)[1],slope=trend(d.t,a)[0],min=float(a.min()),max=float(a.max()))
    result['max_tick_gap_ms']=float(d.tick.diff().max()*2)
    result['slow_deg_first_last']=[float(s.slow_applied_rad.iloc[0]*DEG),float(s.slow_applied_rad.iloc[-1]*DEG)]
    result['slow_update_pct']=float(np.mean((s.slow_flags.to_numpy(int)&4)!=0)*100)
    result['bias_flags_pct']={name:float(np.mean((b['flags'].to_numpy(int)&bit)!=0)*100) for name,bit in
        [('valid',4),('update',8),('rear_off',16),('rear_invalid',32),('range',64),('settling',128),('warmup',256),('guard',512),('tracking',524288),('selected',131072),('on',262144)]}
    result['bias_max_covered_turns']=float(b.covered_turns.max())
    result['bias_resets_change']=int(b.resets.iloc[-1]-b.resets.iloc[0])
    fresh=(m['flags'].to_numpy(int)&67)==67
    rpm=m.rear_actual_rpm[fresh].to_numpy()
    target=m.rear_target_rpm[fresh].to_numpy()
    error=np.abs(rpm-target)
    result['rear_rpm']=dict(mean=float(rpm.mean()),min=float(rpm.min()),max=float(rpm.max()),error_p95=float(np.quantile(error,.95)),fresh_pct=float(fresh.mean()*100),age_max_ms=int(m.rear_age_ms.max()))
    result['torque_clipped_pct']=float(np.mean((d.dynamic_flags.to_numpy(int)&16)!=0)*100)
    return result

def order_fit(x,lo,hi):
    d=x['main'];m=x['motion']
    d=d[(d.t>=lo)&(d.t<hi)&(d['mode']==2)].iloc[::5]
    mm=m[(m.t>=lo-.1)&(m.t<hi+.1)]
    mt=mm.t.to_numpy();rpm=mm.rear_actual_rpm.to_numpy()
    phase=np.r_[0,np.cumsum(.5*(rpm[1:]+rpm[:-1])*np.diff(mt)/60)]
    t=d.t.to_numpy();turn=np.interp(t,mt,phase)
    X=np.column_stack([np.ones(len(t)),t-t.mean()]+[a for order in (.5,1,1.5,2) for a in (np.sin(2*np.pi*order*turn),np.cos(2*np.pi*order*turn))])
    out={'window':[lo,hi],'shaft_turns':float(turn[-1]-turn[0]),'half_order_cycles':float((turn[-1]-turn[0])/2)}
    for col,k in [('observer_estimate_rad',DEG),('wheel_rpm',1),('rate_filtered_rad_s',DEG),('torque_cmd_nm',1)]:
        y=d[col].to_numpy()*k;coef=np.linalg.lstsq(X,y,rcond=None)[0]
        amp=np.hypot(coef[2::2],coef[3::2]);res=y-X@coef
        linear=np.column_stack([np.ones(len(t)),t-t.mean()]);yd=y-linear@np.linalg.lstsq(linear,y,rcond=None)[0]
        out[col]=dict(amplitudes=amp.tolist(),residual_rms=float(np.sqrt(np.mean(res**2))),explained_detrended=float(1-np.sum(res**2)/np.sum(yd**2)))
    return out

def phase_mean_and_gate_replay(x,start,end):
    """20 Hz rear, 500 Hz main resampled to20 Hz. Diagnostic replay only;
    cannot reproduce hidden between-snapshot rear errors or closed-loop changes.
    """
    m=x['motion'];d=x['main'];b=x['bias']
    m=m[(m.t>=start)&(m.t<end)].copy()
    t=m.t.to_numpy();r=m.rear_actual_rpm.to_numpy();target=m.rear_target_rpm.to_numpy()
    wheel=np.interp(t,d.t,d.wheel_rpm+d.rate_rad_s*RPM)
    q=np.interp(t,d.t,np.abs(d.rate_rad_s))*DEG
    angle_error=np.interp(t,d.t,np.abs(d.observer_estimate_rad-d.dynamic_roll_ref_rad))*DEG
    fresh=(m['flags'].to_numpy(int)&67)==67
    out={};curves={}
    for key,fraction,min_rpm in [('0.15',.15,15),('0.2',.2,15),('0.25',.25,15),('0.3',.3,15),
                                  ('phase_only',None,15),('phase_min10',None,10),('phase_min2',None,2)]:
        allowed=fresh&(r>=min_rpm)&(r<=60)&(q<=2)&(angle_error<=.75)&(t>=start+1)
        if fraction is not None: allowed &= np.abs(r-target)<=np.maximum(2,np.abs(target)*fraction)
        clean_start=0;phase=np.zeros(len(t));area=np.zeros(len(t));mean=np.full(len(t),np.nan)
        for i in range(1,len(t)):
            if not allowed[i] or not allowed[i-1] or t[i]-t[i-1]>.11:
                clean_start=i;continue
            dt=t[i]-t[i-1];phase[i]=phase[i-1]+.5*(r[i]+r[i-1])*dt/60
            area[i]=area[i-1]+.5*(wheel[i]+wheel[i-1])*dt
            if phase[i]-phase[clean_start]>=2:
                past=np.interp(phase[i]-2,phase[clean_start:i+1],t[clean_start:i+1])
                mean[i]=(area[i]-np.interp(past,t[clean_start:i+1],area[clean_start:i+1]))/(t[i]-past)
        spans=runs(t,allowed)
        good=np.isfinite(mean)
        out[key]=dict(eligible_pct=float(allowed.mean()*100),mean_available_pct=float(good.mean()*100),
            longest_eligible_s=max((r['end']-r['start'] for r in spans if r['value']),default=0),
            first_valid_s=float(t[np.flatnonzero(good)[0]]) if good.any() else None,
            valid_seconds=float(np.sum(time_weights(t,end,.05)[good])),
            mean_rpm_min=float(np.nanmin(mean)) if good.any() else None,
            mean_rpm_max=float(np.nanmax(mean)) if good.any() else None)
        curves[key]=(t,mean)
    return out,curves

def sensitivity(x,windows):
    out={}
    for name,(lo,hi) in windows.items():
        if not name.startswith('moving'): continue
        values=[]
        for trim in (0,.25,.5):
            st=stats(x,lo+trim,hi-trim)
            values.append(dict(window=[lo+trim,hi-trim],angle_rms_deg=st['angle_deg']['detrended_rms'],rate_rms_deg_s=st['rate_deg_s']['rms']))
        out[name]=values
    return out

def gate_figure(trials):
    sys.path.insert(0,str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(2,2,figsize=(12,6),sharex='col',layout='constrained')
    for j,(x,lo,hi) in enumerate(zip(trials,(79.596,88.266),(99.794,115.022))):
        m=x['motion'];b=x['bias'];m=m[(m.t>=lo)&(m.t<hi)];b=b[(b.t>=lo)&(b.t<hi)]
        axs[0,j].plot(m.t-lo,m.rear_actual_rpm,lw=1,color='#2166ac',label='actual rear rpm')
        axs[0,j].axhspan(17,23,color='green',alpha=.12,label='tracking acceptance 17-23')
        axs[0,j].axhline(15,color='#b2182b',ls='--',label='instantaneous minimum 15')
        axs[1,j].plot(b.t-lo,b.covered_turns,color='#2166ac',label='recorded history')
        axs[1,j].axhline(2,color='black',ls='--',label='required 2 turns')
        axs[1,j].set_ylim(0,2.2)
        axs[0,j].set_title(x['label']+' - 20 rpm stage')
        axs[1,j].set_xlabel('Seconds after rear start')
        for ax in axs[:,j]: ax.grid(alpha=.2);ax.legend(fontsize=8,loc='lower right' if ax==axs[0,j] else 'upper right')
    axs[0,0].set_ylabel('Rear shaft rpm');axs[1,0].set_ylabel('History (shaft turns)')
    fig.savefig(HERE/'gate_reset_diagnosis.png',dpi=150);plt.close(fig)

def analyze(trials):
    windows=[{'static':[50,75],'moving20':[87,99.5],'moving30':[104.5,112.8]},
             {'static':[60,85],'moving20':[96,114.5],'post_static':[125,160]}]
    phases=[{'20':[79.596,99.794],'30':[99.794,112.934],'20_return':[112.934,118]},
            {'20':[88.266,115.022],'30':[115.022,118.704]}]
    results={}
    for j,x in enumerate(trials):
        print('AUDIT',x['label'],flush=True)
        checked=audit(x)
        d=x['main'];b=x['bias'];s=x['slow'];m=x['motion']
        fl=b['flags'].to_numpy(int);admit=(fl&8)!=0
        valid_times=b.t[admit].to_numpy()
        rr=dict(source=x['path'].name,audit=checked,windows={k:stats(x,*v) for k,v in windows[j].items()},
            modes=runs(d.t,d['mode']),flags_counts={str(k):int(v) for k,v in b['flags'].value_counts().items()},
            actual_bias_update_samples=int(admit.sum()),actual_bias_update_snapshot_seconds=float(admit.sum()*.1),
            actual_bias_update_bounds=[float(valid_times[0]),float(valid_times[-1])] if len(valid_times) else None)
        rr['phases']={name:stats(x,*v) for name,v in phases[j].items()}
        rr['window_sensitivity']=sensitivity(x,windows[j])
        rr['order_fits']={name:order_fit(x,*v) for name,v in windows[j].items() if name.startswith('moving')}
        rr['gate_replay']={}
        for name,v in phases[j].items():
            replay,curves=phase_mean_and_gate_replay(x,*v);rr['gate_replay'][name]=replay
            tab=pd.DataFrame({'t':curves['phase_only'][0],**{k:v[1] for k,v in curves.items()}})
            tab.to_csv(HERE/f'{x["label"]}_{name}_gate_replay.csv',index=False)
        # Independent reconstruction of the applied slow reference from actual
        # total reference and instantaneous wheel trim (unsaturated samples).
        abswheel=d.wheel_rpm/RPM+d.rate_rad_s
        reconstructed=d.dynamic_roll_ref_rad+.0036414/112*abswheel+.00959931128
        joined=pd.merge(s[['tick','t','slow_applied_rad','slow_flags']],pd.DataFrame({'tick':d.tick,'reconstructed':reconstructed,'mode':d['mode']}),on='tick')
        joined=joined[(joined['mode']==2)&((joined.slow_flags.to_numpy(int)&1)!=0)]
        rr['slow_reference_reconstruction_max_error_deg']=float(np.max(np.abs(joined.reconstructed-joined.slow_applied_rad))*DEG)
        rr['slow_reference_reconstruction_abs_error_deg_p50_p95_p99']=np.quantile(np.abs(joined.reconstructed-joined.slow_applied_rad)*DEG,[.5,.95,.99]).tolist()
        rr['post_frozen_slow_values_deg']=np.unique(s.slow_applied_rad[(s.t>=125)&(s.t<160)].to_numpy()*DEG).tolist()
        sf=s.slow_flags.to_numpy(int)
        rr['sampled_slow_limit_count']=int(np.sum((sf&128)!=0))
        rr['moving_total_correction_deg']=float(s.slow_applied_rad[(s.t>=113)&(s.t<114)].iloc[0]*DEG-s.slow_applied_rad[(s.t>=90)&(s.t<91)].iloc[0]*DEG) if j==0 else 0
        results[x['label']]=rr
    def clean(v):
        if isinstance(v,dict): return {k:clean(a) for k,a in v.items()}
        if isinstance(v,list): return [clean(a) for a in v]
        if isinstance(v,float) and not np.isfinite(v): return None
        return v
    (HERE/'moving_on_results.json').write_text(json.dumps(clean(results),ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print('RESULTS',HERE/'moving_on_results.json',flush=True)

if __name__=='__main__':
    trials=load_all()
    if '--probe' in sys.argv: probe(trials)
    else:
        analyze(trials)
        if '--no-plot' not in sys.argv: overview(trials);gate_figure(trials)
