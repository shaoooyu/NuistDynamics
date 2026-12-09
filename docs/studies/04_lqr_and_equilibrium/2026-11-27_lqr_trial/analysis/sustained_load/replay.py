"""Causal equilibrium-observer replay; diagnostics only, not closed-loop evidence."""
import hashlib,json,sys
import numpy as np
import study as s
from scipy.signal import lfilter
sys.path.insert(0,str(s.ROOT/'tools'))
from config_contract import ConfigMetadata

def filtered(t,x,valid,fc):
    out=np.full_like(x,np.nan);der=np.full_like(x,np.nan)
    # Regular 2 ms spans use the same recurrence in lfilter. Gaps use actual
    # elapsed time and hold the newly received sample across the missing span.
    breaks=np.r_[0,np.flatnonzero((np.abs(np.diff(t)-s.DT)>1e-7)|(valid[1:]!=valid[:-1]))+1,len(t)]
    prev=None
    for lo,hi in zip(breaks[:-1],breaks[1:]):
        if not valid[lo]:prev=None;continue
        dt=s.DT if lo==0 or prev is None else t[lo]-t[lo-1]
        old=x[lo].copy() if prev is None else prev.copy()
        a=-np.expm1(-2*np.pi*fc*dt);out[lo]=old+a*(x[lo]-old);der[lo]=(out[lo]-old)/dt
        if hi>lo+1:
            a=-np.expm1(-2*np.pi*fc*s.DT)
            out[lo+1:hi],_=lfilter([a],[1,-(1-a)],x[lo+1:hi],axis=0,zi=((1-a)*out[lo])[None,:])
            der[lo+1:hi]=(out[lo+1:hi]-out[lo:hi-1])/s.DT
        prev=out[hi-1].copy()
    return out,der

def stats(v):
    v=np.asarray(v);v=v[np.isfinite(v)]
    return dict(n=len(v),mean=float(np.mean(v)),std=float(np.std(v)),min=float(min(v)),max=float(max(v)),p05=float(np.quantile(v,.05)),p95=float(np.quantile(v,.95))) if len(v) else {}

def main():
    trial=s.read(s.BASE/'trial_results.json');initial={r['label']:r for r in trial['records'] if r['label']!='legacy'}
    sources=dict(initial)
    for label,file in [('p21_partial','p21_partial_results.json'),('p21_complete','p21_joint_results.json'),('p22','p22_joint_results.json')]:sources[label]=s.read(s.BASE/file)
    results=[];events=initial['impact']['events'];replay_plot={}
    ratios=s.models[:,1]/s.models[:,0];representatives=np.array([s.nom,s.models[np.argmin(ratios)],s.models[np.argmax(ratios)]])
    recent=np.array([s.nom.tolist()]+s.fit['members'])
    for name in ['shadow','on','impact','p21_partial','p21_complete','p22']:
        p=s.BASE/(name+'_arrays.npz');d=dict(np.load(p));t=(d['tick']-d['tick'][0])*s.DT
        valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['lqr_flags'].astype(int)&1)>0)
        x=np.column_stack([d['observer_estimate_rad'],d['rate_rad_s'],d['lqr_wheel_rad_s'],d['torque_cmd_nm']])
        source=sources[name];hashes=source.get('hashes',source.get('sha256',source.get('source_sha256',{})))
        assert hashlib.sha256((s.BASE.parent/source['source']).read_bytes()).hexdigest()==hashes['.csv']
        cfg=ConfigMetadata()
        for line in s.read((s.BASE.parent/source['source']).with_suffix('.config.json'))['metadata']:cfg.feed(line)
        trim=cfg.values['reference.trim_deg'];flags=d['slow_flags'].astype(int)
        base=dict(name=name,source=source['source'],csv_sha256=hashes['.csv'],npz_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),trim_deg=trim,
                  valid_samples=int(sum(valid)),gap_count=int(sum(np.diff(d['tick'])!=1)),max_gap_ms=float(max(np.diff(t))*1000))
        for fc in [.1,.2,.4]:
            lp,der=filtered(t,x,valid,fc)
            beta=lp[:,0,None]-der[:,1,None]*(representatives[:,1]/representatives[:,0])-der[:,2,None]*(representatives[:,2]/representatives[:,0])
            beta*=s.DEG;cmd=(lp[:,0]-s.nom[1]/s.nom[0]*der[:,1]-lp[:,3]/s.nom[0])*s.DEG
            recent_beta=(lp[:,0,None]-der[:,1,None]*(recent[:,1]/recent[:,0])-der[:,2,None]*(recent[:,2]/recent[:,0]))*s.DEG
            windows=[('quiet_30_75',30.,75.)]
            if name=='impact':windows.append(('quiet_final',260.,290.))
            active=valid&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
            if np.any(active):windows.append(('identification',float(t[active][0]),float(t[active][-1])))
            row=dict(**base,fc=fc,windows=[],events=[])
            for label,lo,hi in windows:
                mask=valid&(t>=lo)&(t<hi);z=beta[mask,0];tt=t[mask]
                if not len(z):continue
                detr=[]
                for start in np.arange(lo,hi-9.99,10):
                    m=mask&(t>=start)&(t<start+10)
                    if sum(m)>100:detr.extend(beta[m,0]-np.polyval(np.polyfit(t[m]-start,beta[m,0],1),t[m]-start))
                row['windows'].append(dict(label=label,start_s=lo,end_s=hi,beta_relative_trim_deg=stats(z-trim),beta_minus_applied_ref_deg=stats(z-d['lqr_reference_rad'][mask]*s.DEG),
                    detrended10s_std_deg=float(np.std(detr)),model_beta_spread_deg=stats(np.ptp(beta[mask],axis=1)),recent_model_beta_spread_deg=stats(np.ptp(recent_beta[mask],axis=1)),command_minus_momentum_deg=stats(cmd[mask]-z),
                    updating_fraction=float(np.mean((flags[mask]&4)>0)),motion_fraction=float(np.mean((flags[mask]&16)>0)),slew_fraction=float(np.mean((flags[mask]&256)>0)),range_fraction=float(np.mean((flags[mask]&128)>0)),
                    wheel_rpm=stats(d['wheel_rpm'][mask]),slow_applied_deg=stats(d['slow_applied_rad'][mask]*s.DEG)))
            if name=='impact':
                for e in events:
                    st=e['anchor_s'];pre=(t>=st-5)&(t<st-1)&valid;offset=float(np.median(beta[pre,0]));m=(t>=st)&(t<st+2)&valid;tail=(t>=st+2)&(t<st+5)&valid;enabled=tail&((flags&4)>0)
                    row['events'].append(dict(number=e['number'],anchor_s=st,beta_peak_delta_0_2_deg=float(max(abs(beta[m,0]-offset))),
                        beta_mean_delta_2_5_deg=float(np.mean(beta[tail,0]-offset)),enabled_delta_2_5_deg=stats(beta[enabled,0]-offset)))
            results.append(row)
            if name in ['on','impact']:
                ii=np.flatnonzero(valid)[::25];replay_plot[f'{name}_t']=t[ii];replay_plot[f'{name}_beta_fc{fc}']=beta[ii,0]-trim;replay_plot[f'{name}_ref']=d['slow_applied_rad'][ii]*s.DEG;replay_plot[f'{name}_wheel']=d['wheel_rpm'][ii]
        print(name,'done',flush=True)
    np.savez_compressed(s.OUT/'replay_traces.npz',**replay_plot)
    out=dict(records=results,representative_models=representatives.tolist(),method='Causal LP derivatives, actual tick times. No raw derivatives, no interpolation. Across missing samples the arriving measurement is held over the elapsed gap; maximum gap reported. Reset on invalid balance, seed LP from current values. No ground truth equilibrium: variability is NOT estimation accuracy. Replay is not closed-loop performance.')
    (s.OUT/'replay_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    # Recurrence implementation sanity check against an explicit irregular-time loop.
    tt=np.array([0,.002,.004,.010,.012,.014,.016]);xx=np.arange(28,dtype=float).reshape(7,4);vv=np.array([1,1,1,1,0,1,1],bool)
    yy,_=filtered(tt,xx,vv,.2);prev=None
    for i in range(len(tt)):
        if not vv[i]:prev=None;continue
        dt=.002 if prev is None else tt[i]-tt[i-1];prev=xx[i].copy() if prev is None else prev;prev+=(-np.expm1(-2*np.pi*.2*dt))*(xx[i]-prev);assert np.max(abs(prev-yy[i]))<1e-12
    print('Replay recurrence check PASS',flush=True)

if __name__=='__main__':main()
