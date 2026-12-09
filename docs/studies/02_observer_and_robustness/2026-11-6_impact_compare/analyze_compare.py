"""Offline hand-push comparison. Preserve sources; audit lossy schema5 explicitly."""
from pathlib import Path
import sys, io, json, hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
sys.path.insert(0,str(ROOT/'tools'))
sys.path.append(str(ROOT/'build/research_deps'))
from debug_binary import CaptureDecoder
from analyze_dynamic_feedback import audit_arrays
from config_contract import ConfigMetadata
from scipy.signal import welch
from scipy.optimize import least_squares
OUT=BASE/'analysis'
OUT.mkdir(exist_ok=True)
DEG=180/np.pi

def bins(t,values,width=.02,phase=0):
    ids=np.floor((t-phase)/width).astype(int); ids-=ids.min()
    count=np.bincount(ids); good=count>0
    return np.bincount(ids,weights=t)[good]/count[good],{k:np.bincount(ids,weights=v)[good]/count[good] for k,v in values.items()}

def recovery(t,y,q,onset,peak,baseline,band=.05,rb=.3,hold=2):
    good=(abs(y-baseline)<=band)&(abs(q)<=rb)
    for i in np.flatnonzero(good&(t>=peak)&(t<onset+8)):
        j=np.searchsorted(t,t[i]+hold-.005)
        if j<len(t) and good[i:j+1].all() and np.max(np.diff(t[i:j+1]),initial=0)<.035:
            return float(t[i]-onset)
    return None

def fit_ring(t,y,start):
    mask=(t>=start)&(t<6); x=t[mask]-start; z=y[mask]
    def residual(p,full=False):
        decay,f=p; env=np.exp(-decay*x)
        a=np.column_stack([np.ones(len(x)),x,env*np.cos(2*np.pi*f*x),env*np.sin(2*np.pi*f*x)])
        beta=np.linalg.lstsq(a,z,rcond=None)[0]; e=a@beta-z
        return (e,beta) if full else e
    best=min((least_squares(residual,[d,f],bounds=([.05,.2],[4,1.3])) for d,f in [(1,.55),(.5,.7),(2,.4)]),key=lambda r:sum(r.fun**2))
    e,beta=residual(best.x,True); decay,f=best.x
    return dict(start_s=start,frequency_hz=float(f),decay_per_s=float(decay),zeta=float(decay/np.hypot(decay,2*np.pi*f)),rmse_deg=float(np.sqrt(np.mean(e*e))),r2=float(1-np.var(e)/np.var(z)),drift_deg_s=float(beta[1]))

def event_metrics(d,t,valid,bracket,number):
    angle=d['roll_rad']*DEG; q=d['rate_filtered_rad_s']*DEG
    lo=bracket['start']-1; hi=bracket['start']+.5
    onset=float(t[np.flatnonzero(valid&(t>=lo)&(t<hi)&(abs(q)>=.6))[0]])
    pre=valid&(t>=onset-2)&(t<onset-.5)
    baseline=float(np.median(angle[pre])); rpm0=float(np.median(d['wheel_rpm'][pre]))
    bt,b=bins(t[valid],dict(theta=angle[valid],q=q[valid]))
    sign=int(np.sign(q[np.flatnonzero(t>=onset)[0]]))
    i1s=np.flatnonzero((bt>=onset)&(bt<onset+.8));i1=i1s[np.argmax(sign*(b['theta'][i1s]-baseline))]
    i2s=np.flatnonzero((bt>=bt[i1]+.1)&(bt<onset+2.8));i2=i2s[np.argmax(-sign*(b['theta'][i2s]-baseline))]
    p1=abs(b['theta'][i1]-baseline); p2=abs(b['theta'][i2]-baseline)
    m=valid&(t>=onset-.1)&(t<onset+8); rec={}
    for band,rb,hold in [(.05,.3,1),(.05,.3,2),(.05,.3,3),(.1,.3,2),(.03,.3,2),(.05,.2,2)]:
        rec[f'angle{band:g}_rate{rb:g}_hold{hold}']=recovery(bt,b['theta'],b['q'],onset,max(bt[i1],bt[i2]),baseline,band,rb,hold)
    sat=(d['dynamic_flags'].astype(int)&16)!=0
    ids=np.flatnonzero(m); diffs=np.diff(t[ids]); ss=sat[ids]
    # Adjacent observed transitions bracket saturation edges. This edge interval
    # assumes no hidden toggles; separately count observed saturated ticks.
    edges=[]
    for group in np.split(np.flatnonzero(ss),np.flatnonzero(np.diff(np.flatnonzero(ss))>1)+1):
        if not len(group):continue
        a,c=group[0],group[-1]
        edges.append([float(t[ids[c]]-t[ids[a]]),float(t[ids[min(c+1,len(ids)-1)]]-t[ids[max(a-1,0)]])])
    bm=(bt>=onset)&(bt<onset+6)
    iae=float(np.trapezoid(abs(b['theta'][bm]-baseline),bt[bm]))
    tail=(bt>=onset+2)&(bt<onset+6)
    tail_iae=float(np.trapezoid(abs(b['theta'][tail]-baseline),bt[tail]))
    tail_peak=float(max(abs(b['theta'][tail]-baseline)))
    timing=[float(t[np.flatnonzero(valid&(t>=lo)&(t<hi)&(abs(q)>=th))[0]]) for th in [.3,.6,1]]
    # Numerical processing sensitivity: shift 20ms bins by 10ms, also 10/40ms.
    sensitivity=[]
    for width,phase in [(.01,0),(.02,0),(.02,.01),(.04,0)]:
        st,sb=bins(t[valid],dict(theta=angle[valid]),width,phase)
        ii=np.flatnonzero((st>=onset)&(st<onset+.8));jj=ii[np.argmax(sign*(sb['theta'][ii]-baseline))]
        kk=(st>=st[jj]+.1)&(st<onset+2.8)
        p=abs(sb['theta'][jj]-baseline);r=max(-sign*(sb['theta'][kk]-baseline))
        sensitivity.append(float(r/p))
    result=dict(number=number,time_s=onset,initial_sign=sign,baseline_roll_deg=baseline,baseline_rpm=rpm0,
        baseline_roll_std_deg=float(np.std(angle[pre])),first_peak_deg=float(p1),reverse_peak_deg=float(p2),
        reverse_over_first=float(p2/p1),ratio_bin_sensitivity=[min(sensitivity),max(sensitivity)],
        peak_relative_roll_deg=float(max(abs(angle[m]-baseline))),filtered_rate_peak_deg_s=float(max(abs(q[m]))),
        first_peak_time_s=float(bt[i1]-onset),reverse_peak_time_s=float(bt[i2]-onset),
        command_peak_nm=float(max(abs(d['torque_cmd_nm'][m]))),iq_peak_A=float(max(abs(d['iq_ma'][m]))*.001),
        wheel_peak_rpm=float(max(abs(d['wheel_rpm'][m]))),wheel_excursion_rpm=float(max(abs(d['wheel_rpm'][m]-rpm0))),
        sat_observed_s=float(np.count_nonzero(sat&m)*.002),sat_edge_interval_s=np.sum(edges,axis=0).tolist() if edges else [0.,0.],
        missing_samples=int(sum(np.diff(d['tick'][m])-1)),max_gap_ms=float(max(np.diff(t[m]))*1000),
        recovery=rec,iae_6s_deg_s=iae,iae_over_first_s=float(iae/p1),
        tail_2_6_iae_over_first_s=float(tail_iae/p1),tail_2_6_peak_over_first=float(tail_peak/p1),
        onset_threshold_span_s=timing,ringdown=[fit_ring(bt-onset,b['theta'],v) for v in [.8,1.2,1.6]])
    return result

def background(d,t,valid,lo,hi):
    m=valid&(t>=lo)&(t<hi); q=d['rate_rad_s']*DEG; angle=d['roll_rad']*DEG
    estimates={}
    for fs in [250,500]:
        tx=np.arange(t[m][0],t[m][-1],1/fs)
        y=np.interp(tx,t[m],q[m]); f,p=welch(y,fs=fs,nperseg=fs*2)
        estimates[str(fs)]=dict(rate_rms_20_30=float(np.sqrt(np.sum(p[(f>=20)&(f<=30)])*(f[1]-f[0]))),rate_rms_20_100=float(np.sqrt(np.sum(p[(f>=20)&(f<=100)])*(f[1]-f[0]))))
    return dict(start_s=lo,end_s=hi,roll_std_deg=float(np.std(angle[m])),roll_peak_from_median_deg=float(max(abs(angle[m]-np.median(angle[m])))),rate_lp_rms_deg_s=float(np.sqrt(np.mean((d['rate_filtered_rad_s'][m]*DEG)**2))),wheel_median_rpm=float(np.median(d['wheel_rpm'][m])),interpolated_spectrum_diagnostic=estimates,max_gap_ms=float(max(np.diff(t[m]))*1000))

def load(path):
    lines=path.read_text(encoding='utf-8-sig').splitlines()
    sink=io.BytesIO(); decoder=CaptureDecoder(sink)
    decoder.feed(path.with_suffix('.bin').read_bytes())
    replay=sink.getvalue().decode('ascii').splitlines()
    def rows(ls):
        return [x for x in ls if x and (x[0].isdigit() or x.startswith(('tick,','# cfg ','# config ','# dynamic ','# tuning ','# rate_filter ','# identify_stream_v1 ','# motor_config ')))]
    assert rows(lines)==rows(replay), 'BIN/CSV disagree'
    q=decoder.quality()
    assert q['normal_end'] and q['metadata_complete'] and not q['semantic_errors']
    names=next(x for x in lines if x.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
    d=dict(zip(names,a.T)); assert np.isfinite(a).all()
    cfg=ConfigMetadata()
    for line in lines: cfg.feed(line)
    saved=json.loads(path.with_suffix('.config.json').read_text())
    assert all(line in lines for line in saved['metadata'])
    assert cfg.complete()
    return lines,d,q,decoder.end,cfg.values

def main():
    results={}; caches={}
    fig,ax=plt.subplots(4,3,figsize=(16,10),layout='constrained')
    for col,path in enumerate(sorted(BASE.glob('*.csv'))):
        name=path.stem.split('_',3)[3].rsplit('_',1)[0]
        lines,d,q,end,cfg=load(path)
        t=(d['ms']-d['ms'][0])*.001
        valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)
        angle=d['roll_rad']*DEG; rate=d['rate_filtered_rad_s']*DEG
        audit=audit_arrays(lines,d)
        begin=t[valid][0]
        # Select candidate bursts >1 deg/s, >10 seconds apart, excluding startup.
        inds=np.flatnonzero(valid & (t>begin+10) & (abs(rate)>1))
        groups=np.split(inds,np.flatnonzero(np.diff(t[inds])>8)+1)
        bursts=[dict(start=float(t[g[0]]),end=float(t[g[-1]]),peak=float(max(abs(rate[g])))) for g in groups if len(g)]
        gaps=np.diff(d['tick']); segments=np.split(np.arange(len(t)),np.flatnonzero(gaps!=1)+1)
        r=dict(source=path.name,config=cfg,quality=q,end=end,audit=audit,
            duration=float(t[-1]),balance_start=float(begin),fault_values=np.unique(d['faults']).tolist(),
            max_gap_ms=float(gaps.max()*2),gap_quantiles_ms=np.quantile(gaps*2,[.5,.9,.99,1]).tolist(),
            max_contiguous_samples=max(map(len,segments)),
            loss_fraction=float((end['ticks']-len(t))/end['ticks']),bursts=bursts,
            hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [path,path.with_suffix('.bin'),path.with_suffix('.config.json'),path.with_suffix('.quality.json'),path.with_suffix('.run.json')]})
        results[name]=r; caches[name]=(d,t,valid)
        r['events']=[event_metrics(d,t,valid,b,i+1) for i,b in enumerate(bursts)]
        r['background']=[background(d,t,valid,begin+5,28),background(d,t,valid,140,min(170,float(t[-1])))]
        assert len(bursts)==6 and all(e['initial_sign']==(1 if i%2==0 else -1) for i,e in enumerate(r['events']))
        assert not np.any(d['applied_nm']) and not np.any(d['run_id'])
        assert valid[t>=begin].all()
        for row,(v,label) in enumerate([(angle,'Roll (deg)'),(rate,'LP8 rate (deg/s)'),(d['wheel_rpm'],'Wheel (rpm)'),(d['torque_cmd_nm'],'Command (nominal Nm)')]):
            ax[row,col].plot(t[valid],v[valid],lw=.5)
            ax[row,col].set_ylabel(label);ax[row,col].grid(alpha=.2)
            for j,b in enumerate(bursts):
                ax[row,col].axvline(b['start'],color='orange',alpha=.4)
                if row==0:ax[row,col].text(b['start'],np.percentile(angle[valid],99),str(j+1))
        ax[0,col].set_title(name); ax[-1,col].set_xlabel('Capture time (s)')
        print(name,json.dumps({k:r[k] for k in ['duration','balance_start','loss_fraction','max_gap_ms','end']},ensure_ascii=False))
        for e in r['events']:print(json.dumps(e,ensure_ascii=False))
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
    (OUT/'audit.json').write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(3,6,figsize=(18,9),sharex=True,sharey=True,layout='constrained')
    for row,(name,r) in enumerate(results.items()):
        d,t,valid=caches[name];bt,b=bins(t[valid],dict(theta=d['roll_rad'][valid]*DEG))
        for ax,e in zip(axes[row],r['events']):
            m=(bt>=e['time_s']-.4)&(bt<e['time_s']+6)
            ax.plot(bt[m]-e['time_s'],e['initial_sign']*(b['theta'][m]-e['baseline_roll_deg'])/e['first_peak_deg'],lw=1)
            ax.axhline(0,color='gray',lw=.5);ax.grid(alpha=.2)
            ax.set_title(f"{name} #{e['number']}\nreverse/first {e['reverse_over_first']:.2f}",fontsize=9)
        axes[row,0].set_ylabel('Signed roll / first peak')
    for ax in axes[-1]:ax.set_xlabel('Time after onset (s)')
    fig.suptitle('Shape comparison: first-peak normalization is NOT measured-force normalization')
    fig.savefig(OUT/'normalized_recovery.png',dpi=140);plt.close(fig)
    assert all(hashlib.sha256((BASE/p).read_bytes()).hexdigest()==h for r in results.values() for p,h in r['hashes'].items())
    return results,caches

if __name__=='__main__':main()
