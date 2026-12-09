"""C/B/C offline comparison. Reuse the previous event definitions; no source edits."""
from pathlib import Path
import sys, importlib.util, json, hashlib, io
import numpy as np
BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
spec=importlib.util.spec_from_file_location('previous_impact',BASE.parent/'2026-11-6_impact_compare/analyze_compare.py')
prev=importlib.util.module_from_spec(spec);spec.loader.exec_module(prev)
import matplotlib.pyplot as plt
OUT=BASE/'analysis';OUT.mkdir(exist_ok=True)
DEG=180/np.pi

def partial_load(path):
    sink=io.BytesIO();decoder=prev.CaptureDecoder(sink);decoder.feed(path.with_suffix('.bin').read_bytes())
    lines=sink.getvalue().decode('ascii').splitlines();q=decoder.quality()
    assert q['metadata_complete'] and not q['semantic_errors'] and decoder.end is None
    csvlines=path.read_text(encoding='utf-8-sig').splitlines()
    numeric=lambda ls:[x for x in ls if x and x[0].isdigit()]
    csvrows=numeric(csvlines);binrows=numeric(lines)
    assert csvrows==binrows[:len(csvrows)]
    metadata=lambda ls:[x for x in ls if x.startswith(('# cfg ','# config ','# dynamic ','# tuning ','# rate_filter ','# identify_stream_v1 ','# motor_config ','tick,'))]
    assert metadata(csvlines)==metadata(lines)
    names=next(x for x in lines if x.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(binrows)),delimiter=',');assert np.isfinite(a).all()
    cfg=prev.ConfigMetadata()
    for line in lines:cfg.feed(line)
    assert cfg.complete()
    assert all(line in lines for line in json.loads(path.with_suffix('.config.json').read_text())['metadata'])
    info=dict(extra_crc_valid_bin_samples=len(binrows)-len(csvrows),ignored_incomplete_bytes=q['pending_bytes'],
              last_tick=int(a[-1,0]),last_ms=float(a[-1,1]))
    return lines,dict(zip(names,a.T)),q,None,cfg.values,info

def spectrum(d,t,mask,n=512):
    ids=np.flatnonzero(mask)
    segments=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
    w=np.hanning(n); f=np.fft.rfftfreq(n,.002); ps=[];covered=set()
    for seg in segments:
        for start in range(0,len(seg)-n+1,n//2):
            ix=seg[start:start+n]; covered.update(ix.tolist())
            y=np.column_stack([d['rate_rad_s'][ix]*DEG,d['torque_cmd_nm'][ix],d['iq_ma'][ix]*.001])
            p=abs(np.fft.rfft((y-y.mean(axis=0))*w[:,None],axis=0))**2/(500*sum(w*w));p[1:-1]*=2;ps.append(p)
    if not ps:return dict(windows=0)
    p=np.mean(ps,axis=0); result=dict(windows=len(ps),covered_received_fraction=len(covered)/len(ids),window_samples=n)
    for lo,hi in [(20,30),(20,100),(20,200)]:
        m=(f>=lo)&(f<=hi)
        result[f'band_{lo}_{hi}']=dict(zip(['rate_rms_deg_s','command_rms_nm','iq_rms_A'],np.sqrt(p[m].sum(axis=0)*500/n).tolist()))
    return result

def main():
    results={};cache={}
    for path in sorted(BASE.glob('*.csv')):
        qpath=path.with_suffix('.quality.json')
        partial=not qpath.exists() or not qpath.stat().st_size
        saved_quality=None if partial else json.loads(qpath.read_text())
        if saved_quality and not saved_quality.get('normal_end'):partial=True
        name=path.stem.split('_',3)[3].rsplit('_',1)[0]
        sources=[path,path.with_suffix('.bin'),qpath,path.with_suffix('.config.json'),path.with_suffix('.run.json')]
        hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
        partial_info=None
        if partial:lines,d,q,end,cfg,partial_info=partial_load(path)
        else:lines,d,q,end,cfg=prev.load(path)
        audit=prev.audit_arrays(lines,d)
        if not partial:
            for key in ['received_samples','mcu_dropped','unavailable_transmitted','crc_errors']:assert q[key]==saved_quality[key]
        t=(d['ms']-d['ms'][0])*.001
        valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        begin=float(t[valid][0]);rate=d['rate_filtered_rad_s']*DEG
        ids=np.flatnonzero(valid&(t>begin+10)&(abs(rate)>1))
        groups=np.split(ids,np.flatnonzero(np.diff(t[ids])>8)+1)
        bursts=[dict(start=float(t[g[0]]),end=float(t[g[-1]])) for g in groups if len(g)]
        print(name,'bursts',bursts,flush=True)
        events=[prev.event_metrics(d,t,valid,b,i+1) for i,b in enumerate(bursts)]
        assert len(events)==(5 if partial else 6)
        assert not np.any(d['applied_nm']) and not np.any(d['run_id']) and not np.any(d['faults'])
        assert valid[t>=begin].all()
        clock_error=d['ms']-d['ms'][0]-2*(d['tick']-d['tick'][0])
        assert np.all(np.diff(d['tick'])>0) and max(abs(clock_error))<=1
        backgrounds=[]
        for lo,hi in [(begin+5,events[0]['time_s']-2),(events[-1]['time_s']+10,min(170,float(t[-1])))]:
            if hi-lo<8:continue
            m=valid&(t>=lo)&(t<hi)
            b=prev.background(d,t,valid,lo,hi)
            b['contiguous_spectrum_512']=spectrum(d,t,m,512)
            b['contiguous_spectrum_1024']=spectrum(d,t,m,1024)
            backgrounds.append(b)
        r=dict(source=path.name,hashes=hashes,config=cfg,quality=q,end=end,audit=audit,duration_s=float(t[-1]),
            balance_start_s=begin,loss_fraction=float(1-len(t)/(d['tick'][-1]-d['tick'][0]+1)),max_gap_ms=float(max(np.diff(t))*1000),
            work_max_us=None if partial else end['work_max_cycles']/170,events=events,background=backgrounds,
            partial_record=partial,partial_recovery=partial_info,clock_error_ms_range=[float(min(clock_error)),float(max(clock_error))])
        # Explicit local-baseline and bin-width sensitivity, including background drift.
        for e in events:
            bt,b=prev.bins(t[valid],dict(theta=d['roll_rad'][valid]*DEG,q=rate[valid]));o=e['time_s'];sign=e['initial_sign']
            sensitivities=[]
            for lo,hi in [(-3,-1),(-2,-.5),(-1,-.2)]:
                baseline=float(np.median(d['roll_rad'][(t>=o+lo)&(t<o+hi)])*DEG)
                i1s=np.flatnonzero((bt>=o)&(bt<o+.8));i1=i1s[np.argmax(sign*(b['theta'][i1s]-baseline))]
                i2s=np.flatnonzero((bt>=bt[i1]+.1)&(bt<o+2.8));i2=i2s[np.argmax(-sign*(b['theta'][i2s]-baseline))]
                p1=abs(b['theta'][i1]-baseline);p2=abs(b['theta'][i2]-baseline)
                tail=(bt>=o+2)&(bt<o+6)
                sensitivities.append(dict(window=[lo,hi],baseline_deg=baseline,ratio=float(p2/p1),
                    tail_iae_over_first=float(np.trapezoid(abs(b['theta'][tail]-baseline),bt[tail])/p1),
                    recovery=prev.recovery(bt,b['theta'],b['q'],o,max(bt[i1],bt[i2]),baseline)))
            e['baseline_sensitivity']=sensitivities
        results[name]=r;cache[name]=(d,t,valid)
        print(name,'loss%',r['loss_fraction']*100,'work_us',r['work_max_us'])
        for e in events:print(e['number'],'first',round(e['first_peak_deg'],3),'ratio',round(e['reverse_over_first'],3),'rec',e['recovery']['angle0.05_rate0.3_hold2'],'sat',e['sat_edge_interval_s'])
    (OUT/'results.json').write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf-8')
    n=len(results)
    fig,axes=plt.subplots(4,n,figsize=(5.5*n,10),squeeze=False,layout='constrained')
    for col,(name,r) in enumerate(results.items()):
        d,t,valid=cache[name]
        for row,(key,scale,label) in enumerate([('roll_rad',DEG,'Roll (deg)'),('rate_filtered_rad_s',DEG,'LP8 rate (deg/s)'),('wheel_rpm',1,'Wheel (rpm)'),('torque_cmd_nm',1,'Command (nominal Nm)')]):
            ax=axes[row,col];ax.plot(t[valid],d[key][valid]*scale,lw=.5);ax.set_ylabel(label);ax.grid(alpha=.2)
            for e in r['events']:ax.axvline(e['time_s'],color='orange',alpha=.4,lw=.7)
        axes[0,col].set_title(name);axes[-1,col].set_xlabel('Capture time (s)')
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(n,6,figsize=(18,n*3),squeeze=False,sharex=True,sharey=True,layout='constrained')
    for row,(name,r) in enumerate(results.items()):
        d,t,valid=cache[name];bt,b=prev.bins(t[valid],dict(theta=d['roll_rad'][valid]*DEG))
        for ax,e in zip(axes[row],r['events']):
            m=(bt>=e['time_s']-.4)&(bt<e['time_s']+6)
            ax.plot(bt[m]-e['time_s'],e['initial_sign']*(b['theta'][m]-e['baseline_roll_deg'])/e['first_peak_deg'])
            ax.axhline(0,color='gray',lw=.6);ax.grid(alpha=.2);ax.set_title(f"{name} #{e['number']}\nreverse/first {e['reverse_over_first']:.3f}",fontsize=9)
        if len(r['events'])<6:
            axes[row,-1].text(.5,.5,'Not recorded',transform=axes[row,-1].transAxes,ha='center');axes[row,-1].set_axis_off()
        axes[row,0].set_ylabel('Signed roll / first peak')
    for ax in axes[-1]:ax.set_xlabel('Time after threshold (s)')
    fig.suptitle('First-peak normalization compares response shape; applied hand force is unmeasured')
    fig.savefig(OUT/'recovery.png',dpi=140);plt.close(fig)
    assert all(hashlib.sha256((BASE/p).read_bytes()).hexdigest()==h for r in results.values() for p,h in r['hashes'].items())

if __name__=='__main__':main()
