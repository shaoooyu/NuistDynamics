"""E/F hand-push analysis with explicit offline recovery of E's missing BEGIN.

Recovery never invents a BEGIN or stream header and never overwrites sources.
Schema5 is independently supported by the received reply, CSV column metadata,
148-byte CRC-valid samples and controller recurrence. The recovery unpacking is
also checked against the ordinary decoder on the intact F recording.
"""
from pathlib import Path
import sys,importlib.util,json,hashlib,struct,io
import numpy as np
BASE=Path(__file__).resolve().parent;ROOT=BASE.parents[1];OUT=BASE/'analysis';OUT.mkdir(exist_ok=True)
spec=importlib.util.spec_from_file_location('ef_engine',BASE.parent/'2026-11-6_impact_next/analyze_next_impact.py')
engine=importlib.util.module_from_spec(spec);spec.loader.exec_module(engine)
prev=engine.prev
from debug_binary import WireDecoder,BEGIN,SAMPLE,META,REPLY,END,IDENT5_STRUCT,IDENT5_COLUMNS,END_KEYS
import matplotlib.pyplot as plt
DEG=180/np.pi

def unpack_file(path):
    wire=WireDecoder();events=wire.feed(path.with_suffix('.bin').read_bytes())
    rows=[];lines=[];begins=[];end=None
    for kind,payload in events:
        if kind==BEGIN:begins.append(struct.unpack('<6I',payload))
        elif kind==END:
            assert end is None;end=dict(zip(END_KEYS,struct.unpack('<12I',payload)))
        elif kind==SAMPLE:
            assert end is None and len(payload)==IDENT5_STRUCT.size==148
            v=list(IDENT5_STRUCT.unpack(payload));status=v[7]
            fields=[status&7,(status>>3)&7,(status>>6)&31,(status>>11)&31,(status>>16)&255,(status>>24)&127,(status>>31)&1]
            assert fields[0]<=4 and fields[1]<=6 and fields[2]<=13 and fields[3]<=22
            v=v[:7]+fields+v[8:];v[23]*=2;v[24]*=2
            assert len(v)==len(IDENT5_COLUMNS) and not (v[37]&~127)
            rows.append(v)
        else:lines.extend(payload.decode('ascii').splitlines())
    assert any('sample_schema=5' in line and 'frame_bytes=164' in line for line in lines)
    assert next(x for x in lines if x.startswith('tick,')).split(',')==IDENT5_COLUMNS
    a=np.array(rows);assert np.isfinite(a).all()
    assert np.all(np.diff(a[:,0])>0)
    assert max(abs(a[:,1]-a[0,1]-2*(a[:,0]-a[0,0])))<=1
    assert end and end['reason']==0 and end['samples']==end['ticks'] and end['dropped']==0 and end['overruns']==0
    cfg=prev.ConfigMetadata()
    for line in lines:cfg.feed(line)
    assert cfg.complete();assert all(line in lines for line in json.loads(path.with_suffix('.config.json').read_text())['metadata'])
    return lines,dict(zip(IDENT5_COLUMNS,a.T)),wire,end,cfg.values,begins

def load(path):
    if '_E_manual_' not in path.name:return prev.load(path)
    lines,d,wire,end,cfg,begins=unpack_file(path)
    assert not begins
    original=path.read_text(encoding='utf-8-sig').splitlines()
    assert not any(x and x[0].isdigit() for x in original)
    source_meta=lambda ls:[x for x in ls if x.startswith(('# cfg ','# config ','# dynamic ','# tuning ','# rate_filter ','# motor_config ','tick,'))]
    assert source_meta(lines)==source_meta(original)
    gaps=int(np.sum(np.diff(d['tick'])-1));unavailable=int(end['samples']-len(d['tick']))
    assert unavailable==int(d['tick'][0]-1)+gaps+int(end['ticks']-d['tick'][-1])
    q=dict(wire.stats,begin_received=False,end_received=True,normal_end=True,metadata_complete=False,
        received_samples=len(d['tick']),unavailable_transmitted=unavailable,sample_tick_gaps=gaps,
        mcu_dropped=end['dropped'],offline_recovered=True,original_metadata_complete=False)
    report=dict(source=path.name,quality=q,first_tick=int(d['tick'][0]),last_tick=int(d['tick'][-1]),
        missing_begin=True,missing_stream_metadata=True,clock_hz_measured=None,
        schema_evidence=['Received format=bin reply explicitly declares binary_protocol=3, frame_bytes=164, sample_schema=5.',
            'CRC-validated column header exactly equals IDENT5_COLUMNS; every accepted sample payload is 148 bytes.',
            'Full config matches sidecar; 2ms tick/ms relation and complete END totals reconcile.',
            'Independent unpacker verified against normal F decoder; dynamic/filter recurrence audited below.'],
        note='Original quality.json remains unchanged. Missing BEGIN/stream header is not fabricated. Only valid-CRC samples are recovered.')
    (OUT/'recovery_audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    recovered=OUT/(path.stem+'.recovered.csv')
    with recovered.open('w',encoding='utf-8',newline='') as f:
        f.write('# offline_recovery begin_missing=1 stream_header_missing=1 schema=5 evidence=received_reply_header_payload\n')
        f.write('\n'.join(x for x in lines if x.startswith('#'))+'\n')
        f.write(','.join(IDENT5_COLUMNS)+'\n')
        np.savetxt(f,np.column_stack([d[k] for k in IDENT5_COLUMNS]),delimiter=',',fmt='%.10g')
    return lines,d,q,end,cfg

def main():
    fpath=next(BASE.glob('*_F_after_manual_*.csv'))
    known=prev.load(fpath);independent=unpack_file(fpath)
    assert len(independent[-1])==1
    for key in IDENT5_COLUMNS:assert np.allclose(known[1][key],independent[1][key],rtol=5e-9,atol=5e-9),key
    results={};cache={}
    for path in sorted(BASE.glob('*.csv')):
        hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [path]+[path.with_suffix(x) for x in ['.bin','.quality.json','.config.json','.run.json']]}
        name='E_manual' if '_E_manual_' in path.name else 'F_after_manual'
        lines,d,q,end,cfg=load(path);audit=prev.audit_arrays(lines,d)
        expected={'dynamic.mode':2,'dynamic.k':100,'dynamic.w':.0036414,'dynamic.rate_high':8,'dynamic.rate_low':15.5 if name=='E_manual' else 14,'dynamic.cutoff_hz':1.5 if name=='E_manual' else 2.5,'filter.rate.cutoff_hz':8}
        assert all(np.isclose(cfg[k],v) for k,v in expected.items())
        t=(d['ms']-d['ms'][0])*.001;valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        begin=float(t[valid][0]);rate=d['rate_filtered_rad_s']*DEG
        assert valid[t>=begin].all() and not np.any(d['applied_nm']) and not np.any(d['run_id']) and not np.any(d['faults'])
        ids=np.flatnonzero(valid&(t>begin+10)&(abs(rate)>1));groups=np.split(ids,np.flatnonzero(np.diff(t[ids])>8)+1)
        bursts=[dict(start=float(t[g[0]]),end=float(t[g[-1]])) for g in groups if len(g)]
        print(name,'bursts',bursts,flush=True)
        events=[prev.event_metrics(d,t,valid,b,i+1) for i,b in enumerate(bursts)];assert len(events)==6
        bt,b=prev.bins(t[valid],dict(theta=d['roll_rad'][valid]*DEG,q=rate[valid]))
        for e in events:
            o=e['time_s'];sign=e['initial_sign'];sens=[]
            for lo,hi in [(-3,-1),(-2,-.5),(-1,-.2)]:
                baseline=float(np.median(d['roll_rad'][(t>=o+lo)&(t<o+hi)])*DEG)
                ii=np.flatnonzero((bt>=o)&(bt<o+.8));i=ii[np.argmax(sign*(b['theta'][ii]-baseline))]
                jj=np.flatnonzero((bt>=bt[i]+.1)&(bt<o+2.8));j=jj[np.argmax(-sign*(b['theta'][jj]-baseline))]
                p1=abs(b['theta'][i]-baseline);p2=abs(b['theta'][j]-baseline);tail=(bt>=o+2)&(bt<o+6)
                sens.append(dict(window=[lo,hi],baseline_deg=baseline,ratio=float(p2/p1),tail_iae_over_first=float(np.trapezoid(abs(b['theta'][tail]-baseline),bt[tail])/p1),
                    recovery=prev.recovery(bt,b['theta'],b['q'],o,max(bt[i],bt[j]),baseline)))
            e['baseline_sensitivity']=sens
        results[name]=dict(source=path.name,hashes=hashes,config=cfg,quality=q,end=end,audit=audit,duration_s=float(t[-1]),balance_start_s=begin,
            loss_fraction=(end['samples']-len(t))/end['samples'],max_gap_ms=float(np.diff(t).max()*1000),
            work_max_us=None if name=='E_manual' else end['work_max_cycles']/170,events=events,
            offline_recovered=name=='E_manual')
        cache[name]=(d,t,valid)
        for e in events:print(e['number'],'time',e['time_s'],'first',round(e['first_peak_deg'],3),'ratio',round(e['reverse_over_first'],3),'rec',e['recovery']['angle0.05_rate0.3_hold2'],'std',round(e['baseline_roll_std_deg'],4),flush=True)
    # Shared no-push intervals exclude the neighborhoods of both records.
    lo=max(r['balance_start_s'] for r in results.values())+5;hi=min(r['duration_s'] for r in results.values())-2
    grid=np.arange(np.ceil(lo/.002)*.002,hi,.002);mask=np.ones(len(grid),bool)
    for r in results.values():
        for e in r['events']:mask&=~((grid>=e['time_s']-3)&(grid<e['time_s']+8))
    ids=np.flatnonzero(mask);pieces=np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)
    intervals=[[float(grid[p[0]]),float(grid[p[-1]]+.002)] for p in pieces if len(p)>=1000]
    for name,(d,t,valid) in cache.items():
        mask=np.zeros(len(t),bool)
        for lo,hi in intervals:mask|=(t>=lo)&(t<hi)
        results[name]['hf']={str(n):engine.spectrum(d,t,mask&valid,n) for n in [512,1024]}
        results[name]['hf_intervals']=intervals
    (OUT/'results.json').write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(4,2,figsize=(13,10),layout='constrained')
    for col,(name,r) in enumerate(results.items()):
        d,t,valid=cache[name]
        for ax,(key,scale) in zip(axes[:,col],[('roll_rad',DEG),('rate_filtered_rad_s',DEG),('wheel_rpm',1),('torque_cmd_nm',1)]):
            ax.plot(t[valid],d[key][valid]*scale,lw=.5);ax.set_ylabel(key);ax.grid(alpha=.25)
            for e in r['events']:ax.axvline(e['time_s'],color='orange',alpha=.4)
        axes[0,col].set_title(name+(' (CRC-valid BIN recovery)' if r['offline_recovered'] else ''));axes[-1,col].set_xlabel('Capture time (s)')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(2,6,figsize=(18,6.5),sharex=True,sharey=True,layout='constrained')
    for row,(name,r) in enumerate(results.items()):
        d,t,valid=cache[name];bt,b=prev.bins(t[valid],dict(theta=d['roll_rad'][valid]*DEG))
        for ax,e in zip(axes[row],r['events']):
            mask=(bt>=e['time_s']-.4)&(bt<e['time_s']+6)
            ax.plot(bt[mask]-e['time_s'],e['initial_sign']*(b['theta'][mask]-e['baseline_roll_deg'])/e['first_peak_deg']);ax.axhline(0,color='gray');ax.grid(alpha=.2)
            ax.set_title(f"{name} #{e['number']}\nreverse/first {e['reverse_over_first']:.3f}",fontsize=9)
    fig.savefig(OUT/'recovery.png',dpi=150);plt.close(fig)
    assert all(hashlib.sha256((BASE/p).read_bytes()).hexdigest()==h for r in results.values() for p,h in r['hashes'].items())

if __name__=='__main__':main()
