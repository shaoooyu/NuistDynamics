"""Read-only source audit and short-push analysis. Derived files stay in analysis/.

Time is seconds since the first MCU capture tick, not host wall-clock time.
Manual input force and release time were not measured; no force-normalized claim.
"""
from pathlib import Path
import json
import sys
import hashlib
import numpy as np
import pandas as pd

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.insert(0, str(ROOT/'tools'))
from config_contract import ConfigMetadata
from debug_binary import CaptureDecoder

DEG = 180 / np.pi
FLAGS = dict(valid=1, ready=2, shadow=4, on=8, pressure=16, coordinating=32,
             held=64, range=128, slew=256, saturation=512, identification=1024,
             motion=2048, source=4096, settling=8192, outward=16384, sign=32768)

def qrange(x):
    x=np.asarray(x); x=x[np.isfinite(x)]
    return np.quantile(x,[0,.5,1]).tolist() if len(x) else None

def segments(t, mask, maxgap=.201):
    ids=np.flatnonzero(mask)
    if not len(ids): return []
    groups=np.split(ids,np.flatnonzero((np.diff(ids)>1)|(np.diff(t[ids])>maxgap))+1)
    return [[float(t[g[0]]),float(t[g[-1]])] for g in groups]

def groups_of_excursions(t,q,valid,threshold=1.0,separation=8):
    ids=np.flatnonzero(valid&(abs(q)>threshold))
    if not len(ids): return []
    groups=np.split(ids,np.flatnonzero(np.diff(t[ids])>separation)+1)
    return [int(g[np.argmax(abs(q[g]))]) for g in groups]

class AuditSink:
    def __init__(self,path):
        self.rows={}
        with path.open('rb') as f:
            for line in f:
                if line[:1].isdigit(): self.rows[int(line.split(b',',1)[0])]=hashlib.sha256(line.strip()).digest()
        self.extra=[]; self.changed=[]; self.seen=set()
    def write(self, data):
        if data[:1].isdigit():
            tick=int(data.split(b',',1)[0]); self.seen.add(tick)
            if tick not in self.rows: self.extra.append(tick)
            elif hashlib.sha256(data.strip()).digest()!=self.rows[tick]: self.changed.append(tick)
        return len(data)

def load(stem,label):
    p=OUT.parent/(stem+'.csv')
    df=pd.read_csv(p, comment='#')
    d={key:df[key].to_numpy() for key in df.columns}
    d['t']=(d['tick']-1)*.002
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
    d['valid']=valid
    c=ConfigMetadata()
    with p.open(encoding='utf8') as f:
        for line in f:
            if line.startswith('# config ') or line.startswith('# cfg '): c.feed(line.strip())
    cfgfile=json.loads(p.with_suffix('.config.json').read_text(encoding='utf8'))
    backup=ConfigMetadata()
    for line in cfgfile['metadata']: backup.feed(line)
    assert c.complete() and c.bits==backup.bits
    quality=json.loads(p.with_suffix('.quality.json').read_text())
    sink=AuditSink(p)
    decoder=CaptureDecoder(sink,moving=True)
    with p.with_suffix('.bin').open('rb') as f:
        while chunk:=f.read(262144): decoder.feed(chunk)
    decoded=decoder.quality()
    differences={key:[quality[key],decoded[key]] for key in ['received_samples','crc_errors','sample_tick_gaps','mcu_dropped','max_sample_gap_ms','normal_end','semantic_errors'] if decoded[key]!=quality[key]}
    assert decoder.config.bits==c.bits and len(df)==quality['received_samples'] and not sink.changed
    decode_audit=dict(differences=differences,extra_ticks=sink.extra,missing_ticks=sorted(set(sink.rows)-sink.seen),changed_ticks=sink.changed)
    sides={}
    for ext in ['momentum','slow','motion','bias','events']:
        frame=pd.read_csv(p.with_suffix('.'+ext+'.csv'))
        sides[ext]={k:frame[k].to_numpy() for k in frame.columns}
        sides[ext]['t']=(sides[ext]['tick']-1)*.002
    t=d['t']; q=d['rate_filtered_rad_s']*DEG
    bal_start=float(t[valid][0])
    peaks=groups_of_excursions(t,q,valid&(t>bal_start+10))
    m=sides['momentum']; mf=m['flags'].astype(int); mv=(mf&1)!=0
    summary=dict(label=label,file=p.name,config=c.values,config_id=c.header['id'],
        source_hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.momentum.csv','.slow.csv','.config.json','.quality.json']},
        duration_s=float(t[-1]+.002),balance_start_s=bal_start,
        balance_intervals_s=segments(t,valid,.009),
        received_samples=len(t),sample_tick_gaps=int(np.sum(np.diff(d['tick'])-1)),
        missing_total_samples=int(d['tick'][-1]-len(t)),loss_fraction=float((d['tick'][-1]-len(t))/d['tick'][-1]),
        quality=quality,binary_redecode=decode_audit,
        wheel_rpm=qrange(d['wheel_rpm'][valid]),q_dps=qrange(q[valid]),
        peak_abs_torque_nm=float(np.max(abs(d['torque_cmd_nm'][valid]))),
        torque_clipped_received_s=float(np.sum(valid&((d['dynamic_flags'].astype(int)&16)!=0))*.002),
        faults=np.unique(d['faults']).tolist(),
        momentum=dict(valid_frames=int(mv.sum()),mean_rpm=qrange(m['mean_rpm'][mv]),
            gain=qrange(m['gain'][mv]),positive_margin_rpm=qrange(m['positive_margin_rpm'][mv]),negative_margin_rpm=qrange(m['negative_margin_rpm'][mv]),
            candidate_actual_max_delta_rad_s=float(np.max(abs(m['candidate_rate_rad_s'][mv]-m['applied_rate_rad_s'][mv]))),
            flag_counts={k:int(np.sum(mv&((mf&bit)!=0))) for k,bit in FLAGS.items()},
            max_aux_gap_s=float(np.max(np.diff(m['t'][mv])))),
        initial_peaks=[dict(number=i+1,time_s=float(t[k]),rate_dps=float(q[k]),wheel_rpm=float(d['wheel_rpm'][k])) for i,k in enumerate(peaks)])
    print(json.dumps({k:summary[k] for k in ['label','duration_s','balance_start_s','loss_fraction','wheel_rpm','peak_abs_torque_nm','momentum','initial_peaks']},ensure_ascii=False),flush=True)
    return dict(d=d,s=sides,c=c.values,summary=summary,peaks=peaks)

def settling(t,valid,good,anchor,horizon=8,hold=2):
    bad=np.r_[0,np.cumsum(~(valid&good))]
    gap=np.r_[0,np.cumsum(np.r_[False,np.diff(t)>.010])]
    ii=np.flatnonzero(valid&good&(t>=anchor)&(t<anchor+horizon))
    jj=np.searchsorted(t,t[ii]+hold)
    keep=jj<len(t); ii,jj=ii[keep],jj[keep]
    ok=(bad[jj+1]-bad[ii]==0)&(gap[jj+1]-gap[ii+1]==0)
    return float(t[ii[ok][0]]-anchor) if ok.any() else None

def event_metrics(r,k,number):
    d,c,s=r['d'],r['c'],r['s'];t=d['t'];v=d['valid'];t0=t[k];tt=t-t0
    theta=d['observer_estimate_rad']*DEG; q=d['rate_filtered_rad_s']*DEG
    pre=v&(tt>=-3)&(tt< -1);post=v&(tt>=6)&(tt<8)
    ap=float(np.median(theta[pre])); at=float(np.median(theta[post]));qp=float(np.median(q[pre]));wp=float(np.median(d['wheel_rpm'][pre]))
    sg=int(np.sign(q[k]-qp));q0=abs(float(q[k]-qp))
    first=v&(tt>=-.5)&(tt<1);reverse=v&(tt>=.15)&(tt<4);whole=v&(tt>=-.5)&(tt<8)
    flags=d['dynamic_flags'].astype(int);clipped=whole&((flags&16)!=0)
    refs={}
    for name,ref in dict(pre=np.full(len(t),ap),post=np.full(len(t),at),bridge=ap+(at-ap)*np.clip((tt+2)/9,0,1)).items():
        f=float(np.max(sg*(theta-ref)[first]));back=float(max(0,np.max(-sg*(theta-ref)[reverse])))
        m3=v&(tt>=0)&(tt<3)
        iae=float(np.trapezoid(abs(theta[m3]-ref[m3]),t[m3]))
        refs[name]=dict(first_deg=f,reverse_deg=back,ratio=back/f,iae3_per_q=iae/q0,
            recovery_s=settling(t,v,(abs(theta-ref)<=.05)&(abs(q-qp)<=.3),t0))
    slow=s['slow'];st=slow['t'];sf=slow['slow_flags'].astype(int)
    sm=(st>=t0-.5)&(st<t0+8)&((sf&1)!=0)
    near=(st>=t0-.1)&(st<=t0+3)&((sf&1)!=0)
    later=np.flatnonzero((st>t0)&(st<t0+8)&((sf&4)!=0))
    m=s['momentum'];mm=(m['t']>=t0-.5)&(m['t']<t0+8)&((m['flags'].astype(int)&1)!=0)
    return dict(number=number,peak_time_s=float(t0),direction_sensor=sg,reported_direction='left' if number%2 else 'right',
        q_peak_dps=q0,pre_rpm=wp,pre_roll_deg=ap,post_roll_deg=at,baseline_shift_deg=at-ap,
        first_deg=refs['pre']['first_deg'],reverse_ratio=refs['pre']['ratio'],iae3_per_q=refs['pre']['iae3_per_q'],
        rate_recovery_s=settling(t,v,abs(q-qp)<=.3,t0),references=refs,
        wheel_excursion_rpm=float(np.max(abs(d['wheel_rpm'][whole]-wp))),
        wheel_excursion_per_q=float(np.max(abs(d['wheel_rpm'][whole]-wp)))/q0,
        peak_abs_rpm=float(np.max(abs(d['wheel_rpm'][whole]))),peak_torque_nm=float(np.max(abs(d['torque_cmd_nm'][whole]))),
        clipped_received_ms=int(clipped.sum()*2),clip_intervals_s=segments(t,clipped,.010),
        clip_duration_upper_ms=int(clipped.sum()*2+np.sum((np.diff(t[whole])-.002).clip(0))*1000),
        max_gap_ms=float(np.max(np.diff(t[whole]))*1000),
        slow_span_first3_deg=float(np.ptp(slow['slow_applied_rad'][near])*DEG),
        slow_resume_s=float(st[later[0]]-t0) if len(later) else None,
        slow_motion_gate_ms=int(np.sum(sm&((sf&16)!=0))*100),
        momentum_coordination_frames=int(np.sum(mm&((m['flags'].astype(int)&32)!=0))))

def window_stats(r,start,end):
    d=r['d'];t=d['t'];m=d['valid']&(t>=start)&(t<end)
    if m.sum()<2:return None
    q=d['rate_filtered_rad_s'][m]*DEG;theta=d['observer_estimate_rad'][m]*DEG;rpm=d['wheel_rpm'][m]
    slope=float(np.polyfit(t[m]-start,rpm,1)[0]);u=d['torque_cmd_nm'][m]
    s=r['s']['slow'];sm=(s['t']>=start)&(s['t']<end)&((s['slow_flags'].astype(int)&1)!=0)
    return dict(window_s=[float(start),float(end)],n=int(m.sum()),rate_rms_dps=float(np.sqrt(np.mean(q*q))),
        roll_std_deg=float(np.std(theta)),roll_mean_deg=float(np.mean(theta)),rpm_mean=float(np.mean(rpm)),rpm_minmax=qrange(rpm),
        rpm_slope=slope,torque_rms_nm=float(np.sqrt(np.mean(u*u))),slow_deg=qrange(s['slow_applied_rad'][sm]*DEG))

def fit_decay(t,y,start,end):
    # Local closed-loop descriptor only. Unknown release; compare fixed windows.
    ix=np.flatnonzero((t>=start)&(t<end))[::5];x=t[ix]-start;yy=y[ix]
    def fit(sigma,f):
        env=np.exp(-sigma*x);phase=2*np.pi*f*x
        X=np.column_stack([env*np.cos(phase),env*np.sin(phase),np.ones(len(x)),x-x.mean()])
        coef=np.linalg.lstsq(X,yy,rcond=None)[0];res=X@coef-yy
        return float(np.mean(res*res)),coef
    best=(float('inf'),0,0,None)
    for sigma in np.linspace(.1,5,26):
        for f in np.linspace(.2,1.5,27):
            err,coef=fit(sigma,f)
            if err<best[0]:best=(err,sigma,f,coef)
    for ds,df in [(.25,.06),(.035,.009)]:
        _,s,f,_=best
        for sigma in np.linspace(max(.05,s-ds),min(5,s+ds),11):
            for hz in np.linspace(max(.2,f-df),min(1.5,f+df),11):
                err,coef=fit(sigma,hz)
                if err<best[0]:best=(err,sigma,hz,coef)
    err,sigma,f,coef=best
    return dict(start_s=start,end_s=end,sigma_s_inv=float(sigma),frequency_hz=float(f),
        damping_ratio=float(sigma/np.hypot(sigma,2*np.pi*f)),rmse_dps=float(np.sqrt(err)),
        r2=float(1-err/np.var(yy)),at_bound=bool(sigma<=.055 or sigma>=4.995 or f<=.205 or f>=1.495))

def summarize_events(events):
    keys=['q_peak_dps','first_deg','reverse_ratio','iae3_per_q','rate_recovery_s','wheel_excursion_rpm','wheel_excursion_per_q','baseline_shift_deg','slow_resume_s']
    out={k:qrange([e[k] for e in events if e[k] is not None]) for k in keys}
    out['n']=len(events)
    out['reference_sensitivity']={ref:{key:qrange([e['references'][ref][key] for e in events if e['references'][ref][key] is not None]) for key in ['ratio','iae3_per_q','recovery_s']} for ref in ['pre','post','bridge']}
    out['reference_recovery_censored']={ref:sum(e['references'][ref]['recovery_s'] is None for e in events) for ref in ['pre','post','bridge']}
    out['fits']={k:qrange([e['decay_fits'][0][k] for e in events]) for k in ['sigma_s_inv','frequency_hz','damping_ratio','r2']}
    return out

def main():
    paths=sorted(OUT.parent.glob('*.csv'))
    paths=[p for p in paths if p.name.count('.')==1]
    records=[load(p.stem,'shadow' if 'shadow' in p.name else 'on') for p in paths]
    assert len(records)==2
    a,b=records
    differences={k:[a['c'][k],b['c'][k]] for k in a['c'] if a['c'][k]!=b['c'][k]}
    print('CONFIG DIFFERENCES',differences,flush=True)
    for r in records:
        events=[event_metrics(r,k,i+1) for i,k in enumerate(r['peaks'])]
        d=r['d'];t=d['t'];v=d['valid'];q=d['rate_filtered_rad_s']*DEG
        for e in events:
            e['decay_fits']=[fit_decay(t[v]-e['peak_time_s'],q[v],start,end) for start,end in [(.6,3),(.8,3.2),(1,3.5)]]
        s=r['s'];m=s['momentum'];mv=(m['flags'].astype(int)&1)!=0
        slow=s['slow'];sv=(slow['slow_flags'].astype(int)&1)!=0
        motion=s['motion'];bias=s['bias']
        r['summary'].update(events=events,event_summary=summarize_events(events),by_direction={str(sg):summarize_events([e for e in events if e['direction_sensor']==sg]) for sg in [-1,1]},
            before_first_push=window_stats(r,events[0]['peak_time_s']-20,events[0]['peak_time_s']-3),
            final20=window_stats(r,t[-1]-20,t[-1]),
            slow_range_deg=qrange(slow['slow_applied_rad'][sv]*DEG),
            slow_range_frames=int(np.sum(sv&((slow['slow_flags'].astype(int)&128)!=0))),
            slow_source_hold_intervals_s=segments(m['t'],mv&((m['flags'].astype(int)&4096)!=0)),
            rear_actual_rpm=qrange(motion['rear_actual_rpm']),rear_flags=np.unique(motion['flags']).tolist(),
            no_injection=bool(np.max(abs(d['applied_nm']))==0),
            mean_pressure_max_fraction=float(np.max(abs(m['mean_rpm'][mv]))/r['c']['limit.wheel_rpm']))
        print('EVENTS',r['summary']['label'],json.dumps([{k:e[k] for k in ['number','peak_time_s','q_peak_dps','first_deg','reverse_ratio','rate_recovery_s','clipped_received_ms','slow_resume_s']} for e in events]),flush=True)
    matches=[]
    for x in a['summary']['events']:
        for y in b['summary']['events']:
            if x['direction_sensor']!=y['direction_sensor']:continue
            dq=abs(y['q_peak_dps']/x['q_peak_dps']-1);dw=abs(y['pre_rpm']-x['pre_rpm'])
            if dq>.1 or dw>100 or bool(x['clipped_received_ms'])!=bool(y['clipped_received_ms']):continue
            matches.append(dict(shadow=x['number'],on=y['number'],rate_ratio=y['q_peak_dps']/x['q_peak_dps'],rpm_difference=y['pre_rpm']-x['pre_rpm'],
                ratios={k:y[k]/x[k] for k in ['reverse_ratio','iae3_per_q','wheel_excursion_per_q']},
                reference_ratio_changes={ref:y['references'][ref]['ratio']/x['references'][ref]['ratio']-1 for ref in ['pre','post','bridge']}))
    result=dict(config_differences=differences,user_protocol='shadow then ON; six shadow and eight ON alternating left/right same-point short pushes, count corrected and confirmed in conversation; immediate release; no other touch or configuration change',
        matched_events=dict(criteria='same direction, initial LP8 rate within 10%, signed pre-wheel within 100 rpm, same clipping class; not equal applied force',pairs=matches),
        records=[r['summary'] for r in records])
    (OUT/'momentum_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
    arrays={}
    for r in records:
        prefix=r['summary']['label']
        for k,v in r['d'].items():arrays[prefix+'__'+k]=v
        for typ,side in r['s'].items():
            for k,v in side.items():arrays[prefix+'__'+typ+'__'+k]=v
    np.savez_compressed(OUT/'momentum_arrays.npz',**arrays)
    rows=[]
    for r in records:
        for e in r['summary']['events']:
            row={k:v for k,v in e.items() if not isinstance(v,(dict,list))};row['group']=r['summary']['label']
            for ref,metrics in e['references'].items():
                for k,v in metrics.items():row[ref+'_'+k]=v
            rows.append(row)
    pd.DataFrame(rows).to_csv(OUT/'event_metrics.csv',index=False)

if __name__=='__main__': main()
