"""Fixed metrics for M1/M2 and previous Rlow15; explicit assisted exclusion.

Manual pushes are not equal input forces. Show reference, direction, amplitude,
wheel-state and saturation sensitivity instead of assigning a confidence level.
"""
from pathlib import Path
import sys,json,hashlib,importlib.util
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi
def read(p):return json.loads(p.read_text(encoding='utf8'))
def span(v):return np.quantile(v,[0,.5,1]).tolist() if len(v) else None
def module(name,path):
    sp=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(sp);sp.loader.exec_module(m);return m
ring=module('candidate_ring',ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py')
sim=module('candidate_sim',ROOT/'experiments/2026-11-9_robustness_RL15/analysis/nonlinear/analyze_nonlinear.py')

def load_all():
    rows=sim.load_records()
    for r in rows:r['label']='B_'+r['label']
    audit=read(OUT/'audit.json');z=np.load(OUT/'audited_arrays.npz')
    for i,ar in enumerate(audit['records']):
        d={k[2:]:z[k] for k in z.files if k.startswith(f'{i}_')};c=ar['config']
        d['omega']=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        d['slow']=d['dynamic_roll_ref_rad']-c['reference.trim_deg']/DEG+c['dynamic.w']/c['dynamic.k']*d['omega']
        events=[];excluded=[]
        for e in ar['detected_peaks']:
            if i==0 and e['number']==5:
                excluded.append(dict(number=5,window_s=[e['anchor_s']-5,e['anchor_s']+12],peak_time_s=e['anchor_s'],reason='User reports excessive prolonged force and manual recovery. No autonomous metrics or model fit.'))
            else:events.append(dict(number=e['number'],anchor_s=e['anchor_s'],direction=float(np.sign(e['q_deg_s']))))
        rows.append(dict(label=ar['name'],d=d,c=c,events=events,excluded=excluded,source=OUT,audit=ar))
    return rows

def measure(r,e):
    d,c=r['d'],r['c'];t=d['t'];valid=d['valid'];tt=t-e['anchor_s'];sg=e['direction']
    angle=d['observer_estimate_rad']*DEG;q=d['rate_filtered_rad_s']*DEG
    pre=valid&(tt>=-3)&(tt<-1);post=valid&(tt>=6)&(tt<10)
    first=valid&(tt>=-.5)&(tt<1);rev=valid&(tt>=.15)&(tt<4);whole=valid&(tt>=-.5)&(tt<8)
    p=float(np.median(angle[pre]));a=float(np.median(angle[post]));pq=float(np.median(q[pre]));w=float(np.median(d['wheel_rpm'][pre]))
    idx=int(np.argmin(abs(tt)));q0=abs(float(q[idx]));relq=sg*(q-pq)
    refs={}
    for name,ref in dict(pre=np.full(len(t),p),post=np.full(len(t),a),bridge=p+(a-p)*np.clip((tt+2)/10,0,1)).items():
        peak=float(np.max(sg*(angle-ref)[first]));back=float(max(0,np.max(-sg*(angle-ref)[rev])))
        m3=valid&(tt>=0)&(tt<3);m8=valid&(tt>=0)&(tt<8)
        iae3=float(np.trapezoid(abs(angle[m3]-ref[m3]),t[m3]));iae8=float(np.trapezoid(abs(angle[m8]-ref[m8]),t[m8]))
        refs[name]=dict(first_deg=peak,reverse_deg=back,ratio=back/peak,first_per_q=peak/q0,reverse_per_q=back/q0,
                       iae3_deg_s=iae3,iae3_per_q=iae3/q0,iae3_per_first=iae3/peak,iae8_per_q=iae8/q0,
                       recovery_s=ring.settling(t,valid,(abs(angle-ref)<=.05)&(abs(q)<=.3),e['anchor_s']))
    flags=d['dynamic_flags'].astype(int);sat=whole&((flags&16)!=0)
    last=float(max(tt[sat])) if sat.any() else None
    # Common window AFTER clipping for every group; validate before fitting.
    fits=[]
    for start,end in [(.6,3),(.75,3.25),(1,3.5)]:
        if last is None or last<start:
            for trend in [False,True]:fits.append(ring.fit_mode(tt[valid],relq[valid],start,end,trend))
    motion=(abs(q)>c['slow.rate_gate_deg_s'])|(abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*DEG>c['slow.angle_gate_deg'])|((flags&62)!=0)
    m3=valid&(tt>=0)&(tt<3);m6=valid&(tt>=0)&(tt<6)
    slow0=float(np.median(d['slow'][pre]));slow3=float(np.max(abs(d['slow'][m3]-d['slow'][idx]))*DEG)
    wheel_ex=float(max(abs(d['wheel_rpm'][whole]-w)))
    return dict(number=e['number'],anchor_s=e['anchor_s'],direction=sg,pre_roll_deg=p,post_roll_deg=a,baseline_shift_deg=a-p,
                pre_rpm=w,pre_q_deg_s=pq,q_initial_deg_s=q0,first_deg=refs['pre']['first_deg'],first_per_q_s=refs['pre']['first_per_q'],
                reverse_ratio=refs['pre']['ratio'],reverse_deg=refs['pre']['reverse_deg'],recovery_s=refs['pre']['recovery_s'],
                iae3_per_q=refs['pre']['iae3_per_q'],iae8_per_q=refs['pre']['iae8_per_q'],references=refs,
                wheel_excursion_rpm=wheel_ex,wheel_per_initial_q=wheel_ex/q0,peak_abs_rpm=float(max(abs(d['wheel_rpm'][whole]))),
                peak_torque_nm=float(max(abs(d['torque_cmd_nm'][whole]))),clip_received_s=float(sat.sum()*.002),last_clip_s=last,
                rate_ref_clip_s=float(np.sum(whole&((flags&8)!=0))*.002),
                gyro_reverse_ratio=float(max(-relq[valid&(tt>=.2)&(tt<1.4)])/q0),
                gyro_second_ratio=float(max(relq[valid&(tt>=1)&(tt<2.8)])/q0),
                gyro_recovery_s=ring.settling(t,valid,abs(q-pq)<=.3,e['anchor_s']),
                pre_slow_deg=slow0*DEG,slow_motion_first3_deg=slow3,first3_motion_fraction=float(np.mean(motion[m3])),
                max_event_gap_ms=float(max(np.diff(t[whole]))*1000),mode_fits=fits)

def summarize(es):
    keys=['q_initial_deg_s','first_deg','first_per_q_s','reverse_ratio','reverse_deg','iae3_per_q','iae8_per_q',
          'wheel_per_initial_q','peak_abs_rpm','clip_received_s','gyro_reverse_ratio','gyro_second_ratio','pre_rpm','baseline_shift_deg']
    out={k:span([e[k] for e in es]) for k in keys}
    out['n']=len(es)
    out['recovery_s']=span([e['recovery_s'] for e in es if e['recovery_s'] is not None]);out['recovery_censored']=sum(e['recovery_s'] is None for e in es)
    out['references']={ref:{k:span([e['references'][ref][k] for e in es if e['references'][ref][k] is not None]) for k in ['ratio','recovery_s','iae3_per_q','iae8_per_q']} for ref in ['pre','post','bridge']}
    out['modal_sensitivity']={key:span([np.median([e['mode_fits'][j][key] for e in es]) for j in range(6)]) for key in ['sigma','frequency_hz','zeta']}
    return out

def matches(a,b,qlim,rpmlim):
    edges={}
    for j,ea in enumerate(a):
        for k,eb in enumerate(b):
            dq=abs(eb['q_initial_deg_s']/ea['q_initial_deg_s']-1);dw=abs(eb['pre_rpm']-ea['pre_rpm'])
            if ea['direction']!=eb['direction'] or dq>qlim or dw>rpmlim:continue
            # Same saturation class is explicitly kept; no force equivalence.
            if (ea['clip_received_s']>0)!=(eb['clip_received_s']>0):continue
            edges[j,k]=dict(a=ea['number'],b=eb['number'],q_ratio=eb['q_initial_deg_s']/ea['q_initial_deg_s'],rpm_difference=eb['pre_rpm']-ea['pre_rpm'],
                ratios={metric:eb[metric]/ea[metric] for metric in ['reverse_ratio','first_per_q_s','iae3_per_q','iae8_per_q','wheel_per_initial_q','gyro_reverse_ratio']})
    solutions=[]
    def visit(j,used,pairs):
        if j==len(a):solutions.append(pairs);return
        visit(j+1,used,pairs)
        for k in range(len(b)):
            if k not in used and (j,k) in edges:visit(j+1,used|{k},pairs+[(j,k)])
    visit(0,set(),[]);size=max(map(len,solutions));best=[s for s in solutions if len(s)==size]
    return dict(q_tolerance=qlim,rpm_tolerance=rpmlim,same_clip_class=True,max_unique_pairs=size,eligible_pairs=list(edges.values()),
                matching_count=len(best),median_ratio_ranges={metric:span([np.median([edges[p]['ratios'][metric] for p in s]) for s in best]) if size else None for metric in ['reverse_ratio','first_per_q_s','iae3_per_q','iae8_per_q','wheel_per_initial_q','gyro_reverse_ratio']})

def main():
    records=load_all();rows=[]
    fig,axes=plt.subplots(3,4,figsize=(18,10),layout='constrained')
    for col,r in enumerate(records):
        es=[measure(r,e) for e in r['events']]
        assert all(len(e['mode_fits'])==6 for e in es),'Saturation extends into common fit window; choose later common window.'
        if r['label']=='M1':assert [e['number'] for e in es]==[1,2,3,4,6]
        d=r['d'];t=d['t'];valid=d['valid'];q=d['rate_filtered_rad_s']*DEG;angle=d['observer_estimate_rad']*DEG
        for e in es:
            tt=t-e['anchor_s'];m=valid&(tt>=-.2)&(tt<5);sg=e['direction'];q0=e['q_initial_deg_s']
            for ax,y in zip(axes[:,col],[(angle-e['pre_roll_deg'])*sg/q0,q*sg/q0,d['torque_cmd_nm']*sg]):ax.plot(tt[m][::3],y[m][::3],lw=.7,label=str(e['number']))
        for ax in axes[:,col]:ax.grid(alpha=.2);ax.legend(ncol=3,fontsize=7);ax.set_xlim(-.2,5)
        axes[0,col].set_title(r['label']);axes[-1,col].set_xlabel('Seconds after initial LP8 rate peak')
        bg=valid&(t>20)
        for e in es:bg&=~((t>=e['anchor_s']-4)&(t<e['anchor_s']+10))
        for ex in r.get('excluded',[]):bg&=~((t>=ex['window_s'][0])&(t<=ex['window_s'][1]))
        if r['label']=='B_graded':bg&=~((t>=205)&(t<=225))
        # Use only quiet windows to avoid conflating the response with noise.
        inds=np.flatnonzero(bg);segs=np.split(inds,np.flatnonzero(np.diff(d['tick'][inds])!=1)+1)
        win=[];N=512;h=np.hanning(N);f=np.fft.rfftfreq(N,.002)
        for seg in segs:
            for st in range(0,len(seg)-N+1,N):
                ix=seg[st:st+N];qr=float(np.sqrt(np.mean(q[ix]**2)))
                yy=np.column_stack([d['rate_rad_s'][ix]*DEG,d['torque_cmd_nm'][ix]])
                ps=abs(np.fft.rfft((yy-yy.mean(axis=0))*h[:,None],axis=0))**2/(500*np.sum(h*h));ps[1:-1]*=2
                win.append(dict(t=float(t[ix].mean()),rpm=float(np.mean(d['wheel_rpm'][ix])),qf_rms=qr,
                    hf20_30=np.sqrt(np.sum(ps[(f>=20)&(f<=30)],axis=0)*500/N).tolist(),
                    hf10_40=np.sqrt(np.sum(ps[(f>=10)&(f<=40)],axis=0)*500/N).tolist()))
        out=dict(name=r['label'],config=r['c'],events=es,excluded=r.get('excluded',[]),summary=summarize(es),
                 by_direction={str(s):summarize([e for e in es if e['direction']==s]) for s in [-1,1]},
                 hf_windows=win,replay=sim.replay_audit(r),
                 final20=dict(rpm=span(d['wheel_rpm'][valid&(t>=t[-1]-20)]),slow_deg=span(d['slow'][valid&(t>=t[-1]-20)]*DEG)))
        rows.append(out)
        print(r['label'],json.dumps(out['summary'],ensure_ascii=False),flush=True)
        print('EVENTS',json.dumps([{k:e[k] for k in ['number','anchor_s','q_initial_deg_s','pre_rpm','first_deg','reverse_ratio','iae3_per_q','recovery_s','clip_received_s','peak_abs_rpm','baseline_shift_deg','slow_motion_first3_deg']} for e in es]),flush=True)
    for ax,lab in zip(axes[:,0],['Angle change / initial rate (s)','Rate / initial rate','Signed torque (nominal Nm)']):ax.set_ylabel(lab)
    fig.savefig(OUT/'normalized_responses.png',dpi=150);plt.close(fig)
    paired=[]
    for i,j in [(1,2),(1,3),(2,3)]:
        paired.append(dict(a=rows[i]['name'],b=rows[j]['name'],checks=[matches(rows[i]['events'],rows[j]['events'],q,w) for q in [.1,.2] for w in [50,100,200,2000]]))
    # Exact event number matching is a sensitivity check, not force matching.
    numbered=[]
    for a in rows[2]['events']:
        b=next(e for e in rows[3]['events'] if e['number']==a['number'])
        numbered.append(dict(number=a['number'],q_ratio=b['q_initial_deg_s']/a['q_initial_deg_s'],rpm_difference=b['pre_rpm']-a['pre_rpm'],
                             ratios={k:b[k]/a[k] for k in ['reverse_ratio','first_per_q_s','iae3_per_q','wheel_per_initial_q']}))
    result=dict(records=rows,matches=paired,numbered_M1_M2=numbered,
                interpretation='M1 event 5 excluded as explicitly assisted. Remaining 11 retained. M1/M2 differ only Rlow; old baseline also differs trim and slow Ki. Ranges are event/assumption sensitivity, not confidence intervals or equal input forces.')
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
