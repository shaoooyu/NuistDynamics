"""Summarize the LP8 speed-P experiment without refitting physical parameters.

Run after analyze_manual.py and fit_ringdown.py (primary, _full and _rate).
Quiet windows are observed low-motion windows, not confirmed absence of contact.
"""
from pathlib import Path
import io,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
manual=json.loads((OUT/'manual_results.json').read_text())['records']
fits={tag:json.loads((OUT/('ringdown'+tag+'.json')).read_text())['records'] for tag in ['', '_full', '_rate']}
pool=np.load(ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
conditioned=np.load(ROOT/'experiments/2026-11-2_manual_disturbance/analysis/conditioned_models.npz')['source_indices']
tf=.002/(2*np.tan(np.pi*8*.002))

def poles(p,k,r,w):
    g,j,jw,tq,tw,alpha,tz,tp=p
    body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
    wheel=np.polymul([jw,0],[tw,1])
    den=np.polyadd(np.polymul(body,wheel),-k*alpha*np.polymul([tz,1],wheel))
    den=np.polyadd(den,-w*body)
    den=np.polyadd(np.polymul(den,[tf,1]),-r*np.polymul(np.polymul([1,0],[tp,1]),wheel))
    # Cross-check characteristic polynomial with independent transfer evaluation.
    s=2j*np.pi*np.array([.55,.7,1.6,2.2])
    pq=s/((g-j*s*s)*(1+tq*s));pw=1/(jw*s*(1+tw*s))
    pt=pq/s*alpha*(1+tz*s)/(1+tp*s)
    assert np.allclose(np.polyval(den,s)/(np.polyval(body,s)*np.polyval(wheel,s)*(1+tf*s)),
                       1-k*pt-r*pq/(1+tf*s)-w*pw,rtol=1e-9,atol=1e-9)
    z=np.roots(np.trim_zeros(den,'f'))
    z=max([v for v in z if .15<v.imag/(2*np.pi)<3],key=lambda v:v.real)
    # Exact digital filter, evaluated at z_d=exp(s*Ts), with continuous plant.
    # This is a filter-approximation check, not a fully sampled-data plant model.
    def exact(ss):
        pq=ss/((g-j*ss*ss)*(1+tq*ss));pw=1/(jw*ss*(1+tw*ss))
        pt=pq/ss*alpha*(1+tz*ss)/(1+tp*ss)
        e=np.exp(-ss*.002);ff=.04789820313*(1+e)/(1-.90420359374*e)
        return 1-k*pt-r*ff*pq-w*pw
    zz=z
    for _ in range(8):
        h=1e-5;zz-=exact(zz)/((exact(zz+h)-exact(zz-h))/(2*h))
    assert abs(exact(zz))<1e-8
    return [z.imag/(2*np.pi),-z.real],abs(zz-z)

def stats(v):
    return [float(np.min(v)),float(np.median(v)),float(np.max(v))]

results=[];preds=[];compatible=np.ones(len(pool),dtype=bool)
fig,axes=plt.subplots(3,2,figsize=(13,11),layout='constrained')
for ri,rec in enumerate(manual):
    lines=(OUT.parent/'raw'/(rec['name']+'.csv')).read_text().splitlines()
    head=next(x for x in lines if x.startswith('tick,')).split(',')
    d=dict(zip(head,np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',').T))
    t=(d['ms']-d['ms'][0])*.001;ids=np.floor(t/.1+1e-6).astype(int);n=np.bincount(ids)
    tt=np.bincount(ids,weights=t)/n
    angle=np.bincount(ids,weights=d['roll_rad']*180/np.pi)/n
    rate=np.bincount(ids,weights=d['rate_rad_s']*180/np.pi)/n
    quiet=[]
    for lo in np.arange(0,98,2):
        mask=(tt>=lo)&(tt<lo+2)
        # Same fixed criteria for each file; reject local motion even if the
        # stronger manual-event detector did not label a small push.
        if np.max(abs(rate[mask]))>.15 or np.ptp(angle[mask])>.03:continue
        mm=(t>=lo)&(t<lo+2);wheel=d['wheel_rpm'][mm]
        slope=np.polyfit(t[mm]-lo,wheel,1)[0]
        quiet.append(dict(start_s=float(lo),wheel_mean_rpm=float(wheel.mean()),
            wheel_slope_rpm_s=float(slope),roll_mean_deg=float(np.mean(d['roll_rad'][mm])*180/np.pi),
            vbus_mean_v=float(d['vbus_mv'][mm].mean()*.001)))
    summ={}
    for tag,rr in fits.items():
        fs=rr[ri]['fits']
        summ[tag or 'primary']={key:stats([v[key] for v in fs]) for key in ['frequency_hz','decay_per_s','damping_ratio','relative_to_signal_std']}
        summ[tag or 'primary']['events']=len(fs)//2
        summ[tag or 'primary']['median_decay_by_exclusion']={str(ex):float(np.median([v['decay_per_s'] for v in fs if v['excluded_initial_s']==ex])) for ex in [1.,1.5]}
    primary=fits[''][ri]['fits']
    for ff in primary:
        if ff['excluded_initial_s']!=1.5:continue
        mask=(tt>=ff['window_start_s']-1e-7)&(tt<=ff['window_end_s']+1e-7)
        x=tt[mask]-tt[mask][0];y=angle[mask];env=np.exp(-ff['decay_per_s']*x)
        mat=np.column_stack([np.ones(len(x)),x,env*np.cos(2*np.pi*ff['frequency_hz']*x),env*np.sin(2*np.pi*ff['frequency_hz']*x)])
        beta=np.linalg.lstsq(mat,y,rcond=None)[0];ampl=np.hypot(beta[2],beta[3])
        axes[ri,0].plot(x,(y-beta[0]-beta[1]*x)/ampl,lw=1,alpha=.65,label=f"event {ff['event_index']}")
    xx=np.linspace(0,4,100);sigma=summ['primary']['median_decay_by_exclusion']['1.5']
    for sign in [-1,1]:axes[ri,0].plot(xx,sign*np.exp(-sigma*xx),'k--',lw=1)
    axes[ri,0].set_title(rec['name']+' : drift-removed / fitted amplitude')
    axes[ri,0].set_ylabel('Normalized reported roll');axes[ri,0].set_xlabel('Seconds after fit start (event + 1.5 s)')
    axes[ri,0].legend(fontsize=7,ncol=3)
    axes[ri,1].plot(t,d['wheel_rpm'],lw=.5,color='gray')
    axes[ri,1].scatter([v['start_s']+1 for v in quiet],[v['wheel_mean_rpm'] for v in quiet],s=15,color='tab:blue',label='Low-motion 2 s windows')
    axes[ri,1].set_xlabel('Recording time (s)');axes[ri,1].set_ylabel('Wheel rpm');axes[ri,1].legend(fontsize=8)
    tu=rec['tuning'];r=tu['rate_kp'];k=r*tu['roll_kp'];w=k*tu['speed_kp']
    pred=[];checks=[]
    for p in pool:
        pp,err=poles(p,k,r,w);pred.append(pp);checks.append(err)
    pred=np.array(pred);preds.append(pred)
    lim=fits[''][ri]['summary'];flo,fhi=lim['frequency_hz_range'];slo,shi=lim['decay_per_s_range']
    ok=(pred[:,0]>=flo)&(pred[:,0]<=fhi)&(pred[:,1]>=slo)&(pred[:,1]<=shi);compatible&=ok
    results.append(dict(name=rec['name'],speedP=tu['speed_kp'],fit_summaries=summ,
        descriptive_recovery_s=stats([e['first_1s_in_fixed_band_after_candidate_s'] for e in rec['events'] if e['first_1s_in_fixed_band_after_candidate_s'] is not None]),
        quiet_windows=quiet,quiet_summary=dict(count=len(quiet),
            wheel_means_rpm=stats([v['wheel_mean_rpm'] for v in quiet]),
            absolute_wheel_slopes_rpm_s=stats([abs(v['wheel_slope_rpm_s']) for v in quiet]),
            roll_means_deg=stats([v['roll_mean_deg'] for v in quiet]),
            vbus_mean_v=stats([v['vbus_mean_v'] for v in quiet])),
        frozen524=dict(frequency_hz=stats(pred[:,0]),sigma=stats(pred[:,1]),compatible_count=int(ok.sum())),
        frozen90=dict(frequency_hz=stats(pred[conditioned,0]),sigma=stats(pred[conditioned,1]),compatible_count=int(ok[conditioned].sum())),
        exact_filter_vs_continuous_max_pole_difference=float(max(checks))))
for ax in axes.flat:ax.grid(alpha=.2)
fig.savefig(OUT/'recovery_and_wheel.png',dpi=145);plt.close(fig)
result=dict(records=results,frozen_joint_compatible=int(compatible.sum()),
    predicted_same_model_sigma_deltas_vs_speed50=[stats(v[:,1]-preds[0][:,1]) for v in preds[1:]],
    method='Primary: pre75s, 1/1.5s exclusion, 5.5s end; supplementary full100s and raw-rate fits. Low-motion windows: fixed nonoverlapping 2s, every 100ms rate bin <=0.15deg/s and roll bin range <=0.03deg. They do not establish no contact or common equilibrium. No new model conditioning or retuning of plant parameters.')
(OUT/'probe_summary.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
for rr in results:
    print(rr['name'],json.dumps({k:v for k,v in rr.items() if k not in ['quiet_windows','name']},ensure_ascii=False))
print('joint-compatible',result['frozen_joint_compatible'],'sigma deltas',result['predicted_same_model_sigma_deltas_vs_speed50'])
