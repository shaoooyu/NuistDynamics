"""Offline fast-loop gain sweep on frozen grey-box model members.

Reads the previous model ensemble without re-fitting. No firmware mutations.
All frequency/step comparisons describe assumed linear command-equivalent models.
"""
from pathlib import Path
import json
import importlib.util
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
SOURCE=OUT.parent/'model_ensemble_20261102'
source=json.loads((SOURCE/'results.json').read_text(encoding='utf-8'))
members=np.load(SOURCE/'model_members.npz')
pool=members['relaxed']
names=['G','J','Jw','Tq','Tw','alpha','Tzero','Tpole']
reps=np.array([[row['parameters'][key] for key in names] for row in source['representatives']])
BASE=np.array([104.04,9.,.00005]) # K, R, speedP; W = K*speedP
f=np.unique(np.r_[np.geomspace(.15,3.,360),.55,.7,1.6,2.2,3.])
s=2j*np.pi*f

def components(models, freq=f):
    z=2j*np.pi*np.asarray(freq)[None,:]
    g,j,jw,tq,tw,a,tz,tp=[models[:,i,None] for i in range(8)]
    pq=z/((g-j*z*z)*(1+tq*z))
    pw=1/(jw*z*(1+tw*z))
    pt=pq/z*a*(1+tz*z)/(1+tp*z)
    return pq,pw,pt

def poly_parts(models):
    parts=[]
    for g,j,jw,tq,tw,a,tz,tp in models:
        body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
        wheel=np.polymul([jw,0],[tw,1])
        terms=[np.polymul(body,wheel),-a*np.polymul([tz,1],wheel),
               -np.polymul(np.polymul([1,0],[tp,1]),wheel),-body]
        parts.append([np.pad(term,(7-len(term),0)) for term in terms])
    return np.array(parts)

def poles(parts, gains):
    k,r,sp=gains
    coefs=parts[:,0]+k*parts[:,1]+r*parts[:,2]+k*sp*parts[:,3]
    return [np.roots(np.trim_zeros(row,'f')) for row in coefs]

def values(comp,gains):
    k,r,sp=gains;w=k*sp
    pq,pw,pt=comp;den=1-k*pt-r*pq-w*pw
    return dict(motor_rate=pq/den,external_rate=-pq*(1-w*pw)/den,
                external_angle=-pt*(1-w*pw)/den,
                motor_wheel=pw/den,external_wheel=-pw*(k*pt+r*pq)/den,
                motor_command=1/den)

def context(models):
    comp=components(models);parts=poly_parts(models)
    base=values(comp,BASE)
    base_peak={key:np.max(abs(v),axis=1) for key,v in base.items()}
    base_decay=np.array([-max(z.real) for z in poles(parts,BASE)])
    return comp,parts,base_peak,base_decay

def evaluate(gains,ctx,details=False):
    comp,parts,base_peak,base_decay=ctx
    roots=poles(parts,gains)
    decay=np.array([-max(z.real) for z in roots])
    k,r,sp=gains
    result=dict(K=float(k),R=float(r),W=float(k*sp),roll_kp=float(k/r),rate_kp=float(r),speed_kp=float(sp),
                stable_members=int(np.sum(decay>0)),total_members=len(decay),
                min_decay=float(decay.min()),worst_decay_ratio=float(np.min(decay/base_decay)),
                direct_rate_noise_gain_ratio=float((r+k*sp)/(BASE[1]+BASE[0]*BASE[2])),
                direct_angle_noise_gain_ratio=float(k/BASE[0]),
                equilibrium_bias_speed_ratio=float(BASE[2]/sp))
    if np.any(decay<=0):
        result['score']=None
        return result
    resp=values(comp,gains)
    for key,v in resp.items():
        ratio=np.max(abs(v),axis=1)/base_peak[key]
        result[key+'_peak_ratio_range']=[float(ratio.min()),float(ratio.max())]
    # Separate objectives retained in JSON; minimax is a declared initial ranking.
    result['score']=max(result[key+'_peak_ratio_range'][1] for key in ['motor_rate','external_rate','external_angle'])
    result['trial_eligible']=bool(r<=11 and k<=1.2*BASE[0] and
        result['worst_decay_ratio']>=.9 and
        result['motor_wheel_peak_ratio_range'][1]<=1.15 and
        result['external_wheel_peak_ratio_range'][1]<=1.15 and
        result['motor_command_peak_ratio_range'][1]<=1.15 and
        result['equilibrium_bias_speed_ratio']<=1.12)
    if details:
        tones=components_from_existing(comp)
        target=values(tones,gains);baseline=values(tones,BASE)
        result['profile11_rate_peak_deg_s_ranges']=(.006*abs(target['motor_rate'])*180/np.pi).T.tolist()
        result['profile11_rate_gain_ratio_ranges']=[[float(row.min()),float(row.max())] for row in abs(target['motor_rate']/baseline['motor_rate']).T]
        result['representative_poles']=[[[float(z.real),float(z.imag)] for z in zz] for zz in roots[:5]]
    return result

def components_from_existing(comp):
    idx=[int(np.argmin(abs(f-v))) for v in [.55,.7,3.]]
    return tuple(v[:,idx] for v in comp)

rep_ctx=context(reps)
grid=[]
for k in np.arange(75.,160.1,5.):
    for r in np.arange(7.,18.1,.5):
        for sp in np.arange(35,65.1,5)*1e-6:
            grid.append(evaluate(np.array([k,r,sp]),rep_ctx))
eligible=sorted([x for x in grid if x.get('trial_eligible')],key=lambda x:x['score'])
# Preserve diverse branches, not just dozens of nearly identical minimax points.
shortlist=eligible[:15]
for lo,hi in [(75,95),(100,110),(115,125)]:
    shortlist+=sorted([x for x in eligible if lo<=x['K']<=hi and abs(x['speed_kp']-.00005)<1e-10],key=lambda x:x['score'])[:5]
unique={tuple(x[k] for k in ['K','R','speed_kp']):x for x in shortlist}
full_ctx=context(pool)
verified=[evaluate(np.array(key),full_ctx) for key in unique]
verified.sort(key=lambda x:x['score'] if x['score'] is not None else 1e6)

# Ready-to-enter candidates are evaluated with their actual six-decimal UI values.
# Their final selection is reviewed against the full-grid results below.
trial_specs=[('A',9.,11.56,.00005),('S1',10.,10.404,.00005),
             ('S2',11.,9.458,.00005),('K110_R11',11.,10.0,.00005),
             ('S3',11.,10.909,.00005),('K95_R11',11.,95/11,.00005),
             ('R12',12.,8.67,.00005)]
trials=[]
for label,r,roll,sp in trial_specs:
    roll=round(roll,6);gain=np.array([r*roll,r,sp])
    result=evaluate(gain,full_ctx,True);result['label']=label
    # Correct representative roots use the chosen five models, not pool order.
    result['representative_poles']=[[[float(z.real),float(z.imag)] for z in zz] for zz in poles(rep_ctx[1],gain)]
    arr=np.array(result['profile11_rate_peak_deg_s_ranges'])
    result['profile11_rate_peak_deg_s_ranges']=np.array([arr.min(axis=1),arr.max(axis=1)]).T.tolist()
    trials.append(result)

# Independent frequency-point recalculation from measured recent A data.
# Assumes unchanged local plant and stable retuned loop; does not certify stability.
ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('qualify',ROOT/'experiments/2026-11-1_multisine/analysis/qualify_models.py')
qualify=importlib.util.module_from_spec(spec);spec.loader.exec_module(qualify)
records=[]
for path in ['damping_aba','damping_repeats']:
    records+=json.loads((ROOT/'experiments/2026-11-2_three_tone/analysis'/path/'summary.json').read_text())['records']
recent_a=[x for x in records if x['name'] in ['profile_011_A','profile_011_A2-2']]
assert len(recent_a)==2
for row in trials:
    pts=[];periods=[]
    for rec in recent_a:
        ratio=qualify.retune(rec,row['rate_kp'],row['roll_kp'],row['speed_kp'])
        pts.append(ratio)
        periods.extend([qualify.retune(rec,row['rate_kp'],row['roll_kp'],row['speed_kp'],i) for i in range(5)])
    row['measured_retune_ratio_ranges']=np.array([np.min(pts,axis=0),np.max(pts,axis=0)]).T.tolist()
    row['measured_retune_period_ratio_ranges']=np.array([np.min(periods,axis=0),np.max(periods,axis=0)]).T.tolist()

# Algebra checks: positive-feedback denominator and ideal state-space both inputs.
p0=np.array([[60.,3.4,.0086,0,0,1,0,0]])
test_comp=components(p0,[.1,.55,3.]);test_parts=poly_parts(p0)
for gains in [BASE,np.array([120.,11.,.000045]),np.array([90.,8.,.000065])]:
    k,r,sp=gains;w=k*sp
    state=np.array([[0,1,0],[(60-k)/3.4,-r/3.4,-w/3.4],[k/.0086,r/.0086,w/.0086]])
    assert np.allclose(np.sort_complex(np.linalg.eigvals(state)),np.sort_complex(poles(test_parts,gains)[0]))
    res=values(test_comp,gains)
    for i,ff in enumerate([.1,.55,3.]):
        direct=np.linalg.solve(2j*np.pi*ff*np.eye(3)-state,np.array([[0,0],[-1/3.4,1/3.4],[1/.0086,0]]))
        assert np.allclose(direct[1],[res['motor_rate'][0,i],res['external_rate'][0,i]])
        assert np.allclose(direct[2],[res['motor_wheel'][0,i],res['external_wheel'][0,i]])
    old=values(test_comp,BASE)
    pq,pw,pt=test_comp;old_den=1-BASE[0]*pt-BASE[1]*pq-BASE[0]*BASE[2]*pw
    delta=(k-BASE[0])*pt/old_den+(r-BASE[1])*pq/old_den+(w-BASE[0]*BASE[2])*pw/old_den
    assert np.allclose(res['motor_rate']/old['motor_rate'],1/(1-delta))

output=dict(model_source=str(SOURCE),representatives=source['representatives'],
    grid=dict(K=[75,160,5],R=[7,18,.5],speedP_micro=[35,65,5],count=len(grid)),
    frequency_range_hz=[.15,3],frequency_points=len(f),
    objective='Minimize the worst model-wise ratio of band peak motor rate, external rate, external angle against A.',
    screening='First trial: R<=11, K<=1.2*A, decay>=0.9*A, motor/external wheel and command peaks<=1.15*A, DC offset speed<=1.12*A. Analyst choices, not physical safety bounds.',
    grid_results=grid,full_set_shortlist=verified,trial_candidates=trials,
    measured_recalculation_sources=[x['name'] for x in recent_a],
    caveats=['Finite grey-box set does not cover all hardware uncertainty.',
             '0.15-3 Hz outside measured tones is model extrapolation.',
             'Direct noise gain ratios are feedthrough proxies, not predicted broadband RMS.',
             'Frequency peaks are sampled, not analytic H-infinity bounds.',
             'Motor injection and body disturbance are different inputs.',
             'No slow reference or new momentum-management function enabled.'])
(OUT/'scan_results.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf-8')
print('Grid',len(grid),'eligible',len(eligible))
print('Full-set leading candidates',json.dumps(verified[:8],indent=2))
print('Trial candidates',json.dumps(trials,indent=2))

fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
fixed=[x for x in grid if abs(x['speed_kp']-.00005)<1e-10]
kk=np.arange(75.,160.1,5.);rr=np.arange(7.,18.1,.5)
data=np.array([x['score'] if x['score'] is not None else np.nan for x in fixed]).reshape(len(kk),len(rr))
im=axes[0].pcolormesh(rr,kk,data,shading='nearest',vmin=.3,vmax=1.5,cmap='viridis_r')
fig.colorbar(im,ax=axes[0],label='Worst band-peak ratio / A')
axes[0].set_xlabel('R');axes[0].set_ylabel('K');axes[0].set_title('5 representative models; speedP=0.00005')
for row in trials:
    if row['label'] in ['A','S1','S2','S3']:
        axes[0].plot(row['R'],row['K'],'rx');axes[0].annotate(row['label'],(row['R'],row['K']),xytext=(4,4),textcoords='offset points')
        resp=values(full_ctx[0],[row['K'],row['R'],row['speed_kp']])
        for ax,key in zip(axes[1:],['motor_rate','external_rate']):
            mag=abs(resp[key])*180/np.pi
            line=ax.plot(f,np.median(mag,axis=0),label=row['label'])[0]
            ax.fill_between(f,mag.min(axis=0),mag.max(axis=0),color=line.get_color(),alpha=.09)
for ax,title in zip(axes[1:],['Motor injection -> rate','Equivalent body torque -> rate']):
    ax.set_yscale('log');ax.set_xlabel('Frequency (Hz)');ax.set_ylabel('(deg/s) / command-equivalent Nm')
    ax.set_title(title);ax.legend();ax.grid(alpha=.2)
fig.savefig(OUT/'gain_scan.png',dpi=150);plt.close(fig)
