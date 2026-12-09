"""Empirically constrained model families, held-out validation and test design.

Fits nominal-command equivalents, not physical COM or guaranteed uncertainty.
Training: original profile 11/12, low two frequencies. All later runs held out.
"""
from pathlib import Path
import importlib.util
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
EXP=ROOT/'experiments/2026-11-2_three_tone/analysis'
OLD=ROOT/'experiments/2026-11-1_multisine/analysis'
spec=importlib.util.spec_from_file_location('m',OLD/'qualify_models.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
train=json.loads((EXP/'summary.json').read_text())['records']
all_records={r['name']:r for r in train}
for path in [EXP/'damping_aba/summary.json',EXP/'damping_repeats/summary.json']:
    all_records.update({r['name']:r for r in json.loads(path.read_text())['records']})
test=[r for n,r in all_records.items() if n not in {x['name'] for x in train}]
FREQ=np.array([.55,.7])
K=9*11.5600004;R=9.;W=K*5.00000679e-5
# Assumed search bounds, wider than central fits; not confidence limits.
NAMES=['G','J','Jw','Tq','Tw','alpha','Tzero','Tpole']
LOW=np.array([25,1.5,.0080,0,0,.94,0,0])
HIGH=np.array([90,6.5,.0092,.025,.035,1.06,.025,.025])

def responses(p,f,k=K,r=R,wgain=W):
    p=np.atleast_2d(p);s=2j*np.pi*np.asarray(f)[None,:]
    g,j,jw,tq,tw,alpha,tz,tp=[p[:,i,None] for i in range(8)]
    pq=s/((g-j*s*s)*(1+tq*s))
    pw=1/(jw*s*(1+tw*s))
    pt=pq/s*alpha*(1+tz*s)/(1+tp*s)
    den=1-k*pt-r*pq-wgain*pw
    return {'Pq':pq,'Pw':pw,'Ptheta':pt,'Hq':pq/den,'Hw':pw/den,
            'Hq_external':-pq*(1-wgain*pw)/den,
            'Hw_external':-pw*(k*pt+r*pq)/den,'den':den}

obs=[m.data(r) for r in train]
centers={key:np.mean([d[source][:2] for d in obs],axis=0) for key,source in [('Pq','P_q'),('Pw','P_wheel')]}
radii={}
for key,source,floor in [('Pq','P_q',.02),('Pw','P_wheel',.01)]:
    samples=np.array([m.data(r,p)[source][:2] for r in train for p in range(5)])
    radii[key]=np.maximum(floor,np.quantile(abs(samples/centers[key]-1),.95,axis=0))
h_targets=[d['H_q'][:2] for d in obs]
h_radii=[np.maximum(.10,np.quantile(abs(np.array([m.data(r,p)['H_q'][:2] for p in range(5)])/target-1),.95,axis=0)) for r,target in zip(train,h_targets)]
# Ideal positive-inertia wheel transfer lies on the negative imaginary ray.
# Its distance to a measured complex center has this magnitude-independent bound.
ideal_wheel_lower_bound=abs(centers['Pw'].real)/abs(centers['Pw'])

def constraint_error(p, expansion=1.):
    rr=responses(p,FREQ)
    e=np.maximum(np.max(abs(rr['Pq']/centers['Pq']-1)/(radii['Pq']*expansion),axis=1),
                 np.max(abs(rr['Pw']/centers['Pw']-1)/(radii['Pw']*expansion),axis=1))
    for target,rad in zip(h_targets,h_radii):
        e=np.maximum(e,np.max(abs(rr['Hq']/target-1)/(rad*expansion),axis=1))
    return e

def characteristic(p,k=K,r=R,wgain=W,ki=0.):
    g,j,jw,tq,tw,a,tz,tp=p
    body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
    wheel=np.polymul([jw,0],[tw,1])
    cl=np.polyadd(np.polymul(body,wheel),-k*a*np.polymul([tz,1],wheel))
    cl=np.polyadd(cl,-r*np.polymul(np.polymul([1,0],[tp,1]),wheel))
    cl=np.polyadd(cl,-wgain*body)
    if ki:
        cl=np.polyadd(np.polymul([1,0],cl),-k*ki*body)
    return np.trim_zeros(cl,'f')

def pole_margin(p,k=K,r=R,wgain=W,ki=0.):
    return float(-np.max(np.roots(characteristic(p,k,r,wgain,ki)).real))

rng=np.random.default_rng(20261102)
families={}; expanded={};counts={}
for family in ['M0_ideal','M1_lags','M2_angle_chain']:
    kept=[];loose=[];best=1e9
    for _ in range(20):
        p=LOW+rng.random((50000,8))*(HIGH-LOW)
        if family=='M0_ideal':p[:,3:5]=0
        if family!='M2_angle_chain':p[:,5]=1;p[:,6:8]=0
        e=constraint_error(p);best=min(best,float(e.min()))
        kept.append(p[e<=1]);loose.append(p[(e>1)&(e<=1.5)])
    strict=np.concatenate(kept);wide=np.concatenate(loose)
    # Observed baseline is stable; reject members unstable under its known gains.
    strict=strict[np.array([pole_margin(p)>0 for p in strict],dtype=bool)]
    wide=wide[np.array([pole_margin(p)>0 for p in wide],dtype=bool)]
    families[family]=strict;expanded[family]=wide
    counts[family]={'sampled':1000000,'strict_stable':len(strict),'additional_1_5x_stable':len(wide),'best_normalized_error':best}
    print(family,counts[family],flush=True)
pool=np.concatenate([p for p in families.values() if len(p)])
assert len(pool)>0,'No model family fits: retain rejection rather than widen silently'
family_labels=np.concatenate([np.repeat(name,len(p)) for name,p in families.items() if len(p)])
relaxed_pool=np.concatenate([pool]+[p for p in expanded.values() if len(p)])

# Six representative members: parameter extremes and a medoid-like central member.
scaled=(pool-LOW)/(HIGH-LOW)
indices=[int(np.argmin(np.sum((scaled-np.median(scaled,axis=0))**2,axis=1))),
         int(np.argmin(pool[:,1])),int(np.argmax(pool[:,1])),
         int(np.argmin(pool[:,0])),int(np.argmax(pool[:,0])),int(np.argmax(pool[:,4]))]
indices=list(dict.fromkeys(indices))
for family in families:
    candidates_idx=np.flatnonzero(family_labels==family)
    if len(candidates_idx) and not any(family_labels[i]==family for i in indices):
        local=scaled[candidates_idx]
        indices.append(int(candidates_idx[np.argmin(np.sum((local-np.median(local,axis=0))**2,axis=1))]))
representatives=pool[indices]
reps=[]
for i,p in enumerate(representatives):
    reps.append(dict(id=f'C{i+1}',family=str(family_labels[indices[i]]),parameters=dict(zip(NAMES,map(float,p))),
       baseline_poles=[[float(v.real),float(v.imag)] for v in np.roots(characteristic(p))]))

validation=[]
validation_errors=[]
for rec in test:
    d=m.data(rec);t=rec['tuning'];k=t['rate_kp']*t['roll_kp'];w=k*t['speed_kp']
    rr=responses(pool,d['f'],k,t['rate_kp'],w)
    err=abs(rr['Hq']/d['H_q']-1)
    validation_errors.append(err)
    component=abs(rr['Pq']/d['P_q']-1)
    validation.append(dict(name=rec['name'],frequencies_hz=d['f'].tolist(),
          closed_complex_error_quantiles=np.quantile(err,[0,.5,1],axis=0).tolist(),
          body_complex_error_quantiles=np.quantile(component,[0,.5,1],axis=0).tolist(),
          best_single_member_low_two_max_error=float(np.min(np.max(err[:,:2],axis=1))),
          representative_low_two_max_errors=np.max(err[indices,:2],axis=1).tolist(),
          note='Min is a set compatibility check, not a selected model validation. All members retained.'))
validation_errors=np.array(validation_errors)
worst_low=np.max(validation_errors[:,:,:2],axis=(0,2))
worst_all=np.max(validation_errors,axis=(0,2))
joint_validation=dict(best_single_member_worst_low_two_error=float(worst_low.min()),
    best_single_member_worst_all_three_error=float(worst_all.min()),
    members_with_all_low_two_errors_below_20pct=int(np.sum(worst_low<=.20)),
    members_with_all_low_two_errors_below_30pct=int(np.sum(worst_low<=.30)),
    note='Retrospective optimistic best member, not prospectively selected validation.')

# Candidate feedbacks are analytic comparisons only, not upload recommendations.
candidates=[('A',K,9,W,0),('B',K,9.5,W,0),('R10_fixed_KW',K,10,W,0),
            ('R12_fixed_KW',K,12,W,0),('W_up_20pct',K,9,W*1.2,0),
            ('slow_reference_ki_1e-6',K,9,W,1e-6)]
candidate_results=[]
for name,k,r,w,ki in candidates:
    margins=np.array([pole_margin(p,k,r,w,ki) for p in pool])
    relaxed_margins=np.array([pole_margin(p,k,r,w,ki) for p in relaxed_pool])
    rr=responses(pool,FREQ,k,r,w)
    base=responses(pool,FREQ)
    ratios=abs(rr['Hq']/base['Hq'])
    candidate_results.append(dict(name=name,K=k,R=r,W=w,ki=ki,
           stable_members=int(np.sum(margins>0)),total_members=len(pool),
           pole_margin_min=float(margins.min()),pole_margin_median=float(np.median(margins)),
           relaxed_stable_members=int(np.sum(relaxed_margins>0)),relaxed_total_members=len(relaxed_pool),
           relaxed_pole_margin_min=float(relaxed_margins.min()),
           injection_gain_ratio_range=np.array([ratios.min(axis=0),ratios.max(axis=0)]).tolist() if not ki else None,
           steady_rpm_for_0_05deg_sensor_bias=0. if ki else float(-k/w*.05*np.pi/180*30/np.pi),
           caveat='Small-signal finite assumed family only; no saturation, no 23Hz mode, no global stability proof.'))

# Design grid on the existing 0.05 Hz harmonic lattice. Score combines model
# spread with historical neighboring-bin background, not a formal information bound.
design_f=np.arange(.15,2.201,.05)
resp=responses(pool,design_f)
legacy_records=json.loads((OLD/'existing_data_review/summary.json').read_text())['records']
legacy_a=[r for r in legacy_records if r['name'] in ['profile_009','profile_010','profile_009_A2']]
old_f=np.array([v['frequency_hz'] for v in legacy_a[0]['fourier']['rate_rad_s']])
background=np.median([[v['adjacent_unexcited_rms'] for v in r['fourier']['rate_rad_s']] for r in legacy_a],axis=0)
bg=np.interp(design_f,old_f,background)
std=np.sqrt(np.mean(abs(resp['Hq']-resp['Hq'].mean(axis=0))**2,axis=0))*180/np.pi
score=.006*std/bg
relaxed_resp=responses(relaxed_pool,design_f)
relaxed_std=np.sqrt(np.mean(abs(relaxed_resp['Hq']-relaxed_resp['Hq'].mean(axis=0))**2,axis=0))*180/np.pi
design=[dict(frequency_hz=float(f),spread_deg_s_at_6mNm=float(.006*sd),historical_neighbor_deg_s=float(b),
             score=float(sc),predicted_peak_deg_s_range=[float(lo),float(hi)]) for f,sd,b,sc,lo,hi in
        zip(design_f,std,bg,score,.006*abs(resp['Hq']).min(axis=0)*180/np.pi,.006*abs(resp['Hq']).max(axis=0)*180/np.pi)]
for row,sd in zip(design,relaxed_std):
    row['relaxed_set_score']=float(.006*sd/row['historical_neighbor_deg_s'])

# Synthetic sensor/reference offset experiment. This is not a replay of a real run.
# For an additive measured-angle bias b, wheel/b = K*body/Dcl. With
# z_dot=-ki*Omega and u=K*(theta+b-z)+..., wheel/b = K*s*body/(s*Dcl-K*ki*body).
def rational_step(num,den,t):
    poles=np.roots(den)
    assert np.max(poles.real)<0
    derivative=np.polyder(den)
    dc=np.polyval(num,0)/np.polyval(den,0)
    residues=np.polyval(num,poles)/(poles*np.polyval(derivative,poles))
    yy=dc+np.sum(residues[:,None]*np.exp(poles[:,None]*t),axis=0)
    assert np.max(abs(yy.imag))<1e-6
    return yy.real

time=np.unique(np.r_[np.linspace(0,10,1001),np.linspace(10,300,1161)])
assert np.allclose(rational_step([2],[3,1],time),2*(1-np.exp(-time/3)))
bias_curves={}
for label,ki in [('A',0.),('slow_reference',1e-6)]:
    yy=[]
    for p in pool:
        g,j,jw,tq,tw,a,tz,tp=p
        body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
        num=K*body
        if ki:num=np.polymul(num,[1,0])
        y=rational_step(num,characteristic(p,ki=ki),time)*(.05*np.pi/180)*30/np.pi
        assert abs(y[0])<1e-5
        yy.append(y)
    bias_curves[label]=np.array(yy)
bias_results={label:dict(peak_abs_rpm_range=[float(np.max(abs(yy),axis=1).min()),float(np.max(abs(yy),axis=1).max())],
    final_300s_rpm_range=[float(yy[:,-1].min()),float(yy[:,-1].max())]) for label,yy in bias_curves.items()}
fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
for ax in axes:
    for label,yy in bias_curves.items():
        ax.fill_between(time,yy.min(axis=0),yy.max(axis=0),alpha=.2)
        ax.plot(time,np.median(yy,axis=0),label=label)
    ax.set_xlabel('Time (s)');ax.set_ylabel('Absolute wheel speed (rpm)');ax.grid(alpha=.2)
axes[0].set_xlim(0,10);axes[1].set_xlim(0,300);axes[1].legend()
fig.suptitle('Synthetic +0.05 deg measurement bias step; 37 assumed linear models, no saturation')
fig.savefig(OUT/'bias_step.png',dpi=150);plt.close(fig)

# Checks independent of candidate search: ideal cubic equals earlier derivation;
# external force and motor disturbance transfers match a direct 3-state inverse.
p0=np.array([60.,3.4,.0086,0,0,1,0,0])
poly=characteristic(p0);poly=poly/poly[0]
assert np.allclose(poly,[1,R/3.4-W/.0086,(K-60)/3.4,W*60/(3.4*.0086)])
A=np.array([[0,1,0],[(60-K)/3.4,-R/3.4,-W/3.4],[K/.0086,R/.0086,W/.0086]])
bb=np.array([0,-1/3.4,1/.0086]);ee=np.array([0,1/3.4,0]);rr=responses(p0,FREQ)
for i,f in enumerate(FREQ):
    mat=2j*np.pi*f*np.eye(3)-A
    assert np.allclose(np.linalg.solve(mat,bb)[1],rr['Hq'][0,i])
    assert np.allclose(np.linalg.solve(mat,ee)[1],rr['Hq_external'][0,i])
ki_check=1e-6
augmented=np.zeros((4,4));augmented[:3,:3]=A
augmented[1,3]=K/3.4;augmented[2,3]=-K/.0086;augmented[3,2]=-ki_check
body0=np.array([-3.4,0,60.])
num_bias=np.polymul(K*body0,[1,0])
den_bias=characteristic(p0,ki=ki_check)
for f in [.01,.55,2.2]:
    s=2j*np.pi*f
    state_response=np.linalg.solve(s*np.eye(4)-augmented,np.r_[K*bb,0])[2]
    assert np.allclose(state_response,np.polyval(num_bias,s)/np.polyval(den_bias,s))

result={'training_records':[r['name'] for r in train],'training_frequencies_hz':FREQ.tolist(),
        'search_bounds':dict(zip(NAMES,zip(LOW.tolist(),HIGH.tolist()))),
        'constraints':{'Pq_relative_radius':radii['Pq'].tolist(),'Pw_relative_radius':radii['Pw'].tolist(),
                       'Hq_record_radii':[v.tolist() for v in h_radii],
                       'interpretation':'Empirical 95th percentile descriptive envelopes with declared floors, not 95% statistical confidence.'},
        'family_counts':counts,'strict_parameter_ranges':dict(zip(NAMES,zip(pool.min(axis=0).tolist(),pool.max(axis=0).tolist()))),
        'ideal_wheel_min_relative_errors':ideal_wheel_lower_bound.tolist(),
        'ideal_wheel_min_normalized_errors':(ideal_wheel_lower_bound/radii['Pw']).tolist(),
        'relaxed_parameter_ranges':dict(zip(NAMES,zip(relaxed_pool.min(axis=0).tolist(),relaxed_pool.max(axis=0).tolist()))),
        'relaxed_total_members':len(relaxed_pool),
        'representatives':reps,'held_out_validation':validation,'candidate_feedbacks':candidate_results,
        'joint_held_out_validation':joint_validation,'synthetic_bias_step':bias_results,
        'experiment_design':design,'checks':'Ideal cubic, two input channels and augmented bias transfer checked against direct state-space solve; residue step solver checked on known first-order response',
        'warnings':['Finite randomized search can miss feasible members; count is not probability.',
                    'Model structures and search bounds are assumptions; surviving ranges are not proven physical limits.',
                    'No high-frequency vibration diagnosis; omitted dynamics prevent a hardware stability certificate.',
                    'Do not treat the best fitting member per validation record as one globally validated model.']}
np.savez_compressed(OUT/'model_members.npz',strict=pool,relaxed=relaxed_pool,family=family_labels,**families)
(OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')

fig,axes=plt.subplots(1,3,figsize=(15,4.7),layout='constrained')
for family,p in families.items():
    if len(p):axes[0].scatter(p[:,0],p[:,1],s=5,alpha=.25,label=family)
for i,p in enumerate(representatives):axes[0].plot(p[0],p[1],'ko');axes[0].annotate(f'C{i+1}',(p[0],p[1]),xytext=(5,5),textcoords='offset points')
axes[0].set_xlabel('Command-equivalent G (Nm/rad)');axes[0].set_ylabel('Command-equivalent J (kg m²)');axes[0].legend(fontsize=8)
for i,p in enumerate(representatives):
    hh=responses(p,design_f)['Hq'][0]
    axes[1].semilogy(design_f,abs(hh)*180/np.pi,label=f'C{i+1}')
axes[1].set_xlabel('Frequency (Hz)');axes[1].set_ylabel('Predicted rate / injection ((deg/s)/Nm)');axes[1].legend(fontsize=8)
axes[2].plot(design_f,score);axes[2].set_xlabel('Frequency (Hz)');axes[2].set_ylabel('Model spread / historical neighbor amplitude at 6 mNm')
for ax in axes:ax.grid(alpha=.2)
for ax in axes[1:]:
    for f in FREQ:ax.axvline(f,color='gray',ls=':',lw=1)
fig.suptitle('Assumed model families constrained by original 11/12; later runs held out')
fig.savefig(OUT/'ensemble.png',dpi=150);plt.close(fig)
print('Strict ranges',result['strict_parameter_ranges'])
print('Candidates',candidate_results)
print('Top design',sorted(design,key=lambda v:v['score'],reverse=True)[:8])
print('Validation',validation)
