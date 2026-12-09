"""Check identifiability and ideal feedback algebra using audited responses.

This is an offline theory audit, not a physical calibration or a stability certificate.
"""
from pathlib import Path
import importlib.util
import itertools
import json
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
BASE=ROOT/'experiments/2026-11-2_three_tone/analysis'
old=ROOT/'experiments/2026-11-1_multisine/analysis'
spec=importlib.util.spec_from_file_location('models',old/'qualify_models.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
records={}
for path in [BASE/'summary.json',BASE/'damping_aba/summary.json',BASE/'damping_repeats/summary.json']:
    for r in json.loads(path.read_text())['records']:
        records[r['name']]=r
prior=json.loads((old/'existing_data_review/model_review.json').read_text())
G=prior['frozen_body']['G_nm_per_rad'];J=prior['frozen_body']['J_kg_m2']
Jw=prior['frozen_wheel']['J_command_equivalent_kg_m2']
freq=np.array([.55,.7,3.]); w=2*np.pi*freq
z=G+J*w*w
S=np.column_stack([G/z,J*w*w/z])
out={'reference_equivalent_model':{'G':G,'J':J,'Jw':Jw},
     'frequencies_hz':freq.tolist(),'log_magnitude_sensitivity_G_J':S.tolist(),
     'condition_number_low_two':float(np.linalg.cond(S[:2])),
     'condition_number_three_equal_quality':float(np.linalg.cond(S)),
     'records':[],'illustrative_5percent_gain_perturbations':[],
     'ideal_feedback':[],'checks':{}}
for name,r in records.items():
    d=m.data(r); low=d['f']<1
    assert np.count_nonzero(low)==2 and len(d['f'])==3
    item={'name':name,'low_two_fit':m.body_fit(d,low),'all_three_fit':m.body_fit(d,np.ones(3,dtype=bool)),
          'low_two_period_fits':[m.body_fit(m.data(r,p),low) for p in range(5)]}
    out['records'].append(item)
for eps in itertools.product([-.05,.05],repeat=2):
    zp=z[:2]/(1+np.array(eps))
    g,j=np.linalg.solve(np.column_stack([np.ones(2),w[:2]**2]),zp)
    out['illustrative_5percent_gain_perturbations'].append(dict(gain_errors=list(eps),G=float(g),J=float(j)))

def feedback_coeffs(g,j,jw,k,r,wgain):
    return np.array([1,r/j-wgain/jw,(k-g)/j,wgain*g/(j*jw)])

K=9*11.5600004;W=K*5.00000679e-5
for R in [9.,9.5]:
    coeff=feedback_coeffs(G,J,Jw,K,R,W)
    poles=np.roots(coeff)
    out['ideal_feedback'].append(dict(K=K,R=R,W=W,
        ideal_R_min=float(W*K*J/(Jw*(K-G))),coefficients=coeff.tolist(),
        poles=[[float(p.real),float(p.imag)] for p in poles]))

# Verify the cubic and its Routh conditions against the state matrix over
# varied positive examples. This verifies algebra, not applicability to hardware.
for g,j,jw,k,r,wgain in itertools.product([30.,60.],[2.,4.],[.008,.009],[50.,105.],[3.,9.],[.003,.006]):
    A=np.array([[0,1,0],[g/j,0,0],[0,0,0]],dtype=float)
    B=np.array([0,-1/j,1/jw])
    F=np.array([k,r,wgain])
    cl=A+np.outer(B,F)
    coeff=feedback_coeffs(g,j,jw,k,r,wgain)
    assert np.allclose(np.poly(cl),coeff,rtol=1e-10,atol=1e-10)
    actual=bool(np.max(np.linalg.eigvals(cl).real)<-1e-9)
    theoretical=bool(k>g and r>wgain*k*j/(jw*(k-g)))
    assert actual==theoretical
out['checks']['state_matrix_polynomial_and_routh']=True
# A slow reference state z_dot=-ki*Omega adds a fourth pole. Check the
# derived quartic independently against the augmented state matrix.
R=9.
D=R/J-W/Jw;A=(K-G)/J;B0=W*G/(J*Jw);C=K/Jw;E=K*G/(J*Jw)
ideal_ki_bound=(D*A*B0-B0**2)/(D*B0*C+D**2*E)
for ki in [0,.1*ideal_ki_bound,.8*ideal_ki_bound,1.2*ideal_ki_bound,2*ideal_ki_bound]:
    acl=np.zeros((4,4));acl[:3,:3]=np.array([[0,1,0],[G/J,0,0],[0,0,0]])+np.outer([0,-1/J,1/Jw],[K,R,W])
    acl[:3,3]=np.array([0,-1/J,1/Jw])*(-K)
    acl[3,2]=-ki
    poly=np.array([1,D,A-C*ki,B0,E*ki])
    assert np.allclose(np.poly(acl),poly,rtol=1e-10,atol=1e-10)
    assert bool(np.max(np.linalg.eigvals(acl).real)<-1e-9)==bool(0<ki<ideal_ki_bound)
out['checks']['slow_reference_quartic_and_routh']=True
# Exact synthetic two-point recovery.
g,j=np.linalg.solve(np.column_stack([np.ones(2),w[:2]**2]),z[:2])
assert np.allclose([g,j],[G,J],rtol=1e-12)
out['checks']['synthetic_two_point_recovery']=True
speed_p=5e-5
out['ideal_bias_to_wheel_rpm']=[dict(angle_error_deg=a,
    wheel_rpm_magnitude=float((a*np.pi/180)/speed_p*30/np.pi)) for a in [.01,.03,.05,.1]]
(OUT/'identifiability.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
print('Sensitivity condition',out['condition_number_low_two'],out['condition_number_three_equal_quality'])
print('Reference gain +/-5% sensitivity',out['illustrative_5percent_gain_perturbations'])
for r in out['records']:
    b=r['low_two_fit'];fits=r['low_two_period_fits']
    print(r['name'],'G/J',round(b['G_nm_per_rad'],2),round(b['J_kg_m2'],3),
          'period G',round(min(v['G_nm_per_rad'] for v in fits),2),round(max(v['G_nm_per_rad'] for v in fits),2),
          'period J',round(min(v['J_kg_m2'] for v in fits),3),round(max(v['J_kg_m2'] for v in fits),3))
print('Ideal poles',out['ideal_feedback'])
