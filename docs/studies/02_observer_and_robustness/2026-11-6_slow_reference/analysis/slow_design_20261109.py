"""Conditional slow-loop design at latest K106/Rlow15; frozen old plant set.
This tests a model hypothesis, not identification of low-frequency plant truth.
"""
from pathlib import Path
import importlib.util,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('slow_design_joint',ROOT/'experiments/2026-11-6_070_identification/analyze_joint.py')
j=importlib.util.module_from_spec(spec);spec.loader.exec_module(j)
p=ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz'
models=np.load(p)['members']
c=dict(K=106.,R=8.,Rlow=15.,shelf_hz=2.5,V=.0036414/106)
rows=[];wc=2*np.pi*.1
for ki in [7.2828e-7,1.1e-6,1.27449e-6,1.5e-6,1.8207e-6]:
    checks=[]
    for duty in [.6,.75,.9,1.]:
        decays=[]
        for model in models:
            _,(den,b,wd,cfden,dl)=j.prior.poles(model,c)
            qn=np.polymul([1,0],[model[7],1]);nl=np.array([-.001,1])
            wt=np.polyadd(np.polymul(b,np.polymul(cfden,nl)),np.polymul(np.polymul(qn,wd),np.polymul(cfden,np.polysub(dl,nl))))
            poly=np.polyadd(np.polymul(den,[1,wc,0]),-c['K']*ki*duty*wc*wt)
            sf=2j*np.pi*np.array([.005,.01,.05,.1,.55])
            pq,pw,pt=j.prior.components(model,sf);lag=(1-.001*sf)/(1+.001*sf)
            direct=1-c['K']*pt-j.prior.cf(c,sf,digital=False)*pq-(.0036414+c['K']*ki*duty*wc/(sf*(sf+wc)))*(lag*(pw-pq)+pq)
            common=np.polymul(np.polymul(b,wd),np.polymul(np.polymul(cfden,dl),[1,wc,0]))
            assert np.allclose(np.polyval(poly,sf)/np.polyval(common,sf),direct,rtol=1e-7,atol=1e-8)
            decays.append(-max(np.roots(poly).real))
        checks.append(dict(duty=duty,stable_models=int(sum(np.asarray(decays)>0)),model_count=len(models),
            dominant_time_constant_s=np.quantile(1/np.array(decays),[0,.5,1]).tolist(),
            quasistatic_tau_s=.0036414/(106*ki*duty)))
    rows.append(dict(ki=ki,rate_limit_starts_rpm=np.deg2rad(.002)/ki*30/np.pi,
        quasi_static_time_from_200_to_50_rpm_s=np.log(4)*.0036414/(106*ki*.75),checks=checks))
result=dict(config=c,model_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),model_count=len(models),rows=rows,
    caveats=['Models fitted at 0.55/0.70 Hz before observer v3, not newly validated low-frequency physics.',
        'Duty is a constant equivalent-gain scenario, not a theorem for switched admission.',
        'Observer dynamics, clipping, slew limiting, equilibrium drift and hand input are not added to this linear sweep.',
        'Passing every finite candidate is not a probability of real stability.'],
    reference_per_100rpm_deg=.0036414/106*(100*np.pi/30)*180/np.pi,
    zero_offset_capacity_rpm=.1*np.pi/180*106/.0036414*30/np.pi)
(OUT/'slow_design_20261109.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
print(json.dumps(result,indent=2))
