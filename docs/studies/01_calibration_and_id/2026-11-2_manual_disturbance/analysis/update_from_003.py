"""Condition an existing model sample on manual ringdown ranges; compare low-band controls.
No confidence-coverage or high-frequency certification is implied.
"""
from pathlib import Path
import json
import numpy as np

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
members=np.load(ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
rd=json.loads((OUT/'ringdown.json').read_text())['records']
manual={x['name']:x for x in json.loads((OUT/'manual_results.json').read_text())['records']}

def terms(p,k,r,sp):
    g,j,jw,tq,tw,a,tz,tp=p
    body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]));wheel=np.polymul([jw,0],[tw,1])
    cl=np.polyadd(np.polymul(body,wheel),-k*a*np.polymul([tz,1],wheel))
    cl=np.polyadd(cl,-r*np.polymul(np.polymul([1,0],[tp,1]),wheel))
    cl=np.polyadd(cl,-k*sp*body)
    return np.trim_zeros(cl,'f'),wheel

compatible=np.ones(len(members),dtype=bool);per_record=[]
for rec in rd:
    tu=manual[rec['name']]['tuning'];k=tu['rate_kp']*tu['roll_kp'];r=tu['rate_kp'];sp=tu['speed_kp']
    lim=rec['summary'];flo,fhi=lim['frequency_hz_range'];slo,shi=lim['decay_per_s_range']
    ok=[]
    for p in members:
        roots=np.roots(terms(p,k,r,sp)[0]);z=max([v for v in roots if .15<v.imag/(2*np.pi)<3],key=lambda v:v.real)
        ok.append(flo<=z.imag/(2*np.pi)<=fhi and slo<=-z.real<=shi)
    compatible&=ok;per_record.append(dict(name=rec['name'],compatible_count=int(sum(ok))))
pool=members[compatible]
assert len(pool)>0
f=np.unique(np.r_[np.geomspace(.15,3,500),.55,.7,1.6,2.2]);s=2j*np.pi*f
time=np.r_[np.arange(0,20,.02),np.arange(20,60.001,.1)]

def eval_one(p,k,r,sp):
    den,wheel=terms(p,k,r,sp);poles=np.roots(den)
    assert max(poles.real)<0
    osc=max([z for z in poles if .1<z.imag/(2*np.pi)<3],key=lambda z:z.real)
    g,j,jw,tq,tw,a,tz,tp=p;w=k*sp
    pq=s/((g-j*s*s)*(1+tq*s));pw=1/(jw*s*(1+tw*s));pt=pq/s*a*(1+tz*s)/(1+tp*s)
    cl=1-k*pt-r*pq-w*pw
    # Equivalent body-torque impulse; no measured push amplitude is asserted.
    theta_num=-a*np.polymul([tz,1],np.polyadd(wheel,[-w]))
    omega_num=-np.polyadd(k*a*np.array([tz,1]),r*np.polymul([1,0],[tp,1]))
    def impulse(num):
        res=np.polyval(num,poles)/np.polyval(np.polyder(den),poles)
        y=np.sum(res[:,None]*np.exp(poles[:,None]*time),axis=0)
        assert np.max(abs(y.imag))<1e-8
        return y.real
    theta=impulse(theta_num);omega=impulse(omega_num)
    peak=max(abs(theta));above=np.flatnonzero(abs(theta)>.05*peak)
    settle=time[above[-1]+1] if above[-1]+1<len(time) else time[-1]
    above_w=np.flatnonzero(abs(omega)>.05*max(abs(omega)))
    settle_w=time[above_w[-1]+1] if above_w[-1]+1<len(time) else time[-1]
    return dict(sigma=float(-osc.real),freq=float(osc.imag/(2*np.pi)),slow_decay=float(-max(poles.real)),
        motor_rate_peak=float(max(abs(pq/cl))),external_angle_peak=float(max(abs(-pt*(1-w*pw)/cl))),
        impulse_angle_peak=float(peak),impulse_angle_5pct_time=float(settle),impulse_wheel_peak=float(max(abs(omega))),impulse_wheel_5pct_time=float(settle_w))

choices=[('A',9,11.56,.00005),('S1',10,10.404,.00005),('S2',11,9.458,.00005),
         ('V1',9,11.56,.000045),('V2',9,11.56,.00004),('V3',10,10.404,.000045),
         ('K95_R9',9,10.555556,.00005),('K95_R10',10,9.5,.00005),('K110_R10',10,11,.00005)]
base=[eval_one(p,104.04,9,.00005) for p in pool]
results=[]
for name,r,pp,sp in choices:
    vals=[eval_one(p,r*pp,r,sp) for p in pool]
    ranges={key:[min(v[key] for v in vals),float(np.median([v[key] for v in vals])),max(v[key] for v in vals)] for key in vals[0]}
    ratios={key:[min(v[key]/b[key] for v,b in zip(vals,base)),max(v[key]/b[key] for v,b in zip(vals,base))] for key in ['motor_rate_peak','external_angle_peak','impulse_angle_peak','impulse_angle_5pct_time','impulse_wheel_peak','impulse_wheel_5pct_time']}
    # Expanded 524-member check of linear stability, not hardware safety.
    margins=[-max(np.roots(terms(p,r*pp,r,sp)[0]).real) for p in members]
    results.append(dict(name=name,rateP=r,rollP=pp,speedP=sp,K=r*pp,W=r*pp*sp,
        ranges_min_median_max=ranges,ratios_to_A_min_max=ratios,
        expanded_stable_count=int(sum(v>0 for v in margins)),expanded_min_decay=float(min(margins)),
        bias_wheel_ratio=.00005/sp))

# Check external-body impulse transfer algebra against an independent ideal
# state-space resolvent, including wheel output. Then broaden V1/V2 checks.
p0=np.array([60.,3.4,.0086,0,0,1,0,0])
for k,r,sp in [(104.04,9,.00005),(104.04,9,.00004),(104.04,10,.000045)]:
    w=k*sp;den,wheel=terms(p0,k,r,sp)
    ntheta=-np.polyadd(wheel,[-w]);nomega=-np.array([r,k])
    aa=np.array([[0,1,0],[(60-k)/3.4,-r/3.4,-w/3.4],[k/.0086,r/.0086,w/.0086]])
    for ff in [.1,.55,2]:
        ss=2j*np.pi*ff;out=np.linalg.solve(ss*np.eye(3)-aa,[0,1/3.4,0])
        assert np.allclose(out[[0,2]],[np.polyval(ntheta,ss)/np.polyval(den,ss),np.polyval(nomega,ss)/np.polyval(den,ss)])
broad=[]
base_broad=[eval_one(p,104.04,9,.00005) for p in members]
for name,sp in [('V1',.000045),('V2',.00004)]:
    vals=[eval_one(p,104.04,9,sp) for p in members]
    broad.append(dict(name=name,ratios_to_A={key:[min(v[key]/b[key] for v,b in zip(vals,base_broad)),max(v[key]/b[key] for v,b in zip(vals,base_broad))] for key in ['external_angle_peak','impulse_angle_peak','impulse_angle_5pct_time','impulse_wheel_peak','impulse_wheel_5pct_time']}))
result=dict(source_members=524,per_record=per_record,joint_compatible_count=len(pool),
    parameter_ranges=dict(zip(['G','J','Jw','Tq','Tw','alpha','Tzero','Tpole'],np.array([pool.min(axis=0),pool.max(axis=0)]).T.tolist())),
    selection='Predicted dominant complex pole inside each record observed range, no added padding. Descriptive set conditioning, NOT confidence set. Range sensitivity and correlated parameters remain.',
    candidates=results,expanded_524_checks=broad,checks='External body torque transfer agrees with ideal three-state resolvent for three controllers and three frequencies.',
    caveats=['Only low-frequency assumed models evaluated. No high-frequency diagnosis or stability certification.',
             'Same model must pass A, S1 and S2 ranges; initial 524 samples remain available.',
             'Impulse is synthetic equivalent body torque; input scale cancels only in same-model ratios.',
             '5% impulse settling uses each response own peak, through 60s; not measured human-push settling.'])
(OUT/'low_frequency_update.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
np.savez_compressed(OUT/'conditioned_models.npz',members=pool,source_indices=np.flatnonzero(compatible))
print('Joint compatible',len(pool),per_record)
for x in results:print(x['name'],'sigma/f',x['ranges_min_median_max']['sigma'],x['ranges_min_median_max']['freq'],'ratios',x['ratios_to_A_min_max'],'bias',x['bias_wheel_ratio'])
