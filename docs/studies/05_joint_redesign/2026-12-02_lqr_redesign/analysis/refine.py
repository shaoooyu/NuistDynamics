"""Refine actual gain space and solve new DAREs near useful DC targets."""
import json,sys
import numpy as np
import design as d
sys.path.insert(0,str(d.ROOT/'build/lqr_design_deps'))
from scipy.optimize import least_squares


def main():
    path=d.OUT/'synthesis.json';data=json.loads(path.read_text());prior={r['name'] for r in data['candidates']}
    models,_=d.j.models();plants=[d.j.s.r.v2.plant(models[i]) for i in data['main_stability_model_ids']]
    rows=[];rng=np.random.default_rng(3492)
    # Physical-unit absolute designs around newly discovered direct region.
    for i in range(32):
        dc=rng.uniform([125,40,.009],[165,57,.0145]);tau=rng.uniform(.048,.075);m=np.exp(-.002/tau)
        rows.append(dict(name=f'R{i:02}',kind='direct_refined',gains=[m,*(dc*(1-m)).tolist()],dc=dc.tolist(),tau=tau))
    # Target gain-space balance, still require each output be an actual DARE solve.
    targets=[(140,40,.009,.055),(140,50,.012,.060),(160,45,.012,.055),(125,40,.010,.060)]
    bounds=(np.log([.08,.15,80,.3,30]),np.log([8,40,8000,2,100000]))
    for mi,model in enumerate(data['design_models']):
        for ti,(angle,rate,wheel,tau) in enumerate(targets):
            target=np.array([angle,rate,wheel,1-np.exp(-.002/tau)])
            def residual(logw):
                g,_=d.synthesize(model,np.exp(logw));v=np.r_[g[1:]/(1-g[0]),1-g[0]]
                return np.log(v/target)
            solved=least_squares(residual,np.log([.5,2,500,1,3000]),bounds=bounds,max_nfev=100,xtol=1e-8,ftol=1e-8,gtol=1e-8)
            weights=np.exp(solved.x);g,audit=d.synthesize(model,weights)
            rows.append(dict(name=f'Q{mi}_{ti}',kind='DARE_refined',gains=g.tolist(),design_model=model,weights=weights.tolist(),audit=audit,
                target_dc_tau=[angle,rate,wheel,tau],target_log_error=solved.fun.tolist()))
    for row in rows:
        gain=row['gains'];m,a,q,w=gain
        row['dc']=(np.array(gain[1:])/(1-m)).tolist()
        row['noise_ratios']=[float(d.noise(gain,f)/d.noise(d.J1,f)) for f in (3,8,20,40,80)]
        row['main_radius_max']=max(d.radius(gain,p) for p in plants)
        row['admitted']=bool(0<m<1 and a>(1-m)*.85*59.9354934 and min(a,q,w)>0 and max(row['noise_ratios'][1:])<=1.30 and row['main_radius_max']<1)
    data['candidates']=[r for r in data['candidates'] if r['name'] not in {x['name'] for x in rows}]+rows
    path.write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf8')
    names=[r['name'] for r in rows if r['admitted']]
    # Include admitted, previously unsampled DARE designs with substantial wheel feedback.
    selected={r['name'] for r in data['selected']}
    names += [r['name'] for r in data['candidates'] if r['kind']=='DARE' and r['admitted'] and r['name'] not in selected and 110<r['dc'][0]<190 and r['dc'][1]>28 and r['dc'][2]>.005]
    print('REFINED',names,flush=True);d.run(names=names,stem='refined')


if __name__=='__main__':main()
