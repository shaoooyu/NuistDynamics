"""Cross-run validation of wheel current/friction model; no plant-gain tuning."""
from pathlib import Path
import json
import numpy as np
import analyze as a
from scipy import integrate,optimize


def rows_for(p,dt,h=.5):
    out=[];n=round(h/dt);edge=round(.08/dt)
    for lo in range(edge,len(p['t'])-n-edge,n):
        hi=lo+n
        if max(abs(p['torque_cmd_nm'][lo:hi+1]))>1.2 or max(abs(p['wheel_rpm'][lo:hi+1]))>800:continue
        sl=slice(lo,hi+1);w=p['relative_omega'][sl];sg=np.tanh(w/.5)
        X=[integrate.trapezoid(p['iq_a'][sl],dx=dt),-integrate.trapezoid(sg,dx=dt),-integrate.trapezoid(w,dx=dt),h]
        basis={str(v):-float(integrate.trapezoid(sg*np.exp(-(w/v)**2),dx=dt)) for v in (1,2,4,8,12,20,30,50)}
        out.append(dict(X=X,basis=basis,y=a.JW*(p['omega'][hi]-p['omega'][lo])))
    return out


def fit(X,y,physical=False):
    scales=np.linalg.norm(X,axis=0);xx=X/scales
    if physical:
        lo=np.zeros(X.shape[1]);lo[3]=-np.inf
        coef=optimize.lsq_linear(xx,y,bounds=(lo,np.full(X.shape[1],np.inf)),tol=1e-12).x/scales
    else:coef=np.linalg.lstsq(xx,y,rcond=None)[0]/scales
    return coef


def score(y,p):
    return dict(r2=float(1-np.sum((y-p)**2)/np.sum((y-y.mean())**2)),rmse_momentum=float(np.sqrt(np.mean((y-p)**2))))


def main():
    runs={}
    for n in range(6,13):
        name=f'run_test_{n:03d}.csv' if n<10 else f'run_test_00{n}.csv'
        s,d,q=a.read_run(a.ROOT/'experiments/balance_legacy/raw'/name)
        parts=a.prepare(d,s.divider,.004)
        runs[name]=[r for p in parts for r in rows_for(p,.004)]
    results={}
    for model in ['linear_free','linear_physical']+[f'stribeck_{v}' for v in (1,2,4,8,12,20,30,50)]:
        byrun={}
        for name,rows in runs.items():
            X=np.array([r['X']+([r['basis'][model.split('_')[1]]] if model.startswith('stribeck') else []) for r in rows]);y=np.array([r['y'] for r in rows])
            byrun[name]=(X,y)
        X=np.concatenate([x for x,y in byrun.values()]);y=np.concatenate([y for x,y in byrun.values()])
        coef=fit(X,y,model!='linear_free')
        cv={}
        for hold,(xt,yt) in byrun.items():
            xx=np.concatenate([x for n,(x,y) in byrun.items() if n!=hold]);yy=np.concatenate([y for n,(x,y) in byrun.items() if n!=hold])
            c=fit(xx,yy,model!='linear_free');cv[hold]=dict(coef=c.tolist(),**score(yt,xt@c))
        results[model]=dict(coef=coef.tolist(),train=score(y,X@coef),cross_validation=cv,
                            mean_cv_rmse=float(np.mean([x['rmse_momentum'] for x in cv.values()])))
    (a.OUT/'actuator_validation.json').write_text(json.dumps(dict(horizon_s=.5,flywheel_only_inertia=a.JW,
        warning='Scale uncertainty from rotor/hub inertia, sensor timing and current calibration; Stribeck parameters are empirical.',models=results),indent=2),encoding='utf-8')
    for name,r in results.items():print(name,np.round(r['coef'],7),r['train'],r['mean_cv_rmse'])


if __name__=='__main__':main()
