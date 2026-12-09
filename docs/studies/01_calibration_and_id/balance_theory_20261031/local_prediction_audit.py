"""Output-only local forecasts, whole-run validation, no physical parameter claim.

Uses causal nonoverlapping angle averages, followed by autoregression of angle
increments. No whole-record centering, future filtering, or gap interpolation.
Forecasts see only the history preceding each origin. Models cannot predict
unknown future disturbances or establish causal responses to controller changes.
"""
import json
from pathlib import Path
import numpy as np
import analyze as a


def blocks(d, divider, dt, width):
    n = round(width / dt)
    return [d['roll_deg'][lo:lo+((hi-lo)//n)*n].reshape(-1,n).mean(axis=1)
            for lo,hi in a.segments(d,divider,dt) if hi-lo >= 20*n]


def fit(parts, order):
    xs,ys=[],[]
    for y in parts:
        dy=np.diff(y)
        for j in range(order,len(dy)):
            xs.append(dy[j-order:j][::-1]);ys.append(dy[j])
    X=np.asarray(xs);Y=np.asarray(ys)
    return np.linalg.lstsq(X,Y,rcond=1e-10)[0]


def forecast(history, coef, steps):
    z=list(history[-len(coef):]);total=0.
    for _ in range(steps):
        v=float(np.dot(coef,z[-len(coef):][::-1]));z.append(v);total+=v
    return total


def evaluate(parts,coef,steps,dt):
    errors=[];persist=[];linear=[]
    order=len(coef)
    for y in parts:
        dy=np.diff(y)
        for j in range(order,len(y)-steps,max(1,steps)):
            target=y[j+steps]-y[j]
            prediction=forecast(dy[j-order:j],coef,steps)
            errors.append(prediction-target)
            persist.append(target)
            # Linear extrapolation from preceding ~0.2 s, no future data.
            n=max(1,round(.2/dt));n=min(n,j)
            linear.append((y[j]-y[j-n])*steps/n-target)
    return dict(n=len(errors),rmse_deg=float(np.sqrt(np.mean(np.square(errors)))),
                persistence_rmse_deg=float(np.sqrt(np.mean(np.square(persist)))),
                linear_rmse_deg=float(np.sqrt(np.mean(np.square(linear)))))


def main():
    groups={'rate9_angle13':['006','007','008'],
            'rate8_angle13':['009','0010','0011']}
    cache={}
    for ids in groups.values():
        for ident in ids:
            name='run_test_'+ident+'.csv'
            s,d,q=a.read_run(a.ROOT/'experiments/balance_legacy/raw'/name)
            cache[name]=(s,d)
    results=[]
    for group,ids in groups.items():
        names=['run_test_'+i+'.csv' for i in ids]
        for dt in (.04,.08,.12):
            byrun={name:blocks(cache[name][1],cache[name][0].divider,.004,dt) for name in names}
            for order in (2,4,8,12):
                for hold in names:
                    train=[p for name,parts in byrun.items() if name!=hold for p in parts]
                    coef=fit(train,order)
                    roots=np.roots(np.r_[1.,-coef])
                    poles=np.log(roots.astype(complex))/dt
                    modes=[dict(real=float(s.real),hz=float(s.imag/(2*np.pi)))
                           for s in poles if .2<s.imag/(2*np.pi)<2]
                    scores={}
                    for horizon in (.5,1.,2.):
                        steps=round(horizon/dt)
                        scores[str(horizon)]=dict(actual_horizon_s=steps*dt,
                            **evaluate(byrun[hold],coef,steps,dt))
                    results.append(dict(group=group,dt=dt,order=order,holdout=hold,
                        coef=coef.tolist(),max_root_modulus=float(abs(roots).max()),
                        descriptive_modes=modes,scores=scores))
    out=dict(method=__doc__,excluded=['run_test_0013.csv'],results=results)
    (Path(__file__).parent/'local_prediction_audit.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
    for group in groups:
        print(group)
        for dt in (.04,.08,.12):
            for order in (2,4,8,12):
                rr=[r for r in results if r['group']==group and r['dt']==dt and r['order']==order]
                ratios={h:round(float(np.mean([r['scores'][h]['rmse_deg']/r['scores'][h]['persistence_rmse_deg'] for r in rr])),3)
                        for h in ('0.5','1.0','2.0')}
                print(dt,order,ratios,'modes',[[[round(s['real'],2),round(s['hz'],2)] for s in r['descriptive_modes']] for r in rr])


if __name__=='__main__':
    main()
