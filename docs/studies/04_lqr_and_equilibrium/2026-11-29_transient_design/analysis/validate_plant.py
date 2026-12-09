"""Command-to-wheel validation on held-out hardware runs; no force identification."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
SOURCES={
 'hold10':ROOT/'experiments/2026-11-29_equilibrium_v2/analysis/first_hardware/on_heavy_arrays.npz',
 'hold20':ROOT/'experiments/2026-11-29_equilibrium_v2_hold20/analysis/main.npz',
 'hold60':ROOT/'experiments/2026-11-29_equilibrium_v2_hold60/analysis/main.npz'}
FREE={'hold10':[(73.1,79.1),(103.3,109.3)],'hold20':[(73.5,79.5),(134.3,140.3)],'hold60':[(124.1,130.1),(230.5,236.5)]}

def uniform(path):
    d=dict(np.load(path));t=(d['tick']-d['tick'][0])*.002
    tg=np.arange(t[0],t[-1],.002)
    z={k:np.interp(tg,t,v) for k,v in d.items()}
    z['t']=tg
    z['omega']=z['wheel_rpm']*np.pi/30+z['rate_rad_s']
    return z

def lp(x,tau):
    if tau<=0:return x.copy()
    a=-np.expm1(-.002/tau);y=np.empty_like(x);y[0]=x[0]
    for k in range(1,len(x)):y[k]=y[k-1]+a*(x[k]-y[k-1])
    return y

def samples(z,tau):
    filt=lp(z['torque_cmd_nm'],tau)
    # Nonoverlapping 40 ms windows. Integral form avoids raw wheel differentiation.
    n=len(filt)//20;use=n*20
    u=filt[:use].reshape(n,20).mean(axis=1)
    w=z['omega'][:use].reshape(n,20).mean(axis=1)
    s=np.tanh(z['omega'][:use]/.5).reshape(n,20).mean(axis=1)
    dy=(z['omega'][19:use:20]-z['omega'][0:use:20])/.038
    tt=z['t'][:use].reshape(n,20).mean(axis=1)
    ok=(tt>20)&(abs(u)>.035)
    x=np.column_stack([u,s,w,np.ones(n)])
    return x[ok],dy[ok],tt[ok],u[ok]

def score(y,p):
    return dict(rmse_rad_s2=float(np.sqrt(np.mean((y-p)**2))),
                r2=float(1-np.sum((y-p)**2)/np.sum((y-np.mean(y))**2)))

def body_samples(z,label,tau):
    # Match the same two 3 Hz poles on all terms before integral fitting.
    # This avoids differentiating quantized raw gyro at 10 Hz bandwidth.
    smooth=lambda v:lp(lp(v,1/(2*np.pi*3)),1/(2*np.pi*3))
    u=smooth(lp(z['torque_cmd_nm'],tau));theta=smooth(z['observer_estimate_rad']);rate=smooth(z['rate_rad_s'])
    xall=[];yall=[]
    for lo,hi in FREE[label]:
        # 100 ms integral intervals; segment intercept absorbs the unmeasured
        # equilibrium angle without fitting an arbitrary time-varying load.
        ids=np.flatnonzero((z['t']>=lo)&(z['t']<hi));ids=ids[:len(ids)//50*50].reshape(-1,50)
        xx=np.column_stack([theta[ids].mean(axis=1),u[ids].mean(axis=1)])
        yy=(rate[ids[:,-1]]-rate[ids[:,0]])/.098
        xall.append(xx-xx.mean(axis=0));yall.append(yy-yy.mean())
    return np.vstack(xall),np.hstack(yall)

def main():
    data={k:uniform(v) for k,v in SOURCES.items()};rows=[]
    for tau in np.arange(.002,.042,.002):
        x,y,_,_=samples(data['hold20'],tau);coef=np.linalg.lstsq(x,y,rcond=None)[0]
        rows.append((np.mean((y-x@coef)**2),tau,coef))
    _,tau,coef=min(rows,key=lambda v:v[0]);result=dict(train='hold20',tau_s=float(tau),coefficients=coef.tolist(),command_effective_inertia=float(1/coef[0]),runs={})
    fig,ax=plt.subplots(1,3,figsize=(13,4),layout='constrained')
    for a,(label,z) in zip(ax,data.items()):
        x,y,t,u=samples(z,tau);pred=x@coef
        xn,yn,_,_=samples(z,.017307894547610267)
        nominal=xn[:,0]/.0085858655257334
        result['runs'][label]=dict(fit=score(y,pred),old_nominal=score(yn,nominal),n=len(y),
            high_command_fit=score(y[abs(u)>1],pred[abs(u)>1]) if np.any(abs(u)>1) else None)
        a.scatter(y,pred,s=5,alpha=.45);a.plot([-220,220],[-220,220],color='gray',ls=':');a.set_title(label)
        a.set_xlabel('Measured interval wheel acceleration rad/s2');a.set_ylabel('Predicted rad/s2');a.grid(alpha=.2)
    body=[]
    for tauq in np.arange(.002,.032,.002):
        x,y=body_samples(data['hold20'],'hold20',tauq);coefb=np.linalg.lstsq(x,y,rcond=None)[0]
        body.append((np.mean((y-x@coefb)**2),tauq,coefb))
    _,tauq,coefb=min(body,key=lambda v:v[0])
    result['body_release_check']=dict(train='hold20',tau_s=float(tauq),g_over_j=float(coefb[0]),minus_inverse_j=float(coefb[1]),segments=FREE,runs={})
    for label,z in data.items():
        x,y=body_samples(z,label,tauq);xn,yn=body_samples(z,label,.006303516482802221)
        result['body_release_check']['runs'][label]=dict(refit=score(y,x@coefb),
            old_nominal=score(yn,xn@np.array([59.93549340390091/3.145597741926155,-1/3.145597741926155])))
    fig.savefig(OUT/'wheel_validation.png',dpi=150);plt.close(fig)
    (OUT/'wheel_validation.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
