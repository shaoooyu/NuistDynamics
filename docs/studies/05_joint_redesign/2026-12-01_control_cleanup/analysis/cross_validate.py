"""Cross-record momentum-balance identification. Read-only on source captures.

Conditional prediction uses measured theta/q; it is NOT a free closed-loop
simulation. The held-out equilibrium offset is obtained from a disjoint tail.
No regression sample-level confidence interval is claimed for correlated data.
"""
from pathlib import Path
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
CASES = [
    ('EQ2', '2026-11-29_equilibrium_v2_hold60/20261129_225124_973035_EQ2_W15_hold60_693f9c.csv', [(118,132),(222,238)]),
    ('P1', '2026-11-30_fast_profiles/20261130_215048_040548_FAST_P1_on_hold60_4e59f9.csv', [(138,152),(238,252)]),
    ('P2', '2026-11-30_fast_profiles/20261130_221454_475382_FAST_P2_on_hold60_same_object_70aa9b.csv', [(118,132),(218,232)]),
    ('P2_heavy', '2026-11-30_fast_profiles/20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv', [(122,138),(218,234)]),
]
JW = .0085858655257334  # conditional conversion only; not measured total inertia


def integral(x,t):
    return np.r_[0., np.cumsum((x[1:]+x[:-1])*.5*np.diff(t))]


def load(path):
    wanted = ['tick','ms','mode','observer_estimate_rad','rate_rad_s','wheel_rpm','torque_cmd_nm']
    with path.open(encoding='utf-8-sig') as f:
        for line in f:
            if line.startswith('tick,'):
                cols=line.strip().split(',')
                break
        values=np.loadtxt(f,delimiter=',',usecols=[cols.index(c) for c in wanted],ndmin=2)
    d=dict(zip(wanted,values.T))
    d['time']=(d['ms']-d['ms'][0])*.001
    return d


def window(d,start,end,angle):
    m=(d['time']>=start)&(d['time']<=end)&(d['mode']==2)
    t=d['time'][m];q=d['rate_rad_s'][m];theta=d['observer_estimate_rad'][m]
    assert len(t)>100 and np.all(np.diff(t)>0) and np.max(np.diff(t))<.05
    if angle=='gyro': theta=theta[0]+integral(q,t)
    omega=d['wheel_rpm'][m]*np.pi/30+q
    # Center theta to separate the nuisance zero from physical coefficients.
    T=t-t[0];X=np.column_stack((integral(theta-theta[0],t),-(q-q[0])))
    return dict(t=t,T=T,X=X,y=omega-omega[0],theta=theta,q=q,omega=omega,
                missing_fraction=float(1-len(t)/(d['tick'][m][-1]-d['tick'][m][0]+1)))


def project(w):
    T=w['T']; X=w['X'];y=w['y']
    # Remove each event's unknown constant bias, not a shared absolute zero.
    xp=X-np.outer(T,T@X/(T@T));yp=y-T*(T@y/(T@T))
    weight=max(float(np.sqrt(np.mean(y*y))),1e-8)*np.sqrt(len(y))
    return xp/weight,yp/weight


def fit(events):
    blocks=[project(e['w']) for e in events]
    X=np.vstack([b[0] for b in blocks]);y=np.concatenate([b[1] for b in blocks])
    coef=np.linalg.lstsq(X,y,rcond=None)[0]
    unit=X/np.linalg.norm(X,axis=0)
    return coef, float(np.linalg.cond(unit)), float(unit[:,0]@unit[:,1])


def errors(y,p):
    error=p-y
    return dict(rmse_rpm=float(np.sqrt(np.mean(error**2))*30/np.pi),
                peak_error_rpm=float(np.max(abs(error))*30/np.pi),
                nrmse_percent=float(100*np.linalg.norm(error)/np.linalg.norm(y)),
                r2=float(1-np.sum(error**2)/np.sum((y-y.mean())**2)))


def predict(w,coef,beta):
    g,j=coef
    return w['X']@coef+g*(w['theta'][0]-beta)*w['T']


def tail_beta(tail,coef):
    g,j=coef
    return float(integral(tail['theta'],tail['t'])[-1]/tail['T'][-1]
                 -(tail['y'][-1]+j*(tail['q'][-1]-tail['q'][0]))/(g*tail['T'][-1]))


def main():
    data={};provenance=[]
    for name,relative,wins in CASES:
        path=ROOT/'experiments'/relative
        data[name]=load(path)
        provenance.append(dict(case=name,path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    runs=[];nominal=[];figure,axes=plt.subplots(4,2,figsize=(12,12),layout='constrained')
    for angle in ('observer','gyro'):
        for delay in (.3,.45,.6):
            events=[]
            for name,relative,wins in CASES:
                d=data[name]
                for k,(lo,hi) in enumerate(wins):
                    mask=(d['time']>=lo)&(d['time']<=hi)&(abs(d['torque_cmd_nm'])>.12)
                    onset=float(d['time'][mask][0])
                    assert onset+10<=d['time'][-1]
                    events.append(dict(case=name,event=k+1,onset=onset,
                        w=window(d,onset+delay,onset+5,angle),
                        tail=window(d,onset+6,onset+10,angle)))
            common,condition,corr=fit(events)
            for i,e in enumerate(events):
                w=e['w'];own,_,_=fit([e]);train=[x for x in events if x['case']!=e['case']]
                held,held_cond,_=fit(train)
                nuisance=float(w['T']@(w['y']-w['X']@own)/(w['T']@w['T']))
                local_pred=w['X']@own+nuisance*w['T']
                beta=tail_beta(e['tail'],held)
                pred=predict(w,held,beta)
                best_c=float(w['T']@(w['y']-w['X']@held)/(w['T']@w['T']))
                best_beta=float(w['theta'][0]-best_c/held[0])
                oracle_pred=predict(w,held,best_beta)
                # Separate static nominal model check with identical tail treatment.
                old=np.array([59.93549340390091/JW,3.145597741926155/JW])
                old_pred=predict(w,old,tail_beta(e['tail'],old))
                # Give zero-offset uncertainty its own numerical sensitivity.
                shifts=[errors(w['y'],predict(w,held,beta+np.radians(x)))['rmse_rpm'] for x in (-.01,.01)]
                row=dict(case=e['case'],event=e['event'],angle=angle,delay=delay,onset=e['onset'],
                    individual_g_over_jw=float(own[0]),individual_j_over_jw=float(own[1]),
                    train_g_over_jw=float(held[0]),train_j_over_jw=float(held[1]),
                    train_g_over_j=float(held[0]/held[1]),train_condition=held_cond,
                    individual=errors(w['y'],local_pred),held_record=errors(w['y'],pred),
                    held_coefficients_refit_test_zero=errors(w['y'],oracle_pred),
                    tail_minus_refit_zero_deg=float(np.degrees(beta-best_beta)),
                    old_nominal=errors(w['y'],old_pred),tail_beta_deg=float(np.degrees(beta)),
                    beta_plus_minus_001deg_rmse_rpm=shifts,missing_fraction=w['missing_fraction'])
                if angle=='observer' and delay==.45:
                    nominal.append(row)
                    ax=axes.flat[i];t=w['t']-e['onset']
                    for values,label in ((w['y'],'Measured'),(pred,'Other records + tail zero'),(old_pred,'Old nominal + tail zero')):
                        ax.plot(t,values*30/np.pi,label=label,linewidth=1.3)
                    ax.set(title=f"{e['case']} release {e['event']}",xlabel='After release (s)',ylabel='Delta absolute wheel speed (rpm)')
                    ax.grid(alpha=.2)
                    if i==0:ax.legend(fontsize=8)
                runs.append(row)
    figure.savefig(OUT/'cross_record_prediction.png',dpi=160)
    # Envelope across records AND analysis choices, not a statistical CI.
    ranges={key:[min(r[key] for r in runs),max(r[key] for r in runs)] for key in
            ('train_g_over_jw','train_j_over_jw','train_g_over_j','individual_g_over_jw','individual_j_over_jw')}
    result=dict(method='leave_entire_record_out; equal-event relative weights; tail +6..10s zero; predict +delay..5s',
        caveat='Conditional momentum identity using measured theta/q, not an open-loop or closed-loop free rollout. Tail is retrospective and disjoint, not deployable causal calibration.',
        provenance=provenance,nominal_events=nominal,sensitivity_runs=runs,ranges=ranges,
        nominal_common=dict(g_over_jw=float(common[0]),j_over_jw=float(common[1]),condition=condition,projected_column_cosine=corr))
    # The loop above finishes with gyro/.6: fit the explicitly named nominal again.
    nominal_events=[]
    for row in nominal:
        nominal_events.append(dict(w=window(data[row['case']],row['onset']+.45,row['onset']+5,'observer')))
    coef,cond,corr=fit(nominal_events)
    result['nominal_common']=dict(g_over_jw=float(coef[0]),j_over_jw=float(coef[1]),g_over_j=float(coef[0]/coef[1]),condition=cond,projected_column_cosine=corr,
        conditional_G_at_Jw_nom=float(coef[0]*JW),conditional_J_at_Jw_nom=float(coef[1]*JW))
    (OUT/'cross_validation.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps(dict(common=result['nominal_common'],ranges=ranges,nominal=[dict(case=r['case'],event=r['event'],held=r['held_record'],old=r['old_nominal']) for r in nominal]),indent=2))


if __name__=='__main__':main()
