"""Small-sample checks for fixed-object transport across known feedback changes.

1) Bonferroni two confidence ellipses, conservative Gaussian 95% compatibility.
2) Gaussian profile likelihood ratio with separate unknown group covariances,
   calibrated by a parametric null bootstrap. Neither is distribution-free.
"""
from analyze import *
from audit import complex_test


def vec(z):return np.array([complex(z).real,complex(z).imag])
def cplx(x):return x[0]+1j*x[1]
def fn(z,a,b):return z/(1-b-a*z)
def invfn(y,a,b):return y*(1-b)/(1+a*y)


def ellipse(z,alpha):
    z=np.asarray(z);n=len(z);x=np.column_stack([z.real,z.imag])
    cov=np.cov(x,rowvar=False)/n
    cut=2*(n-1)/(n-2)*stats.f.ppf(1-alpha,2,n-2)
    return z.mean(),cov,float(cut)


def compatibility(za,zb,a,b):
    ma,Sa,ca=ellipse(za,.025);mb,Sb,cb=ellipse(zb,.025)
    La=np.linalg.cholesky(Sa*ca);Ib=np.linalg.inv(Sb)
    inv=invfn(mb,a,b)
    if (vec(inv-ma)@np.linalg.solve(Sa,vec(inv-ma)))<=ca:
        best=0.
    else:
        def distance(angle):
            source=ma+cplx(La@np.array([np.cos(angle),np.sin(angle)]))
            delta=vec(fn(source,a,b)-mb)
            return float(delta@Ib@delta)
        angles=np.linspace(0,2*np.pi,8193)
        vals=np.array([distance(x) for x in angles])
        minima=np.flatnonzero((vals<=np.roll(vals,1))&(vals<=np.roll(vals,-1)))
        candidates=[float(vals.min())]
        for i in minima:
            step=2*np.pi/8192
            opt=optimize.minimize_scalar(distance,bounds=(angles[i]-step,angles[i]+step),method='bounded')
            candidates.append(float(opt.fun))
        best=min(candidates)
    return dict(min_target_mahalanobis_squared=best,target_critical=cb,
        common_response_exists_95=bool(best<=cb),
        source_zero_in_975=bool(vec(ma)@np.linalg.solve(Sa,vec(ma))<=ca),
        target_zero_in_975=bool(vec(mb)@np.linalg.solve(Sb,vec(mb))<=cb))


def fit_null(za,zb,a,b):
    xa=np.column_stack([za.real,za.imag]);xb=np.column_stack([zb.real,zb.imag])
    na,nb=len(xa),len(xb);ma=xa.mean(0);mb=xb.mean(0)
    Sa=(xa-ma).T@(xa-ma)/na;Sb=(xb-mb).T@(xb-mb)/nb
    Ia=np.linalg.inv(Sa);Ib=np.linalg.inv(Sb)
    def loss_grad(x):
        z=cplx(x);den=1-b-a*z;fz=fn(z,a,b)
        ea=x-ma;eb=vec(fz)-mb
        qa=float(ea@Ia@ea);qb=float(eb@Ib@eb)
        deriv=(1-b)/(den*den)
        J=np.array([[deriv.real,-deriv.imag],[deriv.imag,deriv.real]])
        loss=na*np.log1p(qa)+nb*np.log1p(qb)
        grad=2*na*(Ia@ea)/(1+qa)+2*nb*(J.T@Ib@eb)/(1+qb)
        return loss,grad
    first=ma;second=vec(invfn(cplx(mb),a,b))
    trials=[optimize.minimize(loss_grad,x,jac=True,method='BFGS',options={'gtol':1e-6,'maxiter':150})
            for x in [first,second,(first+second)/2]]
    result=min(trials,key=lambda v:v.fun)
    source=cplx(result.x);target=fn(source,a,b)
    da=result.x-ma;db=vec(target)-mb
    return float(result.fun),source,target,Sa+np.outer(da,da),Sb+np.outer(db,db)


def likelihood_test(za,zb,a,b,nboot=1999):
    value,ma,mb,Sa,Sb=fit_null(za,zb,a,b)
    boot=[]
    for _ in range(nboot):
        aa=RNG.multivariate_normal(vec(ma),Sa,len(za));bb=RNG.multivariate_normal(vec(mb),Sb,len(zb))
        statistic,*_=fit_null(aa[:,0]+1j*aa[:,1],bb[:,0]+1j*bb[:,1],a,b)
        boot.append(statistic)
    exceed=int(np.sum(np.array(boot)>=value))
    p=(exceed+1)/(nboot+1)
    # Exact binomial interval quantifies simulation error, not model uncertainty.
    low=0. if exceed==0 else float(stats.beta.ppf(.025,exceed,nboot-exceed+1))
    high=1. if exceed==nboot else float(stats.beta.ppf(.975,exceed+1,nboot-exceed))
    return dict(profile_LR=value,parametric_bootstrap_p=p,monte_carlo_binomial95=[low,high],
                null_source_mean=ma,null_target_mean=mb,bootstrap_replicates=nboot)


def main():
    rr=read_records();pp=get_points(rr)
    source_names=[n for n,r in rr.items() if 'three_tone/' in n and r['tuning']['rate_kp']==9]
    cases=[]
    for f in [.55,.7]:
        src=[p for p in pp if p['record'] in source_names and p['f']==f]
        cold=feedback(rr[src[0]['record']],f)
        ha=np.array([p['H'][[1,2,3]] for p in src])
        for target in ['raw_B','LP8_multisine','LP8_phase_blocks']:
            tar=[p for p in pp if p['f']==f and (
                (target=='raw_B' and 'three_tone/' in p['record'] and rr[p['record']]['tuning']['rate_kp']==9.5) or
                (target=='LP8_multisine' and '2026-11-2_rate_filter/' in p['record']) or
                (target=='LP8_phase_blocks' and 'phase_blocks/' in p['record']))]
            if target=='LP8_multisine' and f==.7:continue # Only two run means: singular 2D covariance.
            cnew=feedback(rr[tar[0]['record']],f);delta=cnew-cold
            a=delta[0];b=np.sum(delta[1:]*ha.mean(0)[1:])
            if target=='LP8_phase_blocks':
                hb=np.concatenate([p['period_H'].reshape(2,2,7).mean(1)[:,1] for p in tar])
                unit='source: 4 whole recordings; target: 4 A/B blocks from 2 recordings'
            else:
                hb=np.array([p['H'][1] for p in tar]);unit='whole recordings in both groups'
            exact=np.array([transport(h,cold,cnew)[0] for h in ha])
            approx=fn(ha[:,0],a,b)
            row=dict(frequency=f,target=target,unit=unit,n_source=len(ha),n_target=len(hb),
                non_gyro_term=b,scalar_approximation_max_relative_error=float(np.max(abs(exact/approx-1))),
                confidence_set_check=compatibility(ha[:,0],hb,a,b),
                likelihood_check=likelihood_test(ha[:,0],hb,a,b))
            cases.append(row)
            print(json.dumps(pack(row)),flush=True)
            save('transport_confidence.json',dict(cases=cases,
                caveats=['Gaussian independent group units assumed; four phase blocks may remain dependent within two runs.',
                         'Confidence-set test uses separate 97.5% exact Gaussian mean ellipses; simultaneous coverage at least 95% under their assumptions.',
                         'Profile-LR bootstrap uses group covariances estimated under the null; it is a parametric approximation, not a guaranteed finite-sample test.',
                         'Raw-B non-gyro changes from rounded gains are frozen at the source mean; reported approximation error quantifies the observed effect.',
                         'No exact inference for LP8 0.7-Hz three-tone group because it contains only two whole recordings.']))
    ps=np.array([r['likelihood_check']['parametric_bootstrap_p'] for r in cases])
    order=np.argsort(ps);adjust=np.maximum.accumulate((len(ps)-np.arange(len(ps)))*ps[order]);out=np.empty(len(ps));out[order]=np.minimum(adjust,1)
    for row,p in zip(cases,out):row['likelihood_check']['holm_p']=p
    content=json.loads((HERE/'transport_confidence.json').read_text());content['cases']=cases
    save('transport_confidence.json',content)


if __name__=='__main__':main()
