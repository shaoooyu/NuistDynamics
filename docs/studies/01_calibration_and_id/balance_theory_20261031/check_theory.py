"""Check algebra and quantify multi-run identifiability (0013 excluded)."""
import json
import numpy as np
import analyze as a


def matrix(J,G,Jw,K,D,W):
    return np.array([[0,1,0],[(G-K)/J,-D/J,-W/J],[K/Jw,D/Jw,W/Jw]])


def main():
    rng=np.random.default_rng(672)
    for _ in range(500):
        J,G,Jw,K,D,W=np.exp(rng.uniform(-2,3,6))
        A=matrix(J,G,Jw,K,D,W)
        p=np.array([J,D-J*W/Jw,K-G,W*G/Jw])/J
        assert np.allclose(np.poly(A),p,rtol=1e-7,atol=1e-7)
        stable=bool(np.max(np.linalg.eigvals(A).real)<0)
        condition=(G/K+J*W/(D*Jw)<1)
        assert stable==condition
        # Arbitrary stable target polynomial -> gains, no vehicle assumptions.
        poles=-np.exp(rng.uniform(-1,1,3)); coeff=np.poly(poles)
        k=G+J*coeff[2];w=J*Jw*coeff[3]/G;dd=J*coeff[1]+J*w/Jw
        assert np.allclose(np.sort(np.linalg.eigvals(matrix(J,G,Jw,k,dd,w)).real),np.sort(poles),atol=1e-7)
        # Integral state z_dot=-omega; torque includes -Ki*z.
        ki=np.exp(rng.uniform(-4,0))
        Ai=np.array([[0,1,0,0],[(G-K)/J,-D/J,-W/J,ki/J],
                     [K/Jw,D/Jw,W/Jw,-ki/Jw],[0,0,-1,0]])
        pi=np.array([J,D-J*W/Jw,K-G-J*ki/Jw,W*G/Jw,ki*G/Jw])/J
        assert np.allclose(np.poly(Ai),pi,rtol=1e-7,atol=1e-7)
    datasets=[];pooled=[]
    for n in range(6,13):
        name=f'run_test_{n:03d}.csv' if n<10 else f'run_test_00{n}.csv'
        s,d,q=a.read_run(a.ROOT/'experiments/balance_legacy/raw'/name)
        datasets.append(a.prepare(d,s.divider,.004))
        x=np.c_[d['roll_rad'],d['rate_rad_s'],d['wheel_rpm']*np.pi/30+d['rate_rad_s'],d['torque_cmd_nm']]
        x-=x.mean(axis=0);pooled.append(x)
    x=np.concatenate(pooled);x/=np.linalg.norm(x,axis=0);sv=np.linalg.svd(x,compute_uv=False)
    result=dict(algebra_tests=500,pooled_design_condition=float(sv[0]/sv[-1]),pooled_momentum={})
    for h in (.25,.5,1.):
        Xs=[];ys=[];xl=[];yl=[]
        for i,parts in enumerate(datasets):
            rows=a.integral_rows(parts,.004,h);r={k:np.array([v[k] for v in rows]) for k in rows[0]}
            X=np.c_[r['dq'],-r['roll_rad']];y=-a.JW*r['dw']
            intercept=np.zeros((len(rows),len(datasets)));intercept[:,i]=r['one']
            Xs.append(np.c_[X,intercept]);ys.append(y)
            X=X.copy();y=y.copy()
            for b in np.unique((r['t']//15).astype(int)):
                mask=(r['t']//15).astype(int)==b;X[mask]-=X[mask].mean(axis=0);y[mask]-=y[mask].mean()
            xl.append(X);yl.append(y)
        result['pooled_momentum'][str(h)]=dict(per_run_offset=a.regress(np.concatenate(Xs),np.concatenate(ys)),local_offset=a.regress(np.concatenate(xl),np.concatenate(yl)))
    # Universally valid ideal-model stability region size comparison, NOT a score.
    result['candidate_family']={}
    for label,D,K,Ks in [('baseline',8,104,5e-5),('constant_K_damping',9,104,5e-5),('constant_K_slow_speed',8,104,3e-5),('combined_diagnostic',8.5,104,3e-5)]:
        W=K*Ks
        result['candidate_family'][label]=dict(rate_P=D,angle_P=K/D,speed_P=Ks,K=K,D=D,Kw=W,
             J_boundary_prefactor=D*a.JW/W,statement='Ideal J boundary = prefactor * (1-G/K), G<K. Not a measured stability margin.')
    (a.OUT/'theory_checks.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
