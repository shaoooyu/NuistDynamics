"""LQR with command-change cost. Offline candidates, not validated firmware."""
import lqr_screen as s
import numpy as np
from scipy.linalg import expm,solve_discrete_are
import itertools
b=s.b

def closed(A,B,F,delay=0):
    C=np.zeros(6);C[[0,5,2]]=-F[:3];alpha=1-F[3]
    M=np.zeros((7+delay,7+delay));M[:6,:6]=A
    M[6,:6]=C;M[6,6]=alpha
    if not delay:M[:6,:6]+=np.outer(B,C);M[:6,6]=B*alpha
    else:
        M[:6,7]=B;M[-1,:6]=C;M[-1,6]=alpha
        for j in range(delay-1):M[7+j,8+j]=1
    return M

def rollout(A,B,F,initial_q=.04,initial_angle=0):
    x=np.zeros(6);x[0]=initial_angle;x[1]=x[5]=initial_q;prev=0.;y=[]
    for k in range(3000):
        raw=(1-F[3])*prev-F[:3]@x[[0,5,2]];u=np.clip(raw,-1.6,1.6)
        y.append([x[0],x[1],x[2],u,raw]);x=A@x+B*u;prev=u
    y=np.array(y)
    return dict(peak_angle_deg=float(max(abs(y[:,0]))*b.DEG),iae_angle_deg_s=float(sum(abs(y[:,0]))*.002*b.DEG),
        peak_wheel_rpm=float(max(abs(y[:,2]-y[:,1]))*30/np.pi),peak_command_nm=float(max(abs(y[:,3]))),
        clipped_s=float(sum(abs(y[:,4])>1.6)*.002),tail_wheel_rpm=float((y[-1,2]-y[-1,1])*30/np.pi))

def main():
    old=b.read(b.sim.OUT/'frozen_validation.json');new=b.read(b.sim.OUT/'refined_validation.json')
    models=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0);center=np.array(old['frozen_models'][0]);G,J,Jw=center[:3]
    A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]])
    B=np.array([[0],[-1/J],[1/Jw]]);M=np.zeros((4,4));M[:3,:3]=A;M[:3,3:]=B;E=expm(M*.002);Ad=E[:3,:3];Bd=E[:3,3:]
    Aa=np.zeros((4,4));Aa[:3,:3]=Ad;Aa[:3,3:]=Bd;Aa[3,3]=1;Ba=np.vstack([Bd,1])
    plants=[s.plant(m) for m in models];stress=[s.plant(center,g,t,t) for g,t in itertools.product([.8,1,1.2],[.002,.01,.02,.03])]
    pa,pb=s.plant(center);rows=[]
    for angle,rate,wheel,penalty in itertools.product([1,2,4],[4,8,16],[1600,3200,6400],[100,1000,10000]):
        scale=np.array([angle/b.DEG,rate/b.DEG,wheel*np.pi/30,1]);Q=np.diag(1/scale**2);R=np.array([[1+penalty]]);N=np.array([[0],[0],[0],[1.]])
        P=solve_discrete_are(Aa,Ba,Q,R,s=N);F=np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T).ravel()
        fr=max(max(abs(np.linalg.eigvals(closed(a,bb,F)))) for a,bb in plants)
        sr=max(max(abs(np.linalg.eigvals(closed(a,bb,F,1)))) for a,bb in stress)
        z=np.exp(2j*np.pi*20*.002);bs,ass=b.sim.lp(2.5);shelf=bs*(1+1/z)/(1-ass/z)
        noise=abs(-F[1]/(1-(1-F[3])/z))/abs(8+10*shelf)
        row=dict(normalization=[angle,rate,wheel],delta_u_penalty=penalty,F=F.tolist(),alpha=float(1-F[3]),
            frozen_radius_max=float(fr),stress_radius_max=float(sr),noise20_ratio=float(noise))
        if fr<1 and sr<1:row['simulation']=rollout(pa,pb,F)
        rows.append(row)
    eligible=[r for r in rows if 'simulation' in r and r['simulation']['clipped_s']==0 and r['noise20_ratio']<=1]
    selected={}
    if eligible:
        for name,key in [('angle_iae',lambda r:r['simulation']['iae_angle_deg_s']),('wheel_excursion',lambda r:r['simulation']['peak_wheel_rpm']),('low_command',lambda r:r['simulation']['peak_command_nm'])]:selected[name]=min(eligible,key=key)
    scenarios=[]
    for name,iq,ia in [('rate_2.29dps',.04,0),('tilt_0.5deg',0,.5/b.DEG),('mixed',.02,.25/b.DEG)]:
        scenarios.append(dict(name=name,legacy=s.rollout(pa,pb,None,initial_q=iq,initial_angle=ia,legacy=True),
            incremental={label:rollout(pa,pb,np.array(r['F']),iq,ia) for label,r in selected.items()}))
    out=dict(status='OFFLINE_ONLY_NOT_FOR_FLASH',law='u[k]=(1-F[3])*u[k-1]-F[:3]@[theta,q_LP8,Omega]; actual clipped u stored as previous u',
        cost='x^T Qx + u[k]^2 + penalty*(u[k]-u[k-1])^2',
        assumptions='Same models/assumptions as lqr_screen.json. Initial previous command zero; old filtered-rate states initialized to initial q. No estimator nonlinearities or slow adaptation. Noise20 is direct gyro-to-command channel ratio, not closed-loop noise RMS.',
        candidates=len(rows),stable_count=sum('simulation' in r for r in rows),eligible_count=len(eligible),selected=selected,scenario_comparison=scenarios,all=rows)
    b.save('lqr_incremental.json',out);print({k:out[k] for k in ['candidates','stable_count','eligible_count','selected','scenario_comparison']})

if __name__=='__main__':main()
