"""Offline LQR feasibility screen, not firmware gains or full validation.

Ideal unbiased angle and absolute wheel speed; measured-rate LP8 retained.
No slow-reference motion, observer nonlinearity or unknown sustained push.
Extra actuator cases are engineering stress assumptions, not identified bounds.
"""
import analyze_bridge as b
import numpy as np
from scipy.linalg import expm,solve_discrete_are
import itertools
DT=.002

def plant(model,gain=1.,tq=None,tw=None):
    G,J,Jw=model[:3];tq=model[3] if tq is None else tq;tw=model[4] if tw is None else tw
    A=np.zeros((5,5));B=np.zeros((5,1))
    A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw
    A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=gain/tq;B[4]=gain/tw
    aug=np.zeros((6,6));aug[:5,:5]=A;aug[:5,5:]=B;E=expm(aug*DT);Ad=E[:5,:5];Bd=E[:5,5]
    # qf[k+1] = a*qf[k]+b*(q[k+1]+q[k]).
    bp,ap=b.sim.lp(8);AA=np.zeros((6,6));BB=np.zeros(6)
    AA[:5,:5]=Ad;BB[:5]=Bd;AA[5,:5]=bp*Ad[1];AA[5,1]+=bp;AA[5,5]=ap;BB[5]=bp*Bd[1]
    return AA,BB

def closed(A,B,F,delay=0):
    C=np.zeros(6);C[[0,5,2]]=F
    if delay==0:return A-np.outer(B,C)
    out=np.zeros((6+delay,6+delay));out[:6,:6]=A;out[:6,6]=B;out[-1,:6]=-C
    for j in range(delay-1):out[6+j,7+j]=1
    return out

def rollout(A,B,F,initial_q=.04,horizon=6,initial_angle=0,legacy=False):
    x=np.zeros(6);x[0]=initial_angle;x[1]=x[5]=initial_q;data=[];qs=initial_q
    bs,ass=b.sim.lp(2.5)
    for k in range(round(horizon/DT)):
        raw=112*x[0]+8*x[5]+10*qs+.0036414*x[2] if legacy else -F@x[[0,5,2]]
        u=np.clip(raw,-1.6,1.6)
        data.append([x[0],x[1],x[2],u,raw]);oldf=x[5];x=A@x+B*u;qs=bs*(x[5]+oldf)+ass*qs
    y=np.array(data);return dict(peak_angle_deg=float(max(abs(y[:,0]))*b.DEG),iae_angle_deg_s=float(np.sum(abs(y[:,0]))*DT*b.DEG),
        peak_wheel_rpm=float(max(abs(y[:,2]-y[:,1]))*30/np.pi),peak_command_nm=float(max(abs(y[:,3]))),
        clipped_s=float(sum(abs(y[:,4])>1.6)*DT),tail_angle_deg=float(y[-1,0]*b.DEG),tail_wheel_rpm=float((y[-1,2]-y[-1,1])*30/np.pi))

def main():
    old=b.read(b.sim.OUT/'frozen_validation.json');new=b.read(b.sim.OUT/'refined_validation.json')
    models=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0);center=np.array(old['frozen_models'][0])
    G,J,Jw=center[:3];A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]])
    B=np.array([[0],[-1/J],[1/Jw]])
    aug=np.zeros((4,4));aug[:3,:3]=A;aug[:3,3:]=B;E=expm(aug*DT);Ad=E[:3,:3];Bd=E[:3,3:]
    plants=[plant(m) for m in models]
    stress=[plant(center,g,t,t) for g,t in itertools.product([.8,1,1.2],[.002,.01,.02,.03])]
    baseA,baseB=plant(center)
    rows=[]
    for angle,rate,wheel in itertools.product([.25,.5,1,2,4],[1,2,4,8,16],[200,400,800,1600,3200,6400]):
        scales=np.array([angle/b.DEG,rate/b.DEG,wheel*np.pi/30]);Q=np.diag(1/scales**2);R=np.array([[1.]])
        P=solve_discrete_are(Ad,Bd,Q,R);F=np.linalg.solve(R+Bd.T@P@Bd,Bd.T@P@Ad).ravel()
        radii=[max(abs(np.linalg.eigvals(closed(aa,bb,F)))) for aa,bb in plants]
        sr=[max(abs(np.linalg.eigvals(closed(aa,bb,F,delay=1)))) for aa,bb in stress]
        pole=np.linalg.eigvals(closed(baseA,baseB,F));decay=-np.log(max(abs(pole)))/DT
        row=dict(normalization=dict(angle_deg=angle,rate_deg_s=rate,wheel_rpm=wheel,input_nominal_nm=1),
            F_for_u_minus_Fx=F.tolist(),physical_feedback_minus_F=(-F).tolist(),frozen_radius_max=float(max(radii)),
            stress_radius_max=float(max(sr)),nominal_slowest_decay_s_inv=float(decay),frozen_stable=bool(max(radii)<1),stress_stable=bool(max(sr)<1))
        if row['frozen_stable'] and row['stress_stable']:row['simulation']=rollout(baseA,baseB,F)
        rows.append(row)
    eligible=[r for r in rows if r.get('simulation') and r['simulation']['clipped_s']==0]
    # Keep genuinely different targets. No experimental claim about ranking.
    chosen={}
    for label,key in [('angle_iae',lambda r:r['simulation']['iae_angle_deg_s']),('wheel_excursion',lambda r:r['simulation']['peak_wheel_rpm']),
                      ('low_command',lambda r:r['simulation']['peak_command_nm'])]:
        if eligible:chosen[label]=min(eligible,key=key)
    scenarios=[dict(name='rate_2.29dps',initial_q=.04,initial_angle=0),dict(name='tilt_0.5deg',initial_q=0,initial_angle=.5/b.DEG),dict(name='mixed',initial_q=.02,initial_angle=.25/b.DEG)]
    compare=[]
    for scenario in scenarios:
        args={k:v for k,v in scenario.items() if k!='name'}
        row=dict(scenario=scenario,legacy=rollout(baseA,baseB,None,legacy=True,**args),lqr={})
        for label,r in chosen.items():
            row['lqr'][label]=rollout(baseA,baseB,np.array(r['F_for_u_minus_Fx']),**args)
        compare.append(row)
    for r in chosen.values():
        f=20;z=np.exp(2j*np.pi*f*DT);bp,ap=b.sim.lp(8);bs,ass=b.sim.lp(2.5)
        lp=bp*(1+1/z)/(1-ap/z);shelf=bs*(1+1/z)/(1-ass/z)
        r['direct_rate_noise_gain_ratio_at_20hz']=float(abs(-r['F_for_u_minus_Fx'][1]*lp)/abs((8+10*shelf)*lp))
    out=dict(status='OFFLINE_ONLY_NOT_FOR_FLASH',states=['angle deviation rad','LP8 rate rad/s','absolute wheel rad/s'],
        sign='u=-F*x; positive u accelerates wheel positively and body negatively',
        sample_s=DT,center_model=center.tolist(),frozen_count=len(models),stress_count=len(stress),
        stress_assumptions='Central plant only; command gain 0.8/1/1.2, common torque lag 2/10/20/30 ms, extra one-sample (2ms) delay. These are assumed stress points, not measured uncertainty bounds.',
        assumptions='DARE uses three-state no-lag design. Screening includes dual torque lags and LP8. Ideal angle; no nonlinear observer, slow reference, wheel-limit trip or sustained external force. Initial rate 0.04 rad/s, all other states zero, 6s, command clipped at nominal 1.6 Nm.',
        total_candidates=len(rows),frozen_stable_count=sum(r['frozen_stable'] for r in rows),stress_stable_count=sum(r['frozen_stable'] and r['stress_stable'] for r in rows),
        unsaturated_simulated_count=len(eligible),selected=chosen,scenario_comparison=compare,candidates=rows)
    b.save('lqr_screen.json',out)
    print({k:out[k] for k in ['total_candidates','frozen_stable_count','stress_stable_count','unsaturated_simulated_count']})
    print('SEEDS',chosen)

if __name__=='__main__':main()
