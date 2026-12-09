"""Joint old/new-model screen and multi-scenario selection; offline only.

Candidate law retains LP8 and penalizes command changes. No physical push-force
calibration, no firmware changes, no claim of optimality outside searched grid.
"""
import analyze_bridge as b
import analyze_ident_bridge as a
import lqr_incremental as inc
import lqr_screen as s
import numpy as np
from scipy.linalg import expm,solve_discrete_are
import itertools
DT=.002

def plant(m,damping=0.):
    G,J,Jw,tq,tw=m[:5];A=np.zeros((5,5));B=np.zeros((5,2))
    A[0,1]=1;A[1,0]=G/J;A[1,1]=-damping/J;A[1,3]=-1/J;A[2,4]=1/Jw
    A[3,3]=-1/tq;A[4,4]=-1/tw;B[3,0]=1/tq;B[4,0]=1/tw;B[1,1]=1
    big=np.zeros((7,7));big[:5,:5]=A;big[:5,5:]=B;E=expm(big*DT);Ad=E[:5,:5];Bd=E[:5,5:]
    bp,ap=b.sim.lp(8);AA=np.zeros((6,6));BB=np.zeros((6,2));AA[:5,:5]=Ad;BB[:5]=Bd
    AA[5,:5]=bp*Ad[1];AA[5,1]+=bp;AA[5,5]=ap;BB[5]=bp*Bd[1]
    return AA,BB[:,0],BB[:,1]

SCENARIOS=[dict(name=f'body_accel_0.2_duration_{dur}',accel=.2,duration=dur,theta=0) for dur in [.05,.15,.3]]+[dict(name='initial_tilt_0.5deg',accel=0,duration=0,theta=.5/b.DEG)]

def simulate(plants,F=None):
    # Batch models x scenarios; disturbances are explicitly assumed body
    # acceleration, not measured hand torques.
    A=np.repeat(np.array([p[0] for p in plants]),len(SCENARIOS),axis=0)
    B=np.repeat(np.array([p[1] for p in plants]),len(SCENARIOS),axis=0)
    E=np.repeat(np.array([p[2] for p in plants]),len(SCENARIOS),axis=0)
    scenarios=SCENARIOS*len(plants);n=len(scenarios);x=np.zeros((n,6));x[:,0]=[v['theta'] for v in scenarios]
    prev=np.zeros(n);qs=np.zeros(n);bs,ass=b.sim.lp(2.5)
    metrics={k:np.zeros(n) for k in ['angle_peak','iae','wheel_peak','u_peak','clipped_s']}
    amp=np.array([v['accel'] for v in scenarios]);dur=np.array([v['duration'] for v in scenarios])
    for k in range(3000):
        raw=112*x[:,0]+8*x[:,5]+10*qs+.0036414*x[:,2] if F is None else (1-F[3])*prev-x[:,[0,5,2]]@F[:3]
        u=np.clip(raw,-1.6,1.6);metrics['angle_peak']=np.maximum(metrics['angle_peak'],abs(x[:,0])*b.DEG)
        metrics['iae']+=abs(x[:,0])*b.DEG*DT;metrics['wheel_peak']=np.maximum(metrics['wheel_peak'],abs(x[:,2]-x[:,1])*30/np.pi)
        metrics['u_peak']=np.maximum(metrics['u_peak'],abs(u));metrics['clipped_s']+=(abs(raw)>1.6)*DT
        oldf=x[:,5].copy();x=np.einsum('nij,nj->ni',A,x)+B*u[:,None]+E*(amp*(k*DT<dur))[:,None]
        qs=bs*(x[:,5]+oldf)+ass*qs;prev=u
    metrics['wheel_tail']=abs(x[:,2]-x[:,1])*30/np.pi;metrics['angle_tail']=abs(x[:,0])*b.DEG
    return {k:v.reshape(len(plants),len(SCENARIOS)) for k,v in metrics.items()}

def design(m,angle,rate,wheel,penalty):
    G,J,Jw=m[:3];A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]]);B=np.array([[0],[-1/J],[1/Jw]])
    M=np.zeros((4,4));M[:3,:3]=A;M[:3,3:]=B;E=expm(M*DT);Ad=E[:3,:3];Bd=E[:3,3:]
    Aa=np.zeros((4,4));Aa[:3,:3]=Ad;Aa[:3,3:]=Bd;Aa[3,3]=1;Ba=np.vstack([Bd,1])
    scale=np.array([angle/b.DEG,rate/b.DEG,wheel*np.pi/30,1]);Q=np.diag(1/scale**2);R=np.array([[1+penalty]]);N=np.array([[0],[0],[0],[1.]])
    P=solve_discrete_are(Aa,Ba,Q,R,s=N);F=np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T).ravel()
    residual=Aa.T@P@Aa-P-(Aa.T@P@Ba+N)@np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T)+Q
    assert np.linalg.norm(residual)/np.linalg.norm(P)<1e-8
    return F

def noise_ratio(F,f):
    z=np.exp(2j*np.pi*f*DT);bs,ass=b.sim.lp(2.5);shelf=bs*(1+1/z)/(1-ass/z)
    return float(abs(-F[1]/(1-(1-F[3])/z))/abs(8+10*shelf))

def main():
    fitted=a.read(a.OUT/'identified_models.json');old=b.read(b.sim.OUT/'frozen_validation.json');new=b.read(b.sim.OUT/'refined_validation.json')
    frozen=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0);models=np.vstack([frozen,fitted['center'],fitted['members']])
    allplants=[plant(m) for m in models]
    # Additional explanations compatible with the two new frequencies, plus
    # old/new center delay/gain stress points (labeled assumptions).
    stress=[]
    for v in fitted['damping_delay_sensitivity']:
        m=np.array(fitted['center']);m[0]=v['G'];m[1]=v['J'];m[3]=v['tq'];stress.append(plant(m,v['D']))
    for nominal,gain,lag in itertools.product([old['frozen_models'][0],fitted['center']],[.8,1.2],[.002,.03]):
        m=np.array(nominal);m[:3]/=gain;m[3:5]=lag;stress.append(plant(m))
    representatives=[old['frozen_models'][0],fitted['center']]
    for ix in [0,1]:
        representatives.extend([models[np.argmin(models[:,ix])],models[np.argmax(models[:,ix])]])
    representatives=np.unique(representatives,axis=0);rp=[plant(m) for m in representatives];base=simulate(rp)
    rows=[];simulations={}
    for centername,center in [('new',fitted['center']),('old',old['frozen_models'][0])]:
        for angle,rate,wheel,penalty in itertools.product([.25,.5,1,2],[4,8],[300,600,1200,2400,4800],[1000,3000,10000]):
            F=design(center,angle,rate,wheel,penalty)
            rad=max(max(abs(np.linalg.eigvals(inc.closed(A,B,F)))) for A,B,_ in allplants)
            sr=max(max(abs(np.linalg.eigvals(inc.closed(A,B,F,1)))) for A,B,_ in stress)
            ns={str(f):noise_ratio(F,f) for f in [10,20,40,80]}
            row=dict(id=len(rows),design_center=centername,weights=[angle,rate,wheel,penalty],F=F.tolist(),radius_max=float(rad),stress_radius_max=float(sr),noise_ratio=ns)
            if rad<1 and sr<1 and max(ns.values())<=1.05:
                met=simulate(rp,F);simulations[row['id']]=met
                ratios={k:met[k]/np.maximum(base[k],1e-9) for k in ['angle_peak','iae','wheel_peak','u_peak']}
                row['ratios']={k:a.span(v.ravel()) for k,v in ratios.items()};row['tail_wheel_max']=float(met['wheel_tail'].max());row['clip_max']=float(met['clipped_s'].max())
                row['tail_wheel_increase_max']=float((met['wheel_tail']-base['wheel_tail']).max())
                # Explicit engineering score, not a mathematical global optimum.
                row['score']=float(.4*ratios['iae'].max()+.25*ratios['angle_peak'].max()+.2*ratios['wheel_peak'].max()+.15*ratios['u_peak'].max())
            rows.append(row)
        print('Scanned design center',centername,'eligible',sum('score' in r for r in rows),flush=True)
    strict=[r for r in rows if 'score' in r and r['tail_wheel_max']<=100 and r['clip_max']<=.05]
    # The baseline itself fails 100rpm absolute tail in these chosen cases.
    # Also show a separately labeled baseline-relative shortlist; do not call
    # its members passes of the original absolute-tail target.
    eligible=[r for r in rows if 'score' in r and r['tail_wheel_increase_max']<=25 and r['clip_max']<=.05]
    chosen=[]
    for row in sorted(eligible,key=lambda r:r['score']):
        if any(np.linalg.norm((np.array(row['F'])-np.array(other['F']))/np.maximum(abs(np.array(other['F'])),1e-8))<.15 for other in chosen):continue
        chosen.append(row)
        if len(chosen)==3:break
    selected=[]
    fullbase=simulate(allplants)
    for row in chosen:
        # Now quantify nonlinear metrics over the full union, not only reps.
        full=simulate(allplants,np.array(row['F']))
        sel=dict(**row,full_union_ratios={k:a.span((full[k]/np.maximum(fullbase[k],1e-9)).ravel()) for k in ['angle_peak','iae','wheel_peak','u_peak']},
            full_union_clip_max_s=float(full['clipped_s'].max()),full_union_tail_rpm_max=float(full['wheel_tail'].max()),full_union_tail_increase_max=float((full['wheel_tail']-fullbase['wheel_tail']).max()),
            central_scenarios={name:{k:v[-17,j].item() for k,v in full.items()} for j,name in enumerate([s['name'] for s in SCENARIOS])})
        selected.append(sel)
    qualified=[r['id'] for r in selected if r['full_union_clip_max_s']<=.05 and r['full_union_tail_increase_max']<=25]
    out=dict(status='OFFLINE_ONLY',frozen_old_count=len(frozen),new_count=17,union_count=len(models),stress_count=len(stress),representative_count=len(representatives),
        count=len(rows),stable_count=sum(r['radius_max']<1 for r in rows),stress_stable_count=sum(r['radius_max']<1 and r['stress_radius_max']<1 for r in rows),
        noise_and_stable_count=sum('score' in r for r in rows),absolute_tail_target_pass_count=len(strict),baseline_tail_rpm_max=float(fullbase['wheel_tail'].max()),
        shortlist_rule='Stable in all model/stress points; direct noise ratio <=1.05 at 10/20/40/80Hz; <=50ms clipping; tail <= corresponding baseline +25rpm on representative models. Separate absolute 100rpm target is reported, not silently relaxed.',
        eligible_count=len(eligible),selected=selected,full_union_qualified_ids=qualified,scenarios=SCENARIOS,
        assumptions='6s, zero initial command/filter states; ideal unbiased angle, frozen reference; common initial states and imposed body acceleration. Nominal torque +/-1.6Nm. No sensor clipping, wheel trip, learned equilibrium or nonlinear observer. Grid/score chosen in this run; not globally optimal. Old and new models retained due cross-domain discrepancy. Stress endpoints are engineering assumptions.',
        candidates=rows)
    a.write('updated_lqr_screen.json',out)
    print('RESULT', {k:v for k,v in out.items() if k not in ['candidates','scenarios','assumptions']})

if __name__=='__main__':main()
