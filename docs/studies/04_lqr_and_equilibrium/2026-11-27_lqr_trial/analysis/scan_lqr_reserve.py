"""Offline LQR reserve tradeoffs, preserving old/new uncertainty models.

No hardware commands or firmware changes. Simulated disturbances are prescribed
accelerations, not calibrated hand forces. Controller uses delayed wheel cache.
"""
from pathlib import Path
import sys,json,itertools
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm,solve_discrete_are
read=lambda p:json.loads(p.read_text(encoding='utf8'))
span=lambda x:np.quantile(x,[0,.5,1]).tolist()
DT=.002;DEG=180/np.pi
fit=read(OUT/'p22_joint_results.json')['model'];prior=read(OUT/'p21_model_assessment.json')['models'];models=np.unique(np.vstack([p['model'] for p in prior]+[fit['center']]+fit['members']),axis=0)
old=read(ROOT/'experiments/2026-11-9_robustness_RL15/analysis/nonlinear/frozen_validation.json')['frozen_models'][0]
co=read(OUT/'p21_partial_results.json')['coefficients'];baseline=np.array([co[k] for k in ['memory','angle','rate','wheel']])
def plant(m,damping=0,gain=1):
 G,J,Jw,tq,tw=m[:5];A=np.zeros((5,5));B=np.zeros((5,2));A[0,1]=1;A[1,0]=G/J;A[1,1]=-damping/J;A[1,3]=-1/J;A[2,4]=1/Jw
 A[3,3]=-1/tq;A[4,4]=-1/tw;B[3,0]=gain/tq;B[4,0]=gain/tw;B[1,1]=1
 big=np.zeros((7,7));big[:5,:5]=A;big[:5,5:]=B;E=expm(big*DT)
 aa=np.zeros((8,8));bb=np.zeros((8,2));aa[:5,:5]=E[:5,:5];bb[:5]=E[:5,5:]
 p=np.tan(np.pi*8*DT);b,a=p/(1+p),(1-p)/(1+p);aa[5,:5]=b*aa[1,:5];aa[5,1]+=b;aa[5,5]=a;bb[5]=b*bb[1]
 aa[7,2]=1;aa[7,1]=-1
 return aa,bb[:,0],bb[:,1]
def C(coeff):
 alpha,k,r,w=coeff;v=np.zeros(8);v[[0,1,5,6,7]]=[k,w,r,alpha,w];return v
def closed(p,coeff,delay=0):
 A,B,_=p;v=C(coeff)
 if not delay:
  M=A+np.outer(B,v);M[6]=v;return M
 M=np.zeros((9,9));M[:8,:8]=A;M[:8,8]=B;M[6,:8]=v;M[8,:8]=v;return M
def design(m,angle,rate,wheel,penalty):
 G,J,Jw=m[:3];A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]]);B=np.array([[0],[-1/J],[1/Jw]])
 aug=np.zeros((4,4));aug[:3,:3]=A;aug[:3,3:]=B;E=expm(aug*DT);Ad=E[:3,:3];Bd=E[:3,3:]
 Aa=np.zeros((4,4));Aa[:3,:3]=Ad;Aa[:3,3:]=Bd;Aa[3,3]=1;Ba=np.vstack([Bd,1])
 scale=np.array([angle/DEG,rate/DEG,wheel*np.pi/30,1]);Q=np.diag(1/scale**2);R=np.array([[1+penalty]]);N=np.array([[0],[0],[0],[1.]])
 P=solve_discrete_are(Aa,Ba,Q,R,s=N);F=np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T).ravel()
 residual=Aa.T@P@Aa-P-(Aa.T@P@Ba+N)@np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T)+Q
 assert np.linalg.norm(residual)/np.linalg.norm(P)<1e-8
 return np.r_[1-F[3],-F[:3]]
scenarios=[dict(name=f'accel_0.2_{dur}s',acc=.2,duration=dur,theta=0,q=0) for dur in [.05,.15,.3]]+[
 dict(name='tilt_0.5deg',acc=0,duration=0,theta=.5/DEG,q=0),
 dict(name='rate_2.75deg_s',acc=0,duration=0,theta=0,q=2.75/DEG),
 dict(name='accel_0.3_0.3s',acc=.3,duration=.3,theta=0,q=0)]
def simulate(plants,coeff):
 ns=len(scenarios);A=np.repeat(np.array([p[0] for p in plants]),ns,axis=0);B=np.repeat(np.array([p[1] for p in plants]),ns,axis=0);E=np.repeat(np.array([p[2] for p in plants]),ns,axis=0)
 ss=scenarios*len(plants);x=np.zeros((len(ss),8));x[:,0]=[s['theta'] for s in ss];x[:,1]=x[:,5]=[s['q'] for s in ss];x[:,7]=-x[:,1]
 amp=np.array([s['acc'] for s in ss]);dur=np.array([s['duration'] for s in ss]);v=C(coeff)
 met={k:np.zeros(len(ss)) for k in ['angle_peak','iae','wheel_peak','u_peak','clip_s','max_contiguous_clip_s','du_peak','du_energy','rate_last_out_s']};current_clip=np.zeros(len(ss));prev=np.zeros(len(ss))
 for k in range(3000):
  raw=x@v;u=np.clip(raw,-1.6,1.6);clipped=abs(raw)>1.6
  met['angle_peak']=np.maximum(met['angle_peak'],abs(x[:,0])*DEG);met['iae']+=abs(x[:,0])*DEG*DT;met['wheel_peak']=np.maximum(met['wheel_peak'],abs(x[:,2]-x[:,1])*30/np.pi)
  met['u_peak']=np.maximum(met['u_peak'],abs(u));met['clip_s']+=clipped*DT;current_clip=np.where(clipped,current_clip+DT,0);met['max_contiguous_clip_s']=np.maximum(met['max_contiguous_clip_s'],current_clip)
  met['du_peak']=np.maximum(met['du_peak'],abs(u-prev));met['du_energy']+=(u-prev)**2;prev=u
  met['rate_last_out_s']=np.where((abs(x[:,5])*DEG>.3)&(k*DT>=dur),k*DT,met['rate_last_out_s'])
  x=np.einsum('nij,nj->ni',A,x)+B*u[:,None]+E*(amp*(k*DT<dur))[:,None];x[:,6]=u
 met['wheel_tail']=abs(x[:,2]-x[:,1])*30/np.pi
 return {k:v.reshape(len(plants),ns) for k,v in met.items()}
allplants=[plant(m) for m in models]
stress=[]
for m,gain,lag in itertools.product([old,fit['center']],[.8,1.2],[.002,.03]):
 n=np.array(m);n[3:5]=lag;stress.append(plant(n,gain=gain))
for alt in read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/identified_models.json')['damping_delay_sensitivity']:
 n=np.array(read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/identified_models.json')['center']);n[0]=alt['G'];n[1]=alt['J'];n[3]=alt['tq'];stress.append(plant(n,damping=alt['D']))
reps=np.unique(np.vstack([old,fit['center']]+[models[np.argmin(models[:,i])] for i in [0,1]]+[models[np.argmax(models[:,i])] for i in [0,1]]),axis=0);rp=[plant(m) for m in reps];base=simulate(rp,baseline)
def noise(coeff,f):
 z=np.exp(2j*np.pi*f*DT);p=np.tan(np.pi*8*DT);lp=p/(1+p)*(1+1/z)/(1-(1-p)/(1+p)/z)
 return abs((coeff[2]*lp+coeff[3])/(1-coeff[0]/z))
rows=[]
for center_name,center in [('old',old),('p21_p22',fit['center'])]:
 for angle,rate,wheel,penalty in itertools.product([.35,.5,.65,.8],[6,8,10],[600,1200,2400],[1000,3000,8000]):
  coeff=design(center,angle,rate,wheel,penalty);rad=max(max(abs(np.linalg.eigvals(closed(p,coeff)))) for p in allplants);sr=max(max(abs(np.linalg.eigvals(closed(p,coeff,1)))) for p in stress)
  nr={str(f):float(noise(coeff,f)/noise(baseline,f)) for f in [10,20,40,80]};row=dict(id=len(rows),center=center_name,weights=[angle,rate,wheel,penalty],coefficients=coeff.tolist(),radius=float(rad),stress_radius=float(sr),noise_ratio=nr)
  if rad<1 and sr<1 and max(nr.values())<=1.05:
   met=simulate(rp,coeff);ratios={k:met[k]/np.maximum(base[k],1e-12) for k in ['angle_peak','iae','wheel_peak','u_peak','du_peak','du_energy']}
   row['ratios']={k:span(v.ravel()) for k,v in ratios.items()};row['clip_max_s']=float(met['max_contiguous_clip_s'].max());row['clip_increase_max_s']=float((met['max_contiguous_clip_s']-base['max_contiguous_clip_s']).max());row['tail_increase_max_rpm']=float((met['wheel_tail']-base['wheel_tail']).max());row['rate_last_out_change_s']=span((met['rate_last_out_s']-base['rate_last_out_s']).ravel())
   row['qualified']=bool(ratios['iae'].max()<=1.25 and ratios['angle_peak'].max()<=1.25 and ratios['wheel_peak'].max()<=1.25 and row['tail_increase_max_rpm']<=25 and row['clip_increase_max_s']<=.02+1e-10 and np.median(ratios['u_peak'])<.97)
  rows.append(row)
 print('scanned',center_name,'qualified',sum(r.get('qualified',False) for r in rows),flush=True)
qualified=[r for r in rows if r.get('qualified')];chosen=[]
if qualified:
 reserve=min(qualified,key=lambda r:(r['ratios']['u_peak'][1],r['ratios']['iae'][1]));chosen.append(('reserve',reserve))
 balanced=min(qualified,key=lambda r:.5*r['ratios']['iae'][1]+.5*r['ratios']['u_peak'][1])
 if balanced['id']!=reserve['id']:chosen.append(('balanced',balanced))
fullbase=simulate(allplants,baseline);selected=[]
for name,row in chosen:
 met=simulate(allplants,np.array(row['coefficients']));ratios={k:met[k]/np.maximum(fullbase[k],1e-12) for k in ['angle_peak','iae','wheel_peak','u_peak','du_peak','du_energy']};extra=dict(full_ratios={k:span(v.ravel()) for k,v in ratios.items()},full_clip_max_s=float(met['max_contiguous_clip_s'].max()),full_clip_increase_max_s=float((met['max_contiguous_clip_s']-fullbase['max_contiguous_clip_s']).max()),full_tail_increase_max_rpm=float((met['wheel_tail']-fullbase['wheel_tail']).max()),full_rate_last_out_change_s=span((met['rate_last_out_s']-fullbase['rate_last_out_s']).ravel()))
 extra['full_qualified']=bool(ratios['iae'].max()<=1.25 and ratios['angle_peak'].max()<=1.25 and ratios['wheel_peak'].max()<=1.25 and extra['full_tail_increase_max_rpm']<=25 and extra['full_clip_increase_max_s']<=.02+1e-10 and np.median(ratios['u_peak'])<.97)
 selected.append(dict(label=name,**row,**extra));print('SELECTED',name,row['id'],extra,flush=True)
out=dict(status='OFFLINE_ONLY_NOT_FIRMWARE',baseline_coefficients=baseline.tolist(),models=models.tolist(),model_count=len(models),stress_count=len(stress),representative_count=len(reps),scenarios=scenarios,
 assumptions='6 s zero-reference ideal-angle simulations; delayed relative wheel cache, LP8 and clipped command memory. Imposed body accelerations are not measured hand force. No nonlinear observer, slow-reference adaptation, speed/thermal stops. Eight stress endpoints add 2 ms input delay, 0.8/1.2 actuator gain and 2/30 ms lags; six prior damping alternatives also checked with delay. Not continuous robust bounds.',
 gate='Stable at all model and stress points; direct raw-gyro-to-command response <=1.05 times LQR172 at 10/20/40/80Hz; each scenario angle peak/IAE/wheel peak <=1.25x172; tail <=172+25rpm; contiguous clipping <=172+20ms; median peak command <0.97x172.',
 candidates=rows,selected=selected,qualified_count=len(qualified),baseline_full_clip_max_s=float(fullbase['max_contiguous_clip_s'].max()),baseline_full_tail_max_rpm=float(fullbase['wheel_tail'].max()))
(OUT/'lqr_reserve_scan.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
print('DONE models',len(models),'candidates',len(rows),'qualified',len(qualified),'selected',[(r['label'],r['id'],r['full_qualified']) for r in selected],flush=True)
