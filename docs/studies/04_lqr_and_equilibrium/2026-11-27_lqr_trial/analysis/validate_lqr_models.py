"""Frozen old/new model validation on first LQR ON pushes. No model refitting."""
from pathlib import Path
import sys,json
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DT=.002;DEG=180/np.pi
read=lambda p:json.loads(p.read_text(encoding='utf8'))
trial=read(OUT/'trial_results.json');r=next(x for x in trial['records'] if x['label']=='impact');c=r['config'];d=dict(np.load(OUT/'impact_arrays.npz'));t=d['t'];events=r['events']
base=ROOT/'experiments/2026-11-9_robustness_RL15/analysis/nonlinear';old=read(base/'frozen_validation.json');refined=read(base/'refined_validation.json');frozen=np.unique(np.vstack([old['frozen_models'],refined['revised_models']]),axis=0)
new=read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/identified_models.json');models=np.vstack([old['frozen_models'][0],new['center'],frozen,new['members']]);M=len(models)
AA=[];BB=[]
for G,J,Jw,tq,tw,*_ in models:
 A=np.zeros((5,5));B=np.zeros(5);A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=1/tq;B[4]=1/tw
 aug=np.zeros((6,6));aug[:5,:5]=A;aug[:5,5]=B;E=expm(aug*DT);AA.append(E[:5,:5]);BB.append(E[:5,5])
AA=np.array(AA);BB=np.array(BB)
coef=np.array([.962402522564,4.8143324852,1.14856994152,.00014253052359]);b=np.tan(np.pi*8*DT);b,a=b/(1+b),(1-b)/(1+b)

def rollout(e,offset):
 n=np.searchsorted(t,e['anchor_s']+offset)
 while d['tick'][n]-d['tick'][n-1]!=1:n+=1
 pre=d['valid']&(t>=e['anchor_s']-3)&(t<e['anchor_s']-1)
 thetaeq=np.median(d['observer_estimate_rad'][pre])-np.mean(d['torque_cmd_nm'][pre])/models[:,0]
 x=np.zeros((M,5));x[:,0]=d['observer_estimate_rad'][n]-thetaeq;x[:,1]=d['rate_rad_s'][n];x[:,2]=d['wheel_rpm'][n]*np.pi/30+x[:,1]
 begin=np.searchsorted(t,t[n]-.5);grid=np.arange(t[begin],t[n]-DT/2,DT);idx=np.searchsorted(t,grid,side='right')-1
 lag=np.full((M,2),d['torque_cmd_nm'][begin]);dec=np.exp(-DT/models[:,[3,4]])
 for u in d['torque_cmd_nm'][idx]:lag=dec*lag+(1-dec)*u
 x[:,3:5]=lag
 est=np.full(M,d['observer_estimate_rad'][n]);qf=np.full(M,d['rate_filtered_rad_s'][n]);prev=np.full(M,d['lqr_previous_nm'][n]);omega=np.full(M,d['lqr_wheel_rad_s'][n]);ref=d['lqr_reference_rad'][n];ys=[]
 for i in range(1001):
  raw=coef[0]*prev+coef[1]*(est-ref)+coef[2]*qf+coef[3]*omega;u=np.clip(raw,-c['limit.torque_nm'],c['limit.torque_nm'])
  ys.append(np.column_stack([est,qf,(x[:,2]-x[:,1])*30/np.pi,u]))
  oldq=x[:,1].copy();oldrel=x[:,2]-oldq;x=np.einsum('mij,mj->mi',AA,x)+BB*u[:,None]
  est+=x[:,1]*DT;qf=b*(x[:,1]+oldq)+a*qf;omega=oldrel+x[:,1];prev=u
 return t[n]+np.arange(1001)*DT,np.array(ys)

rows=[];fig,axs=plt.subplots(3,2,figsize=(13,10),layout='constrained')
for e in events:
 for off in [.15,.3,.6]:
  ts,y=rollout(e,off);mask=d['valid']&(t>=ts[0])&(t<=ts[-1]);actual=np.column_stack([d[k][mask] for k in ('observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm')]);pred=np.stack([np.column_stack([np.interp(t[mask],ts,y[:,j,k]) for k in range(4)]) for j in range(M)],axis=1)
  er=np.sqrt(np.mean((pred-actual[:,None,:])**2,axis=0));qn=er[:,1]*DEG/e['q_initial_deg_s']
  rows.append(dict(event=e['number'],offset=off,old_center_q_nrmse=float(qn[0]),new_center_q_nrmse=float(qn[1]),union_q_nrmse=np.quantile(qn,[0,.5,1]).tolist(),old_family_q_nrmse=float(np.median(qn[2:223])),new_family_q_nrmse=float(np.median(np.r_[qn[1],qn[223:]])),
   union_angle_rmse_deg=np.quantile(er[:,0]*DEG,[0,.5,1]).tolist(),union_wheel_rmse_rpm=np.quantile(er[:,2],[0,.5,1]).tolist(),
   actual_slow_change_deg=float(np.ptp(d['slow_applied_rad'][mask])*DEG),observer_minus_integral_deg=float((d['observer_estimate_rad'][mask][-1]-d['observer_estimate_rad'][mask][0]-np.trapezoid(d['rate_rad_s'][mask],t[mask]))*DEG)))
  if off==.3 and e['number'] in (3,4):
   col=e['number']-3
   for k in range(3):
    factor=[DEG,DEG,1][k];shift=e['pre_angle_deg']/DEG if k==0 else e['pre_rpm'] if k==2 else 0
    ax=axs[k,col];ax.fill_between(ts-e['anchor_s'],(y[:,:,k].min(axis=1)-shift)*factor,(y[:,:,k].max(axis=1)-shift)*factor,alpha=.2,label='Frozen union envelope')
    ax.plot(t[mask]-e['anchor_s'],(actual[:,k]-shift)*factor,'k',lw=1,label='Measured');ax.plot(ts-e['anchor_s'],(y[:,0,k]-shift)*factor,label='Old center');ax.plot(ts-e['anchor_s'],(y[:,1,k]-shift)*factor,label='New center');ax.grid(alpha=.25);ax.set_title(f'Push {e["number"]}')
 print('validated',e['number'],flush=True)
for ax,label in zip(axs[:,0],['Angle from pre-push (deg)','LP8 rate (deg/s)','Wheel change (rpm)']):ax.set_ylabel(label)
for ax in axs[-1]:ax.set_xlabel('Seconds since initial rate peak')
axs[0,0].legend(fontsize=8);fig.savefig(OUT/'lqr_frozen_validation.png',dpi=145);plt.close(fig)
summary={str(off):{key:np.quantile([z[key] if not isinstance(z[key],list) else z[key][1] for z in rows if z['offset']==off],[0,.5,1]).tolist() for key in ('old_center_q_nrmse','new_center_q_nrmse','old_family_q_nrmse','new_family_q_nrmse','union_q_nrmse','union_angle_rmse_deg','union_wheel_rmse_rpm','actual_slow_change_deg','observer_minus_integral_deg')} for off in (.15,.3,.6)}
(OUT/'lqr_frozen_validation.json').write_text(json.dumps(dict(models=models.tolist(),rows=rows,summary=summary,interpretation='Frozen pre-LQR models. 2 s autonomous predictions initialized from measured state; fixed slow ref and gyro-integrated angle. No hand-force calibration or fitted plant updates.'),indent=2),encoding='utf8')
print(json.dumps(summary,indent=2))
