"""Validate p21/p22-only fits on the earlier eight LQR hand-push recoveries."""
from pathlib import Path
import sys,json
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
read=lambda p:json.loads(p.read_text(encoding='utf8'));span=lambda a:np.quantile(a,[0,.5,1]).tolist()
DT=.002;DEG=180/np.pi
r=next(x for x in read(OUT/'trial_results.json')['records'] if x['label']=='impact');d=dict(np.load(OUT/'impact_arrays.npz'));t=d['t'];events=r['events'];fit=read(OUT/'p22_joint_results.json')['model'];models=np.array([fit['center']]+fit['members']);M=len(models)
AA=[];BB=[]
for G,J,Jw,tq,tw,*_ in models:
 A=np.zeros((5,5));B=np.zeros(5);A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=1/tq;B[4]=1/tw
 aug=np.zeros((6,6));aug[:5,:5]=A;aug[:5,5]=B;E=expm(aug*DT);AA.append(E[:5,:5]);BB.append(E[:5,5])
AA=np.array(AA);BB=np.array(BB);c=read(OUT/'p21_partial_results.json')['coefficients'];coef=np.array([c[k] for k in ['memory','angle','rate','wheel']]);p=np.tan(np.pi*8*DT);b,a=p/(1+p),(1-p)/(1+p)
rows=[]
for e in events:
 for off in [.15,.3,.6]:
  n=np.searchsorted(t,e['anchor_s']+off)
  while d['tick'][n]-d['tick'][n-1]!=1:n+=1
  pre=d['valid']&(t>=e['anchor_s']-3)&(t<e['anchor_s']-1);eq=np.median(d['observer_estimate_rad'][pre])-np.mean(d['torque_cmd_nm'][pre])/models[:,0]
  x=np.zeros((M,5));x[:,0]=d['observer_estimate_rad'][n]-eq;x[:,1]=d['rate_rad_s'][n];x[:,2]=d['wheel_rpm'][n]*np.pi/30+x[:,1]
  begin=np.searchsorted(t,t[n]-.5);grid=np.arange(t[begin],t[n]-DT/2,DT);idx=np.searchsorted(t,grid,side='right')-1;lag=np.full((M,2),d['torque_cmd_nm'][begin]);dec=np.exp(-DT/models[:,[3,4]])
  for u in d['torque_cmd_nm'][idx]:lag=dec*lag+(1-dec)*u
  x[:,3:5]=lag;est=np.full(M,d['observer_estimate_rad'][n]);qf=np.full(M,d['rate_filtered_rad_s'][n]);prev=np.full(M,d['lqr_previous_nm'][n]);omega=np.full(M,d['lqr_wheel_rad_s'][n]);ref=d['lqr_reference_rad'][n];ys=[]
  for i in range(1001):
   raw=coef[0]*prev+coef[1]*(est-ref)+coef[2]*qf+coef[3]*omega;u=np.clip(raw,-1.6,1.6);ys.append(np.column_stack([est,qf,(x[:,2]-x[:,1])*30/np.pi,u]));oldq=x[:,1].copy();oldrel=x[:,2]-oldq;x=np.einsum('mij,mj->mi',AA,x)+BB*u[:,None];est+=x[:,1]*DT;qf=b*(x[:,1]+oldq)+a*qf;omega=oldrel+x[:,1];prev=u
  ts=t[n]+np.arange(1001)*DT;y=np.array(ys);mask=d['valid']&(t>=ts[0])&(t<=ts[-1]);actual=np.column_stack([d[k][mask] for k in ['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm']]);pred=np.stack([np.column_stack([np.interp(t[mask],ts,y[:,j,k]) for k in range(4)]) for j in range(M)],axis=1);err=np.sqrt(np.mean((pred-actual[:,None,:])**2,axis=0));qn=err[:,1]*DEG/e['q_initial_deg_s']
  rows.append(dict(event=e['number'],offset=off,center_q_nrmse=float(qn[0]),family_q_nrmse=span(qn),center_angle_rmse_deg=float(err[0,0]*DEG),family_wheel_rmse_rpm=span(err[:,2])))
summary={str(off):{key:span([v[key] if not isinstance(v[key],list) else v[key][1] for v in rows if v['offset']==off]) for key in ['center_q_nrmse','family_q_nrmse','center_angle_rmse_deg','family_wheel_rmse_rpm']} for off in [.15,.3,.6]}
out=dict(models=models.tolist(),rows=rows,summary=summary,interpretation='No fitting to push data. 2 s autonomous closed-loop prediction initialized after initial peak; q error normalized by initial peak. Past 0.5 s command initializes lags. Ideal gyro-integrated angle, frozen slow ref; no future measured command input. Does not predict unknown hand-contact phase or full fall envelope.')
(OUT/'two_frequency_push_validation.json').write_text(json.dumps(out,indent=2),encoding='utf8');print(json.dumps(summary,indent=2))
