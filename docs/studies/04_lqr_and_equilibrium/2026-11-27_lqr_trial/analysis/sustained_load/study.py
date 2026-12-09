"""Sustained-load reference-management study. Offline only; no firmware writes.

All load torques are COMMAND-EQUIVALENT engineering scenarios, not measured
hand force. Exact ZOH mechanical model, 500 Hz LQR, wheel cache and LP8.
"""
from pathlib import Path
import sys,json,itertools
import numpy as np
OUT=Path(__file__).resolve().parent;BASE=OUT.parent;ROOT=BASE.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
read=lambda p:json.loads(p.read_text(encoding='utf8'))
DT=.002;DEG=180/np.pi
fit=read(BASE/'p22_joint_results.json')['model'];nom=np.array(fit['center'])
models=np.array(read(BASE/'lqr_reserve_scan.json')['models']);co=read(BASE/'p21_partial_results.json')['coefficients'];alpha,K,R,W=[co[k] for k in ['memory','angle','rate','wheel']]
def plant(m):
 G,J,Jw,tq,tw=m[:5];A=np.zeros((5,5));B=np.zeros((5,2));A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw;B[3,0]=1/tq;B[4,0]=1/tw;B[1,1]=1/J
 aug=np.zeros((7,7));aug[:5,:5]=A;aug[:5,5:]=B;E=expm(aug*DT)
 A8=np.zeros((8,8));B8=np.zeros((8,2));A8[:5,:5]=E[:5,:5];B8[:5]=E[:5,5:]
 p=np.tan(np.pi*8*DT);b,a=p/(1+p),(1-p)/(1+p);A8[5,:5]=b*A8[1,:5];A8[5,1]+=b;A8[5,5]=a;B8[5]=b*B8[1]
 A8[7,2]=1;A8[7,1]=-1
 return A8,B8[:,0],B8[:,1]
schemes=[
 dict(name='current',kind='integral',ki=2.2e-6,fc=.1,slew=.006,limit=.2,rescue=False,momentum=True),
 dict(name='range_slew',kind='integral',ki=2.2e-6,fc=.1,slew=.02,limit=.5,rescue=False,momentum=False),
 dict(name='faster_integral',kind='integral',ki=8.8e-6,fc=.2,slew=.02,limit=.5,rescue=False,momentum=False),
 dict(name='momentum_equilibrium',kind='equilibrium',ki=1.1e-6,fc=.1,est_fc=.2,slew=.02,limit=.5,rescue=False,momentum=False),
 dict(name='momentum_equilibrium_rescue',kind='equilibrium',ki=1.1e-6,fc=.1,est_fc=.2,slew=.02,limit=.5,rescue=True,momentum=False),
]
def linear_matrix(m,scheme):
 A,B,_=plant(m);n=14 if scheme['kind']=='equilibrium' else 10
 def step(x):
  y=np.zeros(n);omega=x[7]+x[1];u=alpha*x[6]+K*(x[0]-x[8])+R*x[5]+W*omega
  y[:8]=A@x[:8]+B*u;y[6]=u;aslow=-np.expm1(-2*np.pi*scheme['fc']*DT);y[9]=x[9]+aslow*(omega-x[9])
  if scheme['kind']=='integral':y[8]=x[8]-scheme['ki']*DT*y[9]
  else:
   ae=-np.expm1(-2*np.pi*scheme['est_fc']*DT);y[10]=x[10]+ae*(x[0]-x[10]);y[11]=x[11]+ae*(x[1]-x[11]);y[12]=x[12]+ae*(omega-x[12]);beta=y[10]-(nom[1]/nom[0])*(y[11]-x[11])/DT-(nom[2]/nom[0])*(y[12]-x[12])/DT
   y[13]=x[13]-scheme['ki']*DT*y[9];y[8]=beta+y[13]
  return y
 return np.column_stack([step(v) for v in np.eye(n)])
def stability():
 rows=[]
 for sch in schemes:
  eig=[np.linalg.eigvals(linear_matrix(m,sch)) for m in models];radii=np.array([max(abs(z)) for z in eig]);decay=np.array([-np.log(max(abs(z)))/DT for z in eig])
  rows.append(dict(name=sch['name'],stable=int(sum(radii<1)),total=len(models),radius_range=np.quantile(radii,[0,.5,1]).tolist(),dominant_decay_per_s=np.quantile(decay,[0,.5,1]).tolist()))
 scan=[]
 for fc,mult in itertools.product([.1,.2,.3],[1,2,4,8]):
  sch=dict(schemes[0],ki=2.2e-6*mult,fc=fc);rs=np.array([max(abs(np.linalg.eigvals(linear_matrix(m,sch)))) for m in models]);scan.append(dict(fc=fc,ki_multiplier=mult,stable=int(sum(rs<1)),max_radius=float(max(rs))))
 return dict(schemes=rows,integral_grid=scan,assumption='Unsaturated continuously admitted slow updates, ideal angle, no nonlinear observer or state resets. Pointwise local stability only.')

SCENARIOS=[dict(name='load008',load=.08,bias_deg=0,rpm=0),dict(name='load015',load=.15,bias_deg=0,rpm=0),dict(name='load025',load=.25,bias_deg=0,rpm=0),dict(name='negative_bias',load=-.15,bias_deg=.1,rpm=0),dict(name='positive_bias',load=.15,bias_deg=-.1,rpm=0),dict(name='pre400',load=.15,bias_deg=0,rpm=400)]
def wave(t):
 # 10..11 s load ramp, 11..31 s hold, 31..32 s release, then recovery.
 return max(0,min(1,t-10,32-t))
def simulate(ms,sch,save_trace=False):
 ns=len(SCENARIOS);plants=[plant(m) for m in ms];A=np.repeat(np.array([p[0] for p in plants]),ns,axis=0);B=np.repeat(np.array([p[1] for p in plants]),ns,axis=0);E=np.repeat(np.array([p[2] for p in plants]),ns,axis=0)
 mm=np.repeat(ms,ns,axis=0);sc=SCENARIOS*len(ms);n=len(sc);G=mm[:,0];bias=np.array([s['bias_deg']/DEG for s in sc]);load=np.array([s['load'] for s in sc]);x=np.zeros((n,8));x[:,2]=[s['rpm']*np.pi/30 for s in sc];x[:,7]=x[:,2]
 ref=bias+W/K*x[:,2];wl=x[:,2].copy();mom=x[:,2].copy();qlp=np.zeros(n);wlp=x[:,2].copy();tlp=bias.copy();residual=ref-bias;quiet=np.zeros(n);alive=np.ones(n,dtype=bool)
 a=-np.expm1(-2*np.pi*sch['fc']*DT);am=-np.expm1(-2*np.pi*.1*DT);ae=-np.expm1(-2*np.pi*sch.get('est_fc',.2)*DT)
 limit=sch['limit']/DEG;slew=sch['slew']/DEG
 met={k:np.zeros(n) for k in ['wheel_peak','u_peak','angle_peak_deg','clip_s','motion_hold_s','range_s','slew_s','rescue_s','loaded_wheel_sum','loaded_wheel_sq','loaded_eq_error_sq','loaded_u_sum','recovery_wheel_peak','recovery_angle_peak_deg','tail_wheel_sum','tail_angle_sq','tail_ref_sum','final_wheel_rpm','ref_peak_deg']}
 lastbad=np.full(n,32.);trip=np.full(n,np.nan);trace=[];loaded_count=0;tail_count=0;w26=np.zeros(n);w31=np.zeros(n)
 for k in range(round(80/DT)):
  t=k*DT;w=x[:,7]+x[:,1];theta=x[:,0]+bias;q=x[:,1];qf=x[:,5];rpm=(x[:,2]-x[:,1])*30/np.pi;force=load*wave(t)
  raw=alpha*x[:,6]+K*(theta-ref)+R*qf+W*w;u=np.clip(raw,-1.6,1.6);sat=abs(raw)>=1.6
  fail=alive&((abs(rpm)>=3000)|(abs(x[:,0])*DEG>=15)|~np.isfinite(raw));trip[fail]=t;alive[fail]=False
  met['wheel_peak']=np.maximum(met['wheel_peak'],np.where(alive|fail,abs(rpm),0));met['u_peak']=np.maximum(met['u_peak'],np.where(alive,abs(u),0));met['angle_peak_deg']=np.maximum(met['angle_peak_deg'],np.where(alive,abs(x[:,0])*DEG,0));met['clip_s']+=sat*alive*DT;met['ref_peak_deg']=np.maximum(met['ref_peak_deg'],abs(ref)*DEG)
  # Equilibrium estimate always updates while control data is valid. No raw
  # finite difference: derivatives are those of first-order filtered states.
  tlp+=ae*(theta-tlp);dq=ae*(q-qlp)/DT;dw=ae*(w-wlp)/DT;qlp+=dq*DT;wlp+=dw*DT
  beta=tlp-(nom[1]/nom[0])*dq-(nom[2]/nom[0])*dw
  fast=abs(qf)*DEG>.3;anglehold=abs(theta-ref)*DEG>.25;blocked=fast|anglehold|sat
  if sch['rescue']:
   desired=np.clip(beta+residual,-limit,limit);change=np.clip(desired-ref,-slew*DT,slew*DT)
   relax=anglehold&((theta-ref)*change>0);unwind=sat&(raw*(-K*change)<0)
   blocked=fast|(anglehold&~relax)|(sat&~unwind);met['rescue_s']+=(~blocked&(relax|unwind)&alive)*DT
  met['motion_hold_s']+=blocked*alive*DT
  quiet=np.where(blocked,0,np.minimum(2.,quiet+DT));wl=np.where(blocked,w,wl+a*(w-wl));allowed=(quiet>=2)&alive
  mom+=am*(rpm*np.pi/30-mom)
  velocity=-sch['ki']*wl;maxslew=np.full(n,slew)
  if sch['momentum']:
   fraction=np.minimum(abs(wl),abs(mom))/(3000*np.pi/30);f=np.clip((fraction-.4)/(.7-.4),0,1);gain=1+f*f*(3-2*f);gain=np.where((wl*mom>0)&(rpm*mom>0)&(t>=5),gain,1);velocity*=gain;maxslew=np.minimum(slew*gain,.01/DEG)
  if sch['kind']=='integral':
   dv=np.clip(velocity,-maxslew,maxslew);proposal=ref+dv*DT;newref=np.clip(proposal,-limit,limit);rangehit=proposal!=newref;slewhit=velocity!=dv
  else:
   newres=np.clip(residual+velocity*DT,-.2/DEG,.2/DEG);target=beta+newres;bounded=np.clip(target,-limit,limit);delta=np.clip(bounded-ref,-slew*DT,slew*DT);newref=ref+delta;rangehit=target!=bounded;slewhit=abs(bounded-ref)>slew*DT
   # Integral projection: block outward accumulation at total-reference bound.
   outward=(target>limit)&(velocity>0)|(target<-limit)&(velocity<0);residual=np.where(allowed&~outward,newres,residual)
  met['range_s']+=rangehit*allowed*DT;met['slew_s']+=slewhit*allowed*DT
  if 26<=t<31:
   loaded_count+=1;met['loaded_wheel_sum']+=rpm;met['loaded_wheel_sq']+=rpm*rpm;met['loaded_eq_error_sq']+=(x[:,0]+force/G)**2*DEG**2;met['loaded_u_sum']+=u
  if k==round(26/DT):w26=rpm.copy()
  if k==round(31/DT):w31=rpm.copy()
  if t>=32:
   met['recovery_wheel_peak']=np.maximum(met['recovery_wheel_peak'],abs(rpm));met['recovery_angle_peak_deg']=np.maximum(met['recovery_angle_peak_deg'],abs(x[:,0])*DEG)
   bad=(abs(rpm)>100)|(abs(x[:,0])*DEG>.05)|(abs(qf)*DEG>.3);lastbad=np.where(bad,t,lastbad)
  if t>=75:
   tail_count+=1;met['tail_wheel_sum']+=rpm;met['tail_angle_sq']+=x[:,0]**2*DEG**2;met['tail_ref_sum']+=ref*DEG
  if save_trace and k%50==0:trace.append(np.stack([x[:,0]*DEG,rpm,u,ref*DEG,beta*DEG,allowed.astype(float)],axis=1))
  x=np.einsum('nij,nj->ni',A,x)+B*u[:,None]+E*force[:,None];x[:,6]=u;ref=np.where(allowed,newref,ref)
  x[~alive]=0;ref[~alive]=0
 met['loaded_wheel_mean_rpm']=met.pop('loaded_wheel_sum')/loaded_count;met['loaded_wheel_rms_rpm']=np.sqrt(met.pop('loaded_wheel_sq')/loaded_count);met['loaded_eq_error_rms_deg']=np.sqrt(met.pop('loaded_eq_error_sq')/loaded_count);met['loaded_mean_u_nm']=met.pop('loaded_u_sum')/loaded_count;met['loaded_wheel_slope_rpm_s']=(w31-w26)/5
 met['tail_wheel_mean_rpm']=met.pop('tail_wheel_sum')/tail_count;met['tail_angle_rms_deg']=np.sqrt(met.pop('tail_angle_sq')/tail_count);met['tail_ref_mean_deg']=met.pop('tail_ref_sum')/tail_count;met['final_wheel_rpm']=(x[:,2]-x[:,1])*30/np.pi;met['recovery_s']=np.where((lastbad<=75)&alive,lastbad-32,np.nan);met['trip_s']=trip
 met['required_ref_deg']=(bias-load/G)*DEG;met['static_ref_feasible']=abs(met['required_ref_deg'])<=sch['limit']
 met={key:val.reshape(len(ms),ns) for key,val in met.items()}
 return met,np.array(trace)
def clean(a):
 arr=np.asarray(a);v=arr[np.isfinite(arr)];return dict(n=int(len(v)),min=float(min(v)),median=float(np.median(v)),max=float(max(v))) if len(v) else dict(n=0,min=None,median=None,max=None)
def main():
 OUT.mkdir(exist_ok=True);stable=stability();(OUT/'stability.json').write_text(json.dumps(stable,indent=2),encoding='utf8');print('STABILITY',stable,flush=True)
 summaries={};allmetrics={}
 for sch in schemes:
  met,_=simulate(models,sch);cm,tr=simulate(np.array([nom]),sch,True);np.savez_compressed(OUT/(sch['name']+'_metrics.npz'),**met);np.savez_compressed(OUT/(sch['name']+'_center_trace.npz'),trace=tr,time=np.arange(len(tr))*.1)
  allmetrics[sch['name']]=met;rows=[]
  for j,scene in enumerate(SCENARIOS):
   alive=~np.isfinite(met['trip_s'][:,j]);feasible=met['static_ref_feasible'][:,j]&alive
   rows.append(dict(scenario=scene,trip_models=int(sum(~alive)),static_ref_feasible_models=int(sum(met['static_ref_feasible'][:,j])),metrics_surviving={k:clean(v[alive,j]) for k,v in met.items() if k not in ['trip_s','static_ref_feasible']},metrics_feasible={k:clean(v[feasible,j]) for k,v in met.items() if k in ['wheel_peak','loaded_wheel_mean_rpm','loaded_eq_error_rms_deg','recovery_s']},center={k:(float(v[0,j]) if np.isfinite(v[0,j]) else None) for k,v in cm.items()}))
  summaries[sch['name']]=rows;print('SIM',sch['name'],[(r['scenario']['name'],r['trip_models'],round(r['center']['wheel_peak'],1),r['center']['recovery_s']) for r in rows],flush=True)
 summary=dict(model_count=len(models),nominal_model=nom.tolist(),schemes=schemes,scenarios=SCENARIOS,stability=stable,results=summaries,assumptions='Nominal command-equivalent external torque. Same torque scenario for every model. 80 s, 1 s rise at 10 s, hold to 31 s, 1 s release, 500Hz. Ideal angle plus fixed calibration bias; no sensor noise, unknown contact nonlinearities or thermal dynamics. Current slow gates/2s admission/limits/momentum gain represented; proposed estimator uses nominal model ratios for all plants. Trip at 3000rpm or 15deg stops each simulation. Surviving and static-reference-feasible subsets explicitly separate. Pointwise model scenarios are not probabilities or proven safe-load bounds.')
 (OUT/'simulation_results.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf8')
if __name__=='__main__':main()
