"""Frequency/model and drift sensitivity for incomplete LQR p21. Offline only."""
from pathlib import Path
import sys,json
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
read=lambda p:json.loads(p.read_text(encoding='utf8'))
pack=lambda z:dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
unpack=lambda z:complex(z['real'],z['imag'])
span=lambda a:np.quantile(a,[0,.5,1]).tolist()
DEG=180/np.pi;DT=.002;s=2j*np.pi*.55;z=np.exp(s*DT);integ=DT/(1-1/z)
r=read(OUT/'p21_partial_results.json');g=r['groups']['0.018'];c=r['coefficients']
def lp(f):
 t=np.tan(np.pi*f*DT);return t/(1+t)*(1+1/z)/(1-(1-t)/(1+t)/z)
def predict(Pq,Pw,theta=None):
 theta=integ*Pq if theta is None else theta
 # Controller sees prior published relative wheel plus current raw rate.
 omega=(Pw-Pq)/z+Pq
 cl=(c['angle']*theta+c['rate']*lp(8)*Pq+c['wheel']*omega)/(1-c['memory']/z)
 co=112*theta+(8+10*lp(2.5))*lp(8)*Pq+.0036414*omega
 return dict(lqr=pack(Pq/(1-cl)),legacy=pack(Pq/(1-co)),lqr_over_legacy=float(abs((1-co)/(1-cl))))

counterfactual={}
for label,v in g.items():
 pq,pw=[unpack(v['plant'][k]) for k in ['q','omega']]
 th=unpack(v['h']['observer_estimate_rad'])/unpack(v['h']['torque_cmd_nm'])
 counterfactual[label]=dict(ideal_gyro_integration=predict(pq,pw),measured_theta_transfer=predict(pq,pw,th),
  G_plus_omega_squared_J_if_no_damping_or_body_lag=float(-s.imag*(1/pq).imag))

frozen=ROOT/'experiments/2026-11-9_robustness_RL15/analysis/nonlinear'
old=read(frozen/'frozen_validation.json');rev=read(frozen/'refined_validation.json')
oldm=np.unique(np.vstack([old['frozen_models'],rev['revised_models']]),axis=0)
new=read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/identified_models.json')
models=np.unique(np.vstack([oldm,new['center'],new['members']]),axis=0)
target=np.array([unpack(g['lqr_A']['plant'][k]) for k in ['q','omega']]);modelrows=[]
for m in models:
 G,J,Jw,tq,tw=m[:5];A=np.zeros((5,5));B=np.zeros(5)
 A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw
 A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=1/tq;B[4]=1/tw
 aug=np.zeros((6,6));aug[:5,:5]=A;aug[:5,5]=B;E=expm(aug*DT)
 xx=np.linalg.solve(z*np.eye(5)-E[:5,:5],E[:5,5]);pq,pw=xx[1],xx[2]
 pred=predict(pq,pw)
 modelrows.append(dict(model=m.tolist(),plant_q=pack(pq),plant_w=pack(pw),relative_complex_errors=(abs(np.array([pq,pw])/target-1)).tolist(),prediction=pred))
admission={}
for tol in [.05,.10,.15,.20]:
 chosen=[v for v in modelrows if v['relative_complex_errors'][0]<=tol and v['relative_complex_errors'][1]<=.05]
 admission[str(tol)]=dict(count=len(chosen),assumption=f'q complex error <= {tol:g}; wheel <= 0.05; engineering tolerance, not confidence',
  parameter_ranges=[span([v['model'][i] for v in chosen]) for i in range(5)] if chosen else [],
  predicted_lqr_q_gain_range=span([v['prediction']['lqr']['gain']*DEG for v in chosen]) if chosen else [])

# Trend sensitivity: same received samples and frequency grid, trend degrees 1..3.
datasets={'lqr':dict(np.load(OUT/'p21_partial_arrays.npz')),'legacy':dict(np.load(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/p21_arrays.npz'))}
sens={};channels=['applied_nm','torque_cmd_nm','rate_rad_s','wheel_rpm','observer_estimate_rad']
for label,d in datasets.items():
 sens[label]={};t=d['ident_tick']*DT
 for degree in [1,2,3]:
  rows=[]
  for st in [122,142]:
   mask=(d['run_id']>0)&(d['ident_phase']==3)&(t>=st)&(t<st+20);tt=t[mask];y=np.column_stack([d[k][mask] for k in channels]);f=np.arange(1,101)/20
   phase=2*np.pi*(tt[:,None]-10)*f;trend=(tt-tt.mean())/20
   X=np.column_stack([trend**n for n in range(degree+1)]+[np.cos(phase),np.sin(phase)])
   beta,_,rank,sval=np.linalg.lstsq(X,y,rcond=None);assert rank==X.shape[1]
   cs=beta[degree+1:degree+101]-1j*beta[degree+101:degree+201];v=cs[10]
   rows.append(dict(start_s=st,h={k:pack(x/v[0]) for k,x in zip(channels,v)},condition=float(sval[0]/sval[-1])))
  h={k:np.mean([unpack(v['h'][k]) for v in rows]) for k in channels}
  pq=h['rate_rad_s']/h['torque_cmd_nm'];pw=(h['wheel_rpm']*np.pi/30+h['rate_rad_s'])/h['torque_cmd_nm']
  sens[label][str(degree)]=dict(rows=rows,rate_gain_deg_per_nm=float(abs(h['rate_rad_s'])*DEG),plant_q=pack(pq),plant_w=pack(pw),G_plus_omega_squared_J=float(-s.imag*(1/pq).imag))
trend_comparison={str(n):100*(sens['lqr'][str(n)]['rate_gain_deg_per_nm']/sens['legacy'][str(n)]['rate_gain_deg_per_nm']-1) for n in [1,2,3]}

# Dense periodic basis + high polynomial trends is nearly collinear. Keep the
# failed diagnostics above, but use well-conditioned independent estimators
# below to assess sensitivity rather than accepting arbitrary polynomial fits.
alternatives={}
for name,degree,weighted,lowfreq in [('harmonic_linear',1,False,False),('harmonic_quadratic',2,False,False),('harmonic_cubic',3,False,False),('hann_linear',1,True,False),('hann_quadratic',2,True,False),('low_nuisance_linear',1,False,True)]:
 rec={}
 for label,d in datasets.items():
  ttall=d['ident_tick']*DT;hs=[];conditions=[]
  for st in [122,142]:
   mask=(d['run_id']>0)&(d['ident_phase']==3)&(ttall>=st)&(ttall<st+20);tt=ttall[mask];yy=np.column_stack([d[k][mask] for k in channels]);tc=(tt-st-10)/20
   fs=np.array([.05,.10,.15,.20,.25,.55,1.1,1.65] if lowfreq else [.55,1.1,1.65]);bi=list(fs).index(.55);n=len(fs)
   ph=2*np.pi*(tt[:,None]-10)*fs;XX=np.column_stack([tc**j for j in range(degree+1)]+[np.cos(ph),np.sin(ph)])
   weights=np.sqrt(.5-.5*np.cos(2*np.pi*(tt-st)/20)) if weighted else np.ones(len(tt))
   bb,_,rank,sv=np.linalg.lstsq(XX*weights[:,None],yy*weights[:,None],rcond=None);assert rank==XX.shape[1]
   vv=bb[degree+1+bi]-1j*bb[degree+1+n+bi];hs.append(vv/vv[0]);conditions.append(float(sv[0]/sv[-1]))
  h=np.mean(hs,axis=0);pq=h[2]/h[1];pw=(h[3]*np.pi/30+h[2])/h[1]
  rec[label]=dict(q_gain_deg_per_nm=float(abs(h[2])*DEG),plant_q=pack(pq),plant_w=pack(pw),condition_max=max(conditions))
 rec['q_gain_change_pct']=100*(rec['lqr']['q_gain_deg_per_nm']/rec['legacy']['q_gain_deg_per_nm']-1)
 alternatives[name]=rec

# Drift evidence: zero injected impulse over completed smooth tone blocks;
# mean command is not net wheel acceleration (unknown losses/load).
d=datasets['lqr'];t=d['ident_tick']*DT;wall=(d['ms']-d['ms'][0])*.001;active=(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
starts=np.flatnonzero(active);first,last=starts[[0,-1]];ident_start=wall[first]
bg=[]
for start,end in [(0,20),(20,82),(82,102),(102,164),(164,169.594)]:
 mask=active&(t>=start)&(t<end);ii=np.flatnonzero(mask)
 # Mean sampled requested torque, not gap-filled integral.
 bg.append(dict(start_s=start,end_s=end,wheel_start_rpm=float(d['wheel_rpm'][ii[0]]),wheel_end_rpm=float(d['wheel_rpm'][ii[-1]]),
  mean_injection_nm=float(np.mean(d['applied_nm'][mask])),slow_deg=float(d['slow_applied_rad'][ii[0]]*DEG)))
delta_w=d['wheel_rpm'][last]-d['wheel_rpm'][first];avg_acc=delta_w/(t[last]-t[first])
drift=dict(wheel_start_rpm=float(d['wheel_rpm'][first]),wheel_end_rpm=float(d['wheel_rpm'][last]),net_rpm=float(delta_w),endpoint_average_rpm_s=float(avg_acc),
 body_angle_start_deg=float(d['observer_estimate_rad'][first]*DEG),body_angle_end_deg=float(d['observer_estimate_rad'][last]*DEG),
 frozen_slow_deg=float(d['slow_applied_rad'][first]*DEG),backgrounds=bg,
 post_abort_duration_s=float(wall[-1]-wall[last+1]),
 note='Only 0.5 s after abort: cannot evaluate subsequent slow-reference recovery. Slow gate quiet admission is 2 s.')
out=dict(frequency_hz=.55,measured_point=g['lqr_A']['plant'],counterfactual=counterfactual,model_count=len(models),models=modelrows,admission=admission,
 trend_sensitivity=sens,trend_comparison_percent=trend_comparison,independent_estimators=alternatives,drift=drift,
 dense_polynomial_warning='Dense Fourier basis plus quadratic/cubic trends gives condition numbers 2.5e4/1.0e7. Those variants are ill-conditioned diagnostics, not admissible uncertainty bounds. Use linear dense basis and independent sparse/windowed estimators.',
 interpretation='Conditional local frequency predictions, not measured controller crossover experiments. No broad-band stability or unique physical parameter identification from one frequency. Do not permanently discard models using assumed error thresholds.')
(OUT/'p21_model_assessment.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
print('COUNTERFACTUAL',json.dumps(counterfactual,indent=2));print('ADMISSION',json.dumps(admission,indent=2));print('TREND',json.dumps(sens,indent=2));print('TREND_COMPARISON',trend_comparison);print('DRIFT',json.dumps(drift,indent=2))

fig,axs=plt.subplots(1,3,figsize=(14,4),layout='constrained')
for i,(key,scale,lab) in enumerate([('rate_rad_s',DEG,'Rate / injection ((deg/s)/Nm)'),('torque_cmd_nm',1,'Total command / injection'),('wheel_rpm',1,'Wheel / injection (rpm/Nm)')]):
 for j,label in enumerate(['legacy_A','lqr_A']):
  group=g[label];vals=np.array(group['rate_gain_each_deg_per_nm'] if key=='rate_rad_s' else group['total_gain_each'] if key=='torque_cmd_nm' else [])
  if key=='wheel_rpm':
   per=r['periods'] if label=='lqr_A' else read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/p21_frequency.json')['periods']
   vals=np.array([p['h'][key]['gain'] for p in per if p['amp']==.018 and p['phase']=='A'])
  axs[i].scatter(np.full(len(vals),j),vals,color=['tab:gray','tab:blue'][j]);axs[i].plot([j-.12,j+.12],[group['h'][key]['gain']*scale]*2,color='black')
 axs[i].set_xticks([0,1],['Legacy A','LQR A']);axs[i].set_ylabel(lab);axs[i].grid(axis='y',alpha=.25)
fig.suptitle('0.55 Hz, 18 mNm: two complete steady windows per controller; bars = complex-mean amplitude')
fig.savefig(OUT/'p21_high_amplitude_comparison.png',dpi=145);plt.close(fig)
