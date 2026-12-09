"""Complete LQR p22, two-frequency equivalent models and held-phase checks."""
from pathlib import Path
import sys,json,io,re,hashlib,itertools
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from scipy.optimize import least_squares
from analyze_identification import fourier_fit
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
read=lambda p:json.loads(p.read_text(encoding='utf8'))
pack=lambda z:dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
unpack=lambda z:complex(z['real'],z['imag'])
span=lambda a:np.quantile(a,[0,.5,1]).tolist()
DEG=180/np.pi;S=2j*np.pi*np.array([.55,.7])
full=read(OUT/'p22_complete/phase_blocks_summary.json')[0];P=Path(full['source']);digest=hashlib.sha256(P.read_bytes()).hexdigest()
lines=P.read_text(encoding='utf-8-sig').splitlines();hi=next(i for i,l in enumerate(lines) if l.startswith('tick,'))
a=np.loadtxt(io.StringIO('\n'.join(l for l in lines[hi+1:] if l and l[0].isdigit())),delimiter=',');d=dict(zip(lines[hi].split(','),a.T))
c={m[1]:float(m[2]) for l in lines if (m:=re.match(r'# cfg (\S+)=(\S+)',l))}
first=read(OUT/'p21_partial_results.json');joint=read(OUT/'p21_joint_results.json');assert c==first['config'] and full['lqr']['passed']
assert all(l in lines for l in read(P.with_suffix('.config.json'))['metadata'])
np.savez_compressed(OUT/'p22_arrays.npz',**d)
channels=['applied_nm','torque_cmd_nm','rate_rad_s','wheel_rpm','observer_estimate_rad','iq_ma']
t=d['ident_tick']*.002;wall=(d['ms']-d['ms'][0])*.001;active=(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4]);ys=np.column_stack([d[k] for k in channels]);periods=[]
for p in full['periods']:
 st=p['start_s'];m=active&(t>=st)&(t<st+20);cs=fourier_fit(t[m],ys[m]);v=dict(zip(channels,cs[13]));q,u,w=v['rate_rad_s'],v['torque_cmd_nm'],v['wheel_rpm']*np.pi/30
 periods.append(dict(start_s=st,amp=p['tone_peak_nm'],phase=p['phase'],samples=int(sum(m)),mean_rpm=float(np.mean(d['wheel_rpm'][m])),
  h={k:pack(v[k]/v['applied_nm']) for k in channels},plant=dict(q=pack(q/u),omega=pack((w+q)/u)),
  observer_over_integrated_q=pack(v['observer_estimate_rad']/(q*.002/(1-np.exp(-2j*np.pi*.7*.002)))),
  tone_to_adjacent=float(abs(q)/np.sqrt(np.mean(abs(cs[[12,14],2])**2)))))
bridge=ROOT/'experiments/2026-11-27_lqr_bridge';old=read(bridge/'analysis/p22_frequency.json')
assert hashlib.sha256((bridge/old['source']).read_bytes()).hexdigest()==old['source_sha256']['.csv']
def agg(ps):
 h={k:np.mean([unpack(p['h'][k]) for p in ps]) for k in channels};q=np.array([unpack(p['h']['rate_rad_s']) for p in ps])
 return dict(n=len(ps),h={k:pack(v) for k,v in h.items()},plant=dict(q=pack(h['rate_rad_s']/h['torque_cmd_nm']),omega=pack((h['wheel_rpm']*np.pi/30+h['rate_rad_s'])/h['torque_cmd_nm'])),q_gain_deg_per_nm=float(abs(h['rate_rad_s'])*DEG),q_scatter=float(np.sqrt(np.mean(abs(q-q.mean())**2))/abs(q.mean())))
groups=dict(lqr=agg(periods),legacy=agg(old['periods']));comparison={}
for k in ['rate_rad_s','torque_cmd_nm','wheel_rpm','iq_ma']:
 ratio=unpack(groups['lqr']['h'][k])/unpack(groups['legacy']['h'][k]);pairs=[100*(a['h'][k]['gain']/b['h'][k]['gain']-1) for a in periods for b in old['periods'] if a['phase']==b['phase']]
 comparison[k]=dict(mean_gain_change_pct=100*(abs(ratio)-1),phase_change_deg=float(np.angle(ratio,deg=True)),same_phase_pair_changes_pct=span(pairs))
st=np.flatnonzero(active)[0];en=np.flatnonzero(active)[-1];before=(d['mode']==2)&(wall>=wall[st]-30)&(wall<wall[st])
drift=dict(record_duration_s=float(wall[-1]),start_wall_s=float(wall[st]),ident_duration_s=184,wheel_start_rpm=float(d['wheel_rpm'][st]),wheel_end_rpm=float(d['wheel_rpm'][en]),wheel_range_rpm=span(d['wheel_rpm'][active]),
 slow_deg=float(d['slow_applied_rad'][st]*DEG),slow_span_deg=float(np.ptp(d['slow_applied_rad'][active])*DEG),max_abs_command_nm=float(max(abs(d['torque_cmd_nm'][active]))),clipped_samples=int(sum((d['lqr_flags'][active].astype(int)&8)!=0)),pre30_rpm_range=span(d['wheel_rpm'][before]),pre30_slope=float(np.polyfit(wall[before]-wall[st],d['wheel_rpm'][before],1)[0]))

def components(m):
 G,J,Jw,tq,tw=m[:5];return np.vstack([S/(G-J*S*S)/(1+tq*S),1/(Jw*S*(1+tw*S))])
def fit(target):
 aa=-S.imag*(1/target[0]).imag;j=(aa[1]-aa[0])/(S[1].imag**2-S[0].imag**2);g=aa[0]-S[0].imag**2*j
 def residual(v):
  er=(components(v)-target)/abs(target);return np.r_[er.real.ravel(),er.imag.ravel()]
 result=least_squares(residual,[np.clip(g,1,150),np.clip(j,.2,15),.0085,.01,.02],bounds=([1,.2,.003,.001,.001],[150,15,.02,.08,.08]),x_scale='jac',ftol=1e-12,xtol=1e-12,gtol=1e-12)
 assert result.success
 return np.r_[result.x,1,0,.00280706549],abs(components(result.x)/target-1)
pp21=[p for p in joint['periods'] if p['amp']==.018];pp22=periods
def points(ps):
 g=agg(ps);return np.array([unpack(g['plant'][k]) for k in ['q','omega']])
target=np.column_stack([points(pp21),points(pp22)]);center,err=fit(target);members=[];errors=[]
for p,q in itertools.product(pp21,pp22):
 tar=np.array([[unpack(z['plant'][key]) for z in [p,q]] for key in ['q','omega']]);model,error=fit(tar);members.append(model);errors.append(error)
members=np.array(members);held=[]
for pa,pb in itertools.product(['A','B'],repeat=2):
 train=np.column_stack([points([p for p in ps if p['phase']==ph]) for ps,ph in zip([pp21,pp22],[pa,pb])]);test=np.column_stack([points([p for p in ps if p['phase']!=ph]) for ps,ph in zip([pp21,pp22],[pa,pb])]);m,e=fit(train)
 held.append(dict(train_phases=[pa,pb],model=m.tolist(),held_errors=abs(components(m)/test-1).tolist()))
prior=read(OUT/'p21_model_assessment.json')['models'];compatibility={}
for budget in [.05,.1,.15]:
 chosen=[]
 for p in prior:
  e=abs(components(p['model'])/target-1)
  if max(e[0])<=budget and max(e[1])<=.05:chosen.append(p['model'])
 compatibility[str(budget)]=dict(count=len(chosen),model_parameter_ranges=[span(np.array(chosen)[:,i]) for i in range(5)] if chosen else [])
predictions=[dict(model=p['model'],predicted_gain=p['predicted_p22_q_gain_deg_per_nm'],measured_gain=groups['lqr']['q_gain_deg_per_nm'],relative_amplitude_error_pct=100*(p['predicted_p22_q_gain_deg_per_nm']/groups['lqr']['q_gain_deg_per_nm']-1)) for p in joint['representative_models']]
# Explicit systematic sensitivity, conditional on the no-damping algebra.
aa=[np.array([-om*(1/unpack(p['plant']['q'])).imag for p in ps]) for om,ps in zip(S.imag,[pp21,pp22])];budgets={}
for eta in [0,.02,.05]:
 vals=[]
 for a,b in itertools.product([aa[0].min()*(1-eta),aa[0].max()*(1+eta)],[aa[1].min()*(1-eta),aa[1].max()*(1+eta)]):
  j=(b-a)/(S[1].imag**2-S[0].imag**2);vals.append([a-j*S[0].imag**2,j])
 budgets[str(eta)]=dict(G=span(np.array(vals)[:,0]),J=span(np.array(vals)[:,1]))

# Independent sparse/hann fits to quantify extraction-method sensitivity.
oldarrays=dict(np.load(bridge/'analysis/p22_arrays.npz'));sens={}
for name,degree,weighted in [('harmonic_linear',1,False),('harmonic_quadratic',2,False),('harmonic_cubic',3,False),('hann_linear',1,True),('hann_quadratic',2,True)]:
 rec={}
 for label,data in [('legacy',oldarrays),('lqr',d)]:
  ttall=data['ident_tick']*.002;hh=[]
  for start in [40,60,122,142]:
   mask=(data['run_id']>0)&(data['ident_phase']==3)&(ttall>=start)&(ttall<start+20);tt=ttall[mask];yy=np.column_stack([data[k][mask] for k in channels]);tc=(tt-start-10)/20;fs=np.array([.7,1.4,2.1]);ph=2*np.pi*(tt[:,None]-10)*fs
   X=np.column_stack([tc**j for j in range(degree+1)]+[np.cos(ph),np.sin(ph)]);weights=np.sqrt(.5-.5*np.cos(2*np.pi*(tt-start)/20)) if weighted else np.ones(len(tt))
   b,_,rank,sv=np.linalg.lstsq(X*weights[:,None],yy*weights[:,None],rcond=None);assert rank==X.shape[1]
   v=b[degree+1]-1j*b[degree+4];hh.append(v/v[0])
  h=np.mean(hh,axis=0);rec[label]=dict(q_gain_deg_per_nm=float(abs(h[2])*DEG),plant_q=pack(h[2]/h[1]),plant_w=pack((h[3]*np.pi/30+h[2])/h[1]))
 rec['q_gain_change_pct']=100*(rec['lqr']['q_gain_deg_per_nm']/rec['legacy']['q_gain_deg_per_nm']-1);sens[name]=rec
out=dict(source=P.name,source_sha256={ext:hashlib.sha256(P.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json']},confirmed_no_contacts_unchanged_config=True,config=c,quality=full['quality'],lqr_audit=full['lqr'],completed=True,
 loss_fraction=full['quality']['sample_tick_gaps']/(len(t)+full['quality']['sample_tick_gaps']),periods=periods,groups=groups,comparison=comparison,drift=drift,p21_frozen_representative_predictions=predictions,independent_estimators=sens,
 model=dict(center=center.tolist(),center_relative_errors=err.tolist(),members=members.tolist(),member_ranges=[span(members[:,i]) for i in range(5)],member_fit_error=span(np.array(errors).max(axis=(1,2))),held_phase=held,assumed_systematic_A_error=budgets,prior_models_compatibility=compatibility,target=[[pack(z) for z in row] for row in target]),
 interpretation='Equivalent nominal-command model. Two-frequency high-amplitude fits; members are window pair sensitivity, not independent trials or confidence. COM and physical calibration remain unidentified. No firmware edits.')
assert hashlib.sha256(P.read_bytes()).hexdigest()==digest
(OUT/'p22_joint_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
print('GAIN',groups,'COMPARE',comparison,'DRIFT',drift,'PREDICTIONS',predictions,flush=True);print('CENTER',center,'ERROR',err,'RANGES',out['model']['member_ranges'],'HELD',held,'BUDGET',budgets,'PRIOR',compatibility,flush=True);print('SENS',[(k,v['q_gain_change_pct']) for k,v in sens.items()])
fig,axs=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for ax,freq,pp,oldps in zip(axs,[.55,.7],[pp21,pp22],[read(bridge/'analysis/p21_frequency.json')['periods'],old['periods']]):
 for j,ps in enumerate([oldps,pp]):
  ps=[p for p in ps if p['amp']==.018]
  for phase,marker in [('A','o'),('B','^')]:
   vals=[p['h']['rate_rad_s']['gain']*DEG for p in ps if p['phase']==phase];ax.scatter(np.full(len(vals),j+(-.05 if phase=='A' else .05)),vals,marker=marker,color=['gray','tab:blue'][j],label=phase if j==1 else None)
  mean=agg(ps)['q_gain_deg_per_nm'];ax.plot([j-.16,j+.16],[mean,mean],color='black')
 ax.set_xticks([0,1],['Legacy','LQR172']);ax.set_title(f'{freq:g} Hz, 18 mNm');ax.set_ylabel('Rate / injection ((deg/s)/nominal Nm)');ax.grid(axis='y',alpha=.2);ax.legend(title='Phase')
fig.savefig(OUT/'lqr_two_frequency_comparison.png',dpi=150);plt.close(fig)
