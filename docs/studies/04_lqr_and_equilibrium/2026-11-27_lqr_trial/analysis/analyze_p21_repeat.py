"""Joint comparison of aborted and complete LQR p21 against legacy p21."""
from pathlib import Path
import sys,json,io,re,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
from analyze_identification import fourier_fit
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
read=lambda p:json.loads(p.read_text(encoding='utf8'))
pack=lambda z:dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
unpack=lambda z:complex(z['real'],z['imag'])
span=lambda a:np.quantile(a,[0,.5,1]).tolist()
DEG=180/np.pi
full=read(OUT/'p21_complete/phase_blocks_summary.json')[0];P=Path(full['source'])
digest=hashlib.sha256(P.read_bytes()).hexdigest();lines=P.read_text(encoding='utf-8-sig').splitlines();hi=next(i for i,l in enumerate(lines) if l.startswith('tick,'))
a=np.loadtxt(io.StringIO('\n'.join(l for l in lines[hi+1:] if l and l[0].isdigit())),delimiter=',');d=dict(zip(lines[hi].split(','),a.T))
c={m[1]:float(m[2]) for l in lines if (m:=re.match(r'# cfg (\S+)=(\S+)',l))}
first=read(OUT/'p21_partial_results.json');assert c==first['config'];assert full['lqr']['passed']
assert all(l in lines for l in read(P.with_suffix('.config.json'))['metadata'])
np.savez_compressed(OUT/'p21_complete_arrays.npz',**d)
channels=['applied_nm','torque_cmd_nm','rate_rad_s','wheel_rpm','observer_estimate_rad','iq_ma']
t=d['ident_tick']*.002;wall=(d['ms']-d['ms'][0])*.001;active=(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4]);ys=np.column_stack([d[k] for k in channels]);periods=[]
for p in full['periods']:
 st=p['start_s'];m=active&(t>=st)&(t<st+20);cs=fourier_fit(t[m],ys[m]);v=dict(zip(channels,cs[10]));q,u,w=v['rate_rad_s'],v['torque_cmd_nm'],v['wheel_rpm']*np.pi/30
 periods.append(dict(start_s=st,amp=p['tone_peak_nm'],phase=p['phase'],samples=int(sum(m)),mean_rpm=float(np.mean(d['wheel_rpm'][m])),
  h={k:pack(v[k]/v['applied_nm']) for k in channels},plant=dict(q=pack(q/u),omega=pack((w+q)/u)),
  observer_over_integrated_q=pack(v['observer_estimate_rad']/(q*.002/(1-np.exp(-2j*np.pi*.55*.002)))),
  tone_to_adjacent=float(abs(q)/np.sqrt(np.mean(abs(cs[[9,11],2])**2)))))
old=read(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/p21_frequency.json')
datasets={'legacy':old['periods'],'lqr_first':first['periods'],'lqr_repeat':periods}
def agg(ps):
 h={k:np.mean([unpack(p['h'][k]) for p in ps]) for k in channels};q=np.array([unpack(p['h']['rate_rad_s']) for p in ps])
 return dict(n=len(ps),h={k:pack(v) for k,v in h.items()},plant=dict(q=pack(h['rate_rad_s']/h['torque_cmd_nm']),omega=pack((h['wheel_rpm']*np.pi/30+h['rate_rad_s'])/h['torque_cmd_nm'])),
  q_gain_deg_per_nm=float(abs(h['rate_rad_s'])*DEG),q_scatter=float(np.sqrt(np.mean(abs(q-q.mean())**2))/abs(q.mean())),q_each=(abs(q)*DEG).tolist())
groups={};comparisons={}
for amp in [.006,.018]:
 key=str(amp);groups[key]={label:agg([p for p in ps if p['amp']==amp]) for label,ps in datasets.items()};com={}
 for label in ['lqr_first','lqr_repeat']:
  n=[p for p in datasets[label] if p['amp']==amp];o=[p for p in datasets['legacy'] if p['amp']==amp]
  pairs=[(a,b) for a in n for b in o if a['phase']==b['phase']]
  com[label]={}
  for k in ['rate_rad_s','torque_cmd_nm','wheel_rpm','iq_ma']:
   ratio=unpack(groups[key][label]['h'][k])/unpack(groups[key]['legacy']['h'][k])
   com[label][k]=dict(mean_gain_change_pct=float(100*(abs(ratio)-1)),phase_change_deg=float(np.angle(ratio,deg=True)),
    same_phase_pairs_change_pct=span([100*(a['h'][k]['gain']/b['h'][k]['gain']-1) for a,b in pairs]))
 comparisons[key]=com

st=np.flatnonzero(active)[0];en=np.flatnonzero(active)[-1];quiet=(d['mode']==2)&(wall>=wall[st]-30)&(wall<wall[st])
drift=dict(ident_start_wall_s=float(wall[st]),ident_duration_s=348,wheel_start_rpm=float(d['wheel_rpm'][st]),wheel_end_rpm=float(d['wheel_rpm'][en]),
 wheel_range_rpm=span(d['wheel_rpm'][active]),endpoint_average_rpm_s=float((d['wheel_rpm'][en]-d['wheel_rpm'][st])/348),
 last30s_pre_rpm_slope=float(np.polyfit(wall[quiet]-wall[st],d['wheel_rpm'][quiet],1)[0]),last30s_pre_rpm_range=span(d['wheel_rpm'][quiet]),
 slow_frozen_deg=float(d['slow_applied_rad'][st]*DEG),slow_span_deg=float(np.ptp(d['slow_applied_rad'][active])*DEG),
 max_abs_command_nm=float(max(abs(d['torque_cmd_nm'][active]))),clipped_samples=int(sum((d['lqr_flags'][active].astype(int)&8)!=0)),
 observer_start_deg=float(d['observer_estimate_rad'][st]*DEG),observer_end_deg=float(d['observer_estimate_rad'][en]*DEG))

# Independent well-conditioned trend/window estimators for complete high-tone blocks.
oldarrays=dict(np.load(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/p21_arrays.npz'));sens={}
for name,degree,weighted in [('harmonic_linear',1,False),('harmonic_quadratic',2,False),('harmonic_cubic',3,False),('hann_linear',1,True),('hann_quadratic',2,True)]:
 rec={}
 for label,data in [('legacy',oldarrays),('lqr_repeat',d)]:
  ttall=data['ident_tick']*.002;hh=[]
  for start in [122,142,204,224]:
   m=(data['run_id']>0)&(data['ident_phase']==3)&(ttall>=start)&(ttall<start+20);tt=ttall[m];yy=np.column_stack([data[k][m] for k in channels]);tc=(tt-start-10)/20;fs=np.array([.55,1.1,1.65]);ph=2*np.pi*(tt[:,None]-10)*fs
   X=np.column_stack([tc**j for j in range(degree+1)]+[np.cos(ph),np.sin(ph)]);weights=np.sqrt(.5-.5*np.cos(2*np.pi*(tt-start)/20)) if weighted else np.ones(len(tt))
   b,_,rank,sv=np.linalg.lstsq(X*weights[:,None],yy*weights[:,None],rcond=None);assert rank==X.shape[1]
   v=b[degree+1]-1j*b[degree+4];hh.append(v/v[0])
  h=np.mean(hh,axis=0);rec[label]=dict(q_gain_deg_per_nm=float(abs(h[2])*DEG),plant_q=pack(h[2]/h[1]),plant_w=pack((h[3]*np.pi/30+h[2])/h[1]))
 rec['q_gain_change_pct']=100*(rec['lqr_repeat']['q_gain_deg_per_nm']/rec['legacy']['q_gain_deg_per_nm']-1);sens[name]=rec

# Retain all models, report compatibility counts under explicit error budgets.
modelresult=read(OUT/'p21_model_assessment.json');target=np.array([unpack(groups['0.018']['lqr_repeat']['plant'][k]) for k in ['q','omega']]);joint={}
for budget in [.05,.10,.15,.20]:
 chosen=[]
 for mm in modelresult['models']:
  pred=np.array([unpack(mm['plant_q']),unpack(mm['plant_w'])]);ee=abs(pred/target-1)
  if ee[0]<=budget and ee[1]<=.05 and mm['relative_complex_errors'][0]<=budget and mm['relative_complex_errors'][1]<=.05:chosen.append(mm)
 joint[str(budget)]=dict(count=len(chosen),parameter_ranges=[span([m['model'][i] for m in chosen]) for i in range(5)] if chosen else [])
newpoints={label:dict(**g['plant'],G_plus_w2J=float(-2*np.pi*.55*(1/unpack(g['plant']['q'])).imag)) for label,g in groups['0.018'].items()}
repeat_A=agg([p for p in periods if p['amp']==.018 and p['phase']=='A']);repeat_B=agg([p for p in periods if p['amp']==.018 and p['phase']=='B'])
compatible=[]
for mm in modelresult['models']:
 pred=np.array([unpack(mm['plant_q']),unpack(mm['plant_w'])]);ee=abs(pred/target-1)
 if max(ee)<=.05 and max(mm['relative_complex_errors'])<=.05:compatible.append((mm,ee))
representatives=[]
for desired_G in [47.5,56.5,65.5]:
 mm,ee=min(compatible,key=lambda a:abs(a[0]['model'][0]-desired_G)+max(a[1][0],a[0]['relative_complex_errors'][0]))
 model=mm['model'];G,J,Jw,tq,tw=model[:5];A=np.zeros((5,5));B=np.zeros(5);A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J;A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=1/tq;B[4]=1/tw
 M=np.zeros((6,6));M[:5,:5]=A;M[:5,5]=B;E=expm(M*.002);ff=.7;z=np.exp(2j*np.pi*ff*.002);xx=np.linalg.solve(z*np.eye(5)-E[:5,:5],E[:5,5]);pq,pw=xx[1],xx[2];co=first['coefficients']
 v=np.tan(np.pi*8*.002);lp=v/(1+v)*(1+1/z)/(1-(1-v)/(1+v)/z)
 cp=(co['angle']*pq*.002/(1-1/z)+co['rate']*lp*pq+co['wheel']*((pw-pq)/z+pq))/(1-co['memory']/z)
 representatives.append(dict(model=model[:5],first_error=mm['relative_complex_errors'],repeat_error=ee.tolist(),predicted_p22_q_gain_deg_per_nm=float(abs(pq/(1-cp))*DEG),predicted_p22_plant_q=pack(pq)))
out=dict(source=P.name,sha256={ext:hashlib.sha256(P.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json']},
 config_matches_first=True,quality=full['quality'],lqr_audit=full['lqr'],completed=True,
 confirmation='User confirmed both p21 records have no contacts and unchanged mechanical, FOC and observer configurations.',
 loss_fraction=full['quality']['sample_tick_gaps']/(len(t)+full['quality']['sample_tick_gaps']),periods=periods,groups=groups,comparisons=comparisons,drift=drift,
 repeat_high_A=repeat_A,repeat_high_B=repeat_B,independent_estimators=sens,plant_points=newpoints,joint_model_admission=joint,representative_models=representatives,
 interpretation='Window pair ranges and model budgets are not confidence intervals. Keep incomplete first run separate; only repeat has both phases. One-frequency model constraints do not identify G and J separately.')
assert hashlib.sha256(P.read_bytes()).hexdigest()==digest
(OUT/'p21_joint_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
print('GROUPS',json.dumps(groups,indent=2));print('COMPARE',json.dumps(comparisons,indent=2));print('DRIFT',drift);print('TREND',sens);print('MODELS',joint);print('POINTS',newpoints)

fig,axs=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
for i,(k,scale,unit) in enumerate([('rate_rad_s',DEG,'Rate / injection ((deg/s)/Nm)'),('torque_cmd_nm',1,'Total command / injection'),('wheel_rpm',1,'Wheel / injection (rpm/Nm)')]):
 for j,(label,ps) in enumerate(datasets.items()):
  for phase,marker in [('A','o'),('B','^')]:
   vs=[p['h'][k]['gain']*scale for p in ps if p['amp']==.018 and p['phase']==phase]
   if vs:axs[i].scatter(np.full(len(vs),j+(-.05 if phase=='A' else .05)),vs,marker=marker,label=phase if j==2 else None,color=['gray','tab:orange','tab:blue'][j])
  mean=groups['0.018'][label]['h'][k]['gain']*scale;axs[i].plot([j-.18,j+.18],[mean,mean],color='black')
 axs[i].set_xticks([0,1,2],['Legacy A+B','LQR first A','LQR repeat A+B']);axs[i].tick_params(axis='x',labelsize=9);axs[i].set_ylabel(unit);axs[i].grid(axis='y',alpha=.25)
axs[0].legend(title='Phase');fig.suptitle('0.55 Hz, 18 mNm; individual 20 s windows and complex-mean amplitude')
fig.savefig(OUT/'p21_joint_comparison.png',dpi=150);plt.close(fig)
fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True,layout='constrained')
for label,data in [('First (speed abort)',dict(np.load(OUT/'p21_partial_arrays.npz'))),('Repeat (complete)',d)]:
 m=(data['run_id']>0)&np.isin(data['ident_phase'],[2,3,4]);ii=np.flatnonzero(m)[::10];tt=data['ident_tick'][ii]*.002
 for ax,k,fac in zip(axs,['wheel_rpm','slow_applied_rad','applied_nm'],[1,DEG,1000]):ax.plot(tt,data[k][ii]*fac,label=label,lw=.8)
for ax,unit in zip(axs,['Wheel (rpm)','Frozen slow reference (deg)','Injection (mNm)']):ax.set_ylabel(unit);ax.grid(alpha=.25)
axs[0].axhline(800,color='red',ls='--',lw=.7);axs[0].legend();axs[-1].set_xlabel('Seconds since identification start')
fig.savefig(OUT/'p21_joint_drift.png',dpi=145);plt.close(fig)
