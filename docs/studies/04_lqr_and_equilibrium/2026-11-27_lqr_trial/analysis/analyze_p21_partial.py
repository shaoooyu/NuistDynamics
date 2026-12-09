"""Audit the speed-aborted LQR p21; retain complete windows, never mark DONE.

No changes to full-run admission in the shared analyzer. No measurement
interpolation or hand-force assumption. All ratios use injected-reference fits.
"""
from pathlib import Path
import sys,json,hashlib,re
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from analyze_phase_blocks import load_audited,expected_wave,response_summary
from identification_blocks import block_schedule
from analyze_identification import fourier_fit
from analyze_lqr import audit
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi
read=lambda p:json.loads(p.read_text(encoding='utf8'))
pack=lambda z:dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
unpack=lambda z:complex(z['real'],z['imag'])
span=lambda x:np.quantile(x,[0,.5,1]).tolist()
P=OUT.parent/'20261127_172616_210757_LQR172_on_p21_c3cc64.csv'
lines,d,quality,end=load_audited(P)
assert all(x in lines for x in read(P.with_suffix('.config.json'))['metadata'])
c={m[1]:float(m[2]) for l in lines if (m:=re.match(r'# cfg (\S+)=(\S+)',l))}
coef={k:float(v) for k,v in re.findall(r'(memory|angle|rate|wheel)=([^ ]+)',next(l for l in lines if l.startswith('# lqr ')))}
previous=next(r for r in read(OUT/'trial_results.json')['records'] if r['label']=='on')['config']
assert c==previous
sch=block_schedule(next(l for l in lines if l.startswith('# identify ')),next(l for l in lines if l.startswith('# identify_wave ')),21)
ar=audit(P);assert ar['passed']
run=d['run_id']>0;active=run&np.isin(d['ident_phase'],[2,3,4]);t=d['ident_tick']*.002;wall=(d['ms']-d['ms'][0])*.001
valid=active&(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
assert np.array_equal(np.diff(d['tick'][active]),np.diff(d['ident_tick'][active]))
assert np.all(d['ident_reason'][active]==0) and np.all(d['ident_phase'][run&~active]==6)
abort=np.flatnonzero(run&(d['ident_phase']==6))[0]
assert d['ident_reason'][abort]==8 and d['tick'][abort]-d['tick'][abort-1]==1
expected_phase=np.where(t<10,2,4)
for block in sch['blocks']:
 if 'phase' in block:expected_phase[(t>=block['start_s'])&(t<block['end_s'])]=3
assert np.array_equal(d['ident_phase'][active],expected_phase[active])
wave_error=float(max(abs(d['requested_nm'][active]-expected_wave(t,sch)[active])))
sum_error=float(max(abs(d['torque_cmd_nm'][valid]-d['base_nm'][valid]-d['applied_nm'][valid])))
assert wave_error<2e-6 and sum_error<2e-6 and max(abs(d['applied_nm'][active]-d['requested_nm'][active]))<1e-8
assert np.all(d['applied_nm'][abort:]==0)
np.savez_compressed(OUT/'p21_partial_arrays.npz',**d)
channels=['applied_nm','torque_cmd_nm','rate_rad_s','wheel_rpm','observer_estimate_rad','rate_filtered_rad_s','iq_ma','observer_correction_rad','lqr_reference_rad']
ys=np.column_stack([d[k] for k in channels]);periods=[];excluded=[]
for st,phase,amp in zip(sch['period_starts_s'],sch['phase_by_period'],sch['peak_nm_by_period']):
 m=valid&(t>=st)&(t<st+20)
 if st+20>t[abort] or sum(m)<9900:
  excluded.append(dict(start_s=st,end_s=st+20,received_valid=int(sum(m)),reason='not fully observed before speed abort'));continue
 cs=fourier_fit(t[m],ys[m]);cs0=fourier_fit(t[m],ys[m],False);v=dict(zip(channels,cs[10]));v0=dict(zip(channels,cs0[10]));assert abs(abs(v['applied_nm'])-amp)<2e-6
 q,u,w=v['rate_rad_s'],v['torque_cmd_nm'],v['wheel_rpm']*np.pi/30
 z=np.exp(2j*np.pi*.55*.002)
 pp=dict(q=q/u,omega=(w+q)/u,theta=v['observer_estimate_rad']/u)
 pp0=dict(q=v0['rate_rad_s']/v0['torque_cmd_nm'],omega=(v0['wheel_rpm']*np.pi/30+v0['rate_rad_s'])/v0['torque_cmd_nm'])
 freq=np.arange(1,101)/20;off=(freq>=.15)&(freq<=3);off[10]=False
 periods.append(dict(start_s=st,phase=phase,amp=amp,samples=int(sum(m)),mean_rpm=float(np.mean(d['wheel_rpm'][m])),rpm_slope=float(np.polyfit(t[m]-st,d['wheel_rpm'][m],1)[0]),max_abs_rpm=float(max(abs(d['wheel_rpm'][m]))),
  h={k:pack(v[k]/v['applied_nm']) for k in channels},plant={k:pack(v) for k,v in pp.items()},no_trend_plant={k:pack(v) for k,v in pp0.items()},
  no_trend_h={k:pack(v0[k]/v0['applied_nm']) for k in channels},
  observer_over_discrete_integrated_q=pack(v['observer_estimate_rad']/(q*.002/(1-1/z))),
  tone_to_adjacent=float(abs(q)/np.sqrt(np.mean(abs(cs[[9,11],2])**2))),
  off_target_q_rms_deg_s=float(np.sqrt(np.sum(abs(cs[off,2])**2)/2)*DEG),
  iq_rms_A=float(np.sqrt(np.mean(d['iq_ma'][m]**2))*.001),mean_torque_nm=float(np.mean(d['torque_cmd_nm'][m])),
  slow_range_deg=span(d['slow_applied_rad'][m]*DEG),observer_correction_peak_rad=float(abs(v['observer_correction_rad']))))
 print('WINDOW',st,amp,'q/d',abs(q/v['applied_nm'])*DEG,'Pq',pack(pp['q']),'rpm',periods[-1]['mean_rpm'],flush=True)

bridge=ROOT/'experiments/2026-11-27_lqr_bridge';old=read(bridge/'analysis/p21_frequency.json')
assert hashlib.sha256((bridge/old['source']).read_bytes()).hexdigest()==old['source_sha256']['.csv']
def aggregate(ps):
 h={k:np.mean([unpack(p['h'][k]) for p in ps]) for k in channels if k in ps[0]['h']}
 plants=dict(q=h['rate_rad_s']/h['torque_cmd_nm'],omega=(h['wheel_rpm']*np.pi/30+h['rate_rad_s'])/h['torque_cmd_nm'])
 q=np.array([unpack(p['h']['rate_rad_s']) for p in ps]);u=np.array([unpack(p['h']['torque_cmd_nm']) for p in ps])
 return dict(n=len(ps),h={k:pack(v) for k,v in h.items()},plant={k:pack(v) for k,v in plants.items()},
  rate_gain_deg_per_nm=abs(h['rate_rad_s'])*DEG,rate_scatter=float(np.sqrt(np.mean(abs(q-q.mean())**2))/abs(q.mean())),
  rate_gain_each_deg_per_nm=(abs(q)*DEG).tolist(),total_gain_each=abs(u).tolist())
groups={};comparisons={}
for amp in [.006,.018]:
 key=str(amp);npers=[p for p in periods if p['amp']==amp];oa=[p for p in old['periods'] if p['amp']==amp and p['phase']=='A'];oaall=[p for p in old['periods'] if p['amp']==amp]
 groups[key]=dict(lqr_A=aggregate(npers),legacy_A=aggregate(oa),legacy_AB=aggregate(oaall))
 g=groups[key];comp={}
 for name in ['legacy_A','legacy_AB']:
  comp[name]={}
  for k in ['rate_rad_s','torque_cmd_nm','wheel_rpm','iq_ma']:
   ratio=unpack(g['lqr_A']['h'][k])/unpack(g[name]['h'][k]);ratios=[abs(unpack(n['h'][k])/unpack(o['h'][k])) for n in npers for o in (oa if name=='legacy_A' else oaall)]
   comp[name][k]=dict(gain_change_pct=100*(abs(ratio)-1),phase_change_deg=float(np.angle(ratio,deg=True)),all_pairs_gain_change_pct=span(100*(np.array(ratios)-1)))
 comparisons[key]=comp

def interval(label,m):
 return dict(name=label,n=int(sum(m)),wall_start_s=float(wall[m][0]),wall_end_s=float(wall[m][-1]),wheel_rpm=span(d['wheel_rpm'][m]),
  rpm_slope=float(np.polyfit(wall[m]-wall[m][0],d['wheel_rpm'][m],1)[0]),slow_deg=span(d['slow_applied_rad'][m]*DEG),
  ref_deg=span(d['lqr_reference_rad'][m]*DEG),observer_deg=span(d['observer_estimate_rad'][m]*DEG),
  torque_mean_nm=float(np.mean(d['torque_cmd_nm'][m])),torque_peak_nm=float(max(abs(d['torque_cmd_nm'][m]))),
  rate_filtered_rms_deg_s=float(np.sqrt(np.mean(d['rate_filtered_rad_s'][m]**2))*DEG))
start=np.flatnonzero(active)[0];bal=(d['mode']==2)&(d['faults']==0)
intervals=[interval('last_30s_before_ident',bal&(wall>=wall[start]-30)&(wall<wall[start])),interval('ident_all',valid),interval('post_abort',bal&(np.arange(len(t))>=abort))]
for st,en in [(0,20),(82,102),(164,169.594)]:
 m=valid&(t>=st)&(t<en);intervals.append(interval(f'background_{st:g}_{en:g}',m))
result=dict(source=P.name,sha256={ext:hashlib.sha256(P.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json']},
 user_confirmation='No contacts; same mechanical, FOC and observer configuration.',config=c,coefficients=coef,config_matches_previous_on=True,quality=quality,end=end,bin_csv_equal=True,lqr_audit=ar,
 completed=False,loss_fraction=quality['sample_tick_gaps']/(len(t)+quality['sample_tick_gaps']),wave_error_nm=wave_error,total_sum_error_nm=sum_error,
 ident_start_wall_s=float(wall[start]),abort=dict(wall_s=float(wall[abort]),ident_s=float(t[abort]),reason=8,reason_name='IDENT_SPEED',previous_sample_rpm=float(d['wheel_rpm'][abort-1]),current_sample_rpm=float(d['wheel_rpm'][abort]),balance_continues=bool(np.all(d['mode'][abort:]==2))),
 active_peak_torque_nm=float(max(abs(d['torque_cmd_nm'][valid]))),active_clipped_samples=int(sum((d['lqr_flags'][valid].astype(int)&8)!=0)),
 slow_active_span_deg=float(np.ptp(d['slow_applied_rad'][valid])*DEG),schedule=sch,periods=periods,excluded_periods=excluded,groups=groups,comparisons=comparisons,intervals=intervals,
 interpretation='Incomplete experiment; four complete A-phase windows. Window/pair ranges describe scatter, not confidence or independent repetitions. No B-phase LQR evidence.')
(OUT/'p21_partial_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
print('GROUPS',json.dumps(groups,indent=2),flush=True);print('COMPARE',json.dumps(comparisons,indent=2),flush=True);print('INTERVALS',json.dumps(intervals,indent=2),flush=True)
fig,axs=plt.subplots(5,1,figsize=(12,11),sharex=True,layout='constrained')
ix=np.flatnonzero(bal)[::5]
for ax,k,fac,unit in zip(axs,['wheel_rpm','slow_applied_rad','rate_filtered_rad_s','applied_nm','torque_cmd_nm'],[1,DEG,DEG,1,1],['Wheel (rpm)','Slow reference (deg)','LP8 rate (deg/s)','Injection (nominal Nm)','Command (nominal Nm)']):
 ax.plot(wall[ix],d[k][ix]*fac,lw=.6);ax.axvline(wall[start],ls='--',color='gray',label='Ident start');ax.axvline(wall[abort],ls='--',color='red',label='800 rpm abort')
 for p in periods:ax.axvspan(wall[start]+p['start_s'],wall[start]+p['start_s']+20,color='green',alpha=.1)
 ax.set_ylabel(unit);ax.grid(alpha=.2)
axs[0].axhline(800,color='red',ls=':',lw=.7);axs[0].legend();axs[-1].set_xlabel('Seconds since first recorded sample')
fig.savefig(OUT/'p21_partial_overview.png',dpi=145);plt.close(fig)
