from pathlib import Path
import sys,json,importlib.util
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from scipy.signal import find_peaks,welch
from scipy.optimize import linear_sum_assignment
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from analyze_lqr import audit
DEG=180/np.pi
spec=importlib.util.spec_from_file_location('ring',ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py');ring=importlib.util.module_from_spec(spec);spec.loader.exec_module(ring)
def save(name,o): (OUT/name).write_text(json.dumps(o,indent=2,allow_nan=False),encoding='utf8')
def span(a):return [float(x) for x in np.quantile(a,[0,.5,1])]
def rms(a):return float(np.sqrt(np.mean(a*a)))
records=json.loads((OUT/'initial_audit.json').read_text());old=json.loads((ROOT/'experiments/2026-11-27_lqr_bridge/analysis/bridge_results.json').read_text());datasets={}
for r in records:
 r['audit']=audit(OUT.parent/r['source']);assert r['audit']['passed'],r['audit']
 d=dict(np.load(OUT/f"{r['label']}_arrays.npz"));datasets[r['label']]=d
 r['loss_percent']=100*r['quality']['sample_tick_gaps']/(r['quality']['sample_tick_gaps']+r['quality']['received_samples'])
r=dict(label='legacy',source=old['source'],config=old['config']);records.append(r)
d=dict(np.load(ROOT/'experiments/2026-11-27_lqr_bridge/analysis/bridge_arrays.npz'));datasets['legacy']=d
d['slow_applied_rad']=d['slow']

def event_metrics(d):
 t=d['t'];valid=d['valid'];q=d['rate_filtered_rad_s']*DEG;th=d['observer_estimate_rad']*DEG;events=[]
 ix,_=find_peaks(np.where(valid&(t>30),abs(q),0),height=.5,distance=3500,prominence=.3)
 for number,i in enumerate(ix,1):
  anchor=t[i];tt=t-anchor;sg=np.sign(q[i]);pre=valid&(tt>=-3)&(tt<-1);post=valid&(tt>=6)&(tt<10)
  base=np.median(th[pre]);baseq=np.median(q[pre]);basew=np.median(d['wheel_rpm'][pre]);q0=abs(q[i]-baseq)
  win=valid&(tt>=-.5)&(tt<8);first=valid&(tt>=-.5)&(tt<1);rev=valid&(tt>=.15)&(tt<4);m3=valid&(tt>=0)&(tt<3);tail=valid&(tt>=.3)&(tt<3)
  refs={}
  for name,b in [('pre',base),('post',np.median(th[post]))]:
   pk=float(max(sg*(th[first]-b)));back=float(max(0,max(-sg*(th[rev]-b))))
   refs[name]=dict(first_deg=pk,reverse_deg=back,reverse_ratio=back/pk,iae3_deg_s=float(np.trapezoid(abs(th[m3]-b),t[m3])),recovery_s=ring.settling(t,valid,(abs(th-b)<=.05)&(abs(q-baseq)<=.3),anchor))
  flagkey='lqr_flags' if 'lqr_flags' in d else 'dynamic_flags';clipbit=8 if flagkey=='lqr_flags' else 16
  clip=win&((d[flagkey].astype(int)&clipbit)!=0)
  ids=np.flatnonzero(clip);groups=np.split(ids,np.flatnonzero((np.diff(ids)!=1)|(np.diff(d['tick'][ids])!=1))+1) if len(ids) else []
  qrel=sg*(q-baseq);revq=valid&(tt>=.15)&(tt<1.4);q2=valid&(tt>=1)&(tt<3)
  fits=[ring.fit_mode(tt[valid],qrel[valid],s,e,tr) for s,e in [(.3,2.5),(.5,3),(.7,3.5)] for tr in [False,True]]
  events.append(dict(number=number,anchor_s=float(anchor),direction=float(sg),pre_rpm=float(basew),pre_angle_deg=float(base),post_angle_deg=float(np.median(th[post])),pre_command_nm=float(np.mean(d['torque_cmd_nm'][pre])),q_initial_deg_s=float(q0),
   references=refs,gyro_recovery_s=ring.settling(t,valid,abs(q-baseq)<=.3,anchor),gyro_relative_recovery_s=ring.settling(t,valid,abs(q-baseq)<=.1*q0,anchor),
   q_tail_iae_over_peak_s=float(np.trapezoid(abs(q[tail]-baseq),t[tail])/q0),gyro_reverse_ratio=float(max(0,max(-qrel[revq]))/q0),gyro_second_forward_ratio=float(max(0,max(qrel[q2]))/q0),
   first_angle_per_rate_s=refs['pre']['first_deg']/q0,iae3_pre_per_rate_s2=refs['pre']['iae3_deg_s']/q0,iae3_post_per_rate_s2=refs['post']['iae3_deg_s']/q0,
   wheel_excursion_rpm=float(max(abs(d['wheel_rpm'][win]-basew))),wheel_excursion_per_rate=float(max(abs(d['wheel_rpm'][win]-basew))/q0),peak_abs_rpm=float(max(abs(d['wheel_rpm'][win]))),
   peak_torque_nm=float(max(abs(d['torque_cmd_nm'][win]))),torque_per_rate=float(max(abs(d['torque_cmd_nm'][win]))/q0),clipped_received_ms=int(sum(clip)*2),max_contiguous_clip_ms=max([len(g)*2 for g in groups],default=0),
   slow_change_2s_deg=float(np.ptp(d['slow_applied_rad'][valid&(tt>=.3)&(tt<2.3)])*DEG),max_gap_ms=float(max(np.diff(t[win]))*1000),mode_fits=fits))
 return events

def quiet(d,start,end):
 t=d['t'];m=d['valid']&(t>=start)&(t<end);q=d['rate_filtered_rad_s']*DEG;th=d['observer_estimate_rad']*DEG
 ids=np.flatnonzero(m);chunks=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1);ps=[]
 for chunk in chunks:
  for j in range(0,len(chunk)-1023,1024):
   ix=chunk[j:j+1024];f,P=welch(np.vstack([d['rate_rad_s'][ix]*DEG,d['torque_cmd_nm'][ix],d['iq_ma'][ix]/1000]),fs=500,nperseg=1024,axis=1);ps.append(P)
 bands={}
 if ps:
  P=np.mean(ps,axis=0)
  for lo,hi in [(1,10),(10,40),(40,100)]:
   k=(f>=lo)&(f<=hi);bands[f'{lo}_{hi}']=np.sqrt(np.trapezoid(P[:,k],f[k],axis=1)).tolist()
 return dict(start_s=start,end_s=end,n=int(m.sum()),roll_mean_deg=float(np.mean(th[m])),roll_std_deg=float(np.std(th[m])),raw_roll_std_deg=float(np.std(d['roll_rad'][m])*DEG),q_rms_deg_s=rms(q[m]),raw_rate_rms_deg_s=rms(d['rate_rad_s'][m])*DEG,
  torque_rms_nm=rms(d['torque_cmd_nm'][m]),torque_std_nm=float(np.std(d['torque_cmd_nm'][m])),wheel_rpm=span(d['wheel_rpm'][m]),slow_deg=span(d['slow_applied_rad'][m]*DEG),spectrum_windows=len(ps),spectrum_bands=bands,
  observer_hold_fraction=float(np.mean((d['observer_flags'][m].astype(int)&1024)==0)),observer_uncertain_fraction=float(np.mean((d['observer_flags'][m].astype(int)&2048)!=0)))

for r in records:
 d=datasets[r['label']];r['events']=event_metrics(d)
 r['quiet_common']=quiet(d,30,75)
 r['quiet_late']=quiet(d,60,80)
 r['event_summary']={k:span([e[k] for e in r['events'] if e[k] is not None]) for k in ('q_initial_deg_s','gyro_recovery_s','gyro_relative_recovery_s','q_tail_iae_over_peak_s','gyro_reverse_ratio','gyro_second_forward_ratio','first_angle_per_rate_s','iae3_pre_per_rate_s2','iae3_post_per_rate_s2','wheel_excursion_per_rate','torque_per_rate','peak_torque_nm')} if r['events'] else {}
 if r['label']=='impact':r['quiet_final']=quiet(d,260,290)
 print(r['label'],'quiet',json.dumps(r['quiet_common']),flush=True)
 print(r['label'],'events',json.dumps([{k:e[k] for k in ('number','anchor_s','q_initial_deg_s','gyro_recovery_s','gyro_relative_recovery_s','first_angle_per_rate_s','peak_torque_nm','clipped_received_ms','max_contiguous_clip_ms','pre_rpm')} for e in r['events']]),flush=True)

new=next(r['events'] for r in records if r['label']=='impact');old=next(r['events'] for r in records if r['label']=='legacy');matches=[]
keys=['gyro_recovery_s','gyro_relative_recovery_s','q_tail_iae_over_peak_s','gyro_reverse_ratio','gyro_second_forward_ratio','first_angle_per_rate_s','iae3_pre_per_rate_s2','iae3_post_per_rate_s2','wheel_excursion_per_rate','torque_per_rate']
for sign in [-1,1]:
 n=[e for e in new if e['direction']==sign];o=[e for e in old if e['direction']==sign];cost=np.abs(np.log(np.array([e['q_initial_deg_s'] for e in n])[:,None]/np.array([e['q_initial_deg_s'] for e in o])[None,:]))
 rows,cols=linear_sum_assignment(cost)
 for a,b in zip(rows,cols):
  e,f=n[a],o[b]
  matches.append(dict(lqr=e['number'],legacy=f['number'],direction=sign,q_ratio=e['q_initial_deg_s']/f['q_initial_deg_s'],pre_rpm_difference=e['pre_rpm']-f['pre_rpm'],changes_percent={k:100*(e[k]/f[k]-1) if f[k] else None for k in keys}))
comparison=dict(matches=matches,matched_change_range={k:span([m['changes_percent'][k] for m in matches if m['changes_percent'][k] is not None]) for k in keys},
 all_event_summary={label:next(r['event_summary'] for r in records if r['label']==label) for label in ('legacy','impact')},
 same_direction_all_pairs=[dict(lqr=e['number'],legacy=f['number'],q_ratio=e['q_initial_deg_s']/f['q_initial_deg_s'],changes_percent={k:100*(e[k]/f[k]-1) if f[k] else None for k in keys}) for e in new for f in old if e['direction']==f['direction'] and .8<=e['q_initial_deg_s']/f['q_initial_deg_s']<=1.2])
save('trial_results.json',dict(records=records,comparison=comparison,user_confirmation='8 alternating short pushes, no other contacts or mechanical/FOC/observer changes.'))
print('MATCHES',json.dumps(comparison['matches'],indent=2));print('MATCH_RANGE',json.dumps(comparison['matched_change_range'],indent=2))
# Main comparison: common units, event peaks annotated; plot decimation only.
fig,axs=plt.subplots(5,3,figsize=(16,12),sharex='col',layout='constrained')
for j,label in enumerate(('shadow','on','impact')):
 d=datasets[label];m=d['valid'];ix=np.flatnonzero(m)[::5];t=d['t'];r=next(r for r in records if r['label']==label)
 for k,(field,factor,ylabel) in enumerate([('observer_estimate_rad',DEG,'Observer roll (deg)'),('rate_filtered_rad_s',DEG,'LP8 rate (deg/s)'),('wheel_rpm',1,'Wheel (rpm)'),('torque_cmd_nm',1,'Command (nominal Nm)'),('slow_applied_rad',DEG,'Slow reference (deg)')]):
  ax=axs[k,j];ax.plot(t[ix],d[field][ix]*factor,lw=.6);ax.grid(alpha=.25)
  if j==0:ax.set_ylabel(ylabel)
  for e in r['events']:ax.axvline(e['anchor_s'],alpha=.25,color='tab:red')
 axs[0,j].set_title(label);axs[-1,j].set_xlabel('Seconds since first sample')
fig.savefig(OUT/'trial_overview.png',dpi=145);plt.close(fig)
fig,axs=plt.subplots(3,2,figsize=(13,10),layout='constrained')
for col,label in enumerate(('legacy','impact')):
 d=datasets[label];t=d['t'];ev=next(r['events'] for r in records if r['label']==label)
 for e in ev:
  tt=t-e['anchor_s'];m=d['valid']&(tt>=-.4)&(tt<4);sg=e['direction'];q0=e['q_initial_deg_s'];pre=d['valid']&(tt>=-3)&(tt<-1)
  axs[0,col].plot(tt[m],sg*(d['rate_filtered_rad_s'][m]*DEG-np.median(d['rate_filtered_rad_s'][pre]*DEG))/q0,label=str(e['number']),lw=.8)
  axs[1,col].plot(tt[m],sg*(d['observer_estimate_rad'][m]*DEG-e['pre_angle_deg'])/q0,lw=.8)
  axs[2,col].plot(tt[m],sg*d['torque_cmd_nm'][m]/q0,lw=.8)
 for ax in axs[:,col]:ax.grid(alpha=.25);ax.axhline(0,color='black',lw=.5)
 axs[0,col].set_title(label+' (normalized by initial rate peak)');axs[0,col].legend(ncol=4,fontsize=8);axs[-1,col].set_xlabel('Seconds since initial rate peak')
for ax,label in zip(axs[:,0],['Signed rate / initial peak','Signed angle departure / initial rate (s)','Signed command / initial rate']):ax.set_ylabel(label)
fig.savefig(OUT/'normalized_impacts.png',dpi=145);plt.close(fig)
