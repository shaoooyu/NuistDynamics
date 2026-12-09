"""Read-only analysis of recorded rear feedback; never access hardware."""
import io,json,sys,csv
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from moving_capture import MOTION,LAYOUTS
base=next(HERE.parent.glob('*.run.json')).name.removesuffix('.run.json')
def read(suffix):return pd.read_csv(HERE.parent/(base+suffix),comment='#')
m=read('.motion.csv');d=read('.csv');p=read('.periodic.csv')
m['t_s']=(m.tick-1)*.002
on=(m['flags'].astype(int)&8)!=0
start=float(m.loc[on,'t_s'].iloc[0]);stop=float(m.loc[(m.t_s>m.loc[on,'t_s'].iloc[-1]),'t_s'].iloc[0])
m['since_start_s']=m.t_s-start
raw=[];dec=CaptureDecoder(io.BytesIO(),moving=True)
with (HERE.parent/(base+'.bin')).open('rb') as f:
 while data:=f.read(65536):
  for kind,payload in dec.feed(data):
   if kind==MOTION:raw.append(LAYOUTS[MOTION].unpack(payload))
rawmap={v[0]:v for v in raw}
assert all(abs(rawmap[int(r.tick)][3]-r.rear_actual_rpm)<.0001 for r in m.itertuples())
summary={'source':base,'start_capture_s':start,'stop_capture_s':stop,'powered_duration_s':stop-start,'raw_crc_motion_verified':len(m),'rear_current_recorded':False,'fault':2,'fault_name':'OVERCURRENT','segments':[]}
for label,sel in [('before',m.t_s<start),('powered',on),('after_stop_2s',m.t_s>=stop+2)]:
 x=m[sel];v=x.rear_actual_rpm
 summary[label]={'n':len(x),'min_rpm':float(v.min()),'max_rpm':float(v.max()),'mean_rpm':float(v.mean()),'median_rpm':float(v.median()),'over_100rpm':int((v.abs()>100).sum()),'max_feedback_age_ms':int(x.rear_age_ms.max())}
for lo,hi in [(0,1),(1,2),(2,5),(5,10),(10,15),(15,20)]:
 x=m[on&(m.since_start_s>=lo)&(m.since_start_s<hi)];v=x.rear_actual_rpm
 summary['segments'].append({'start_s':lo,'end_s':hi,'n':len(x),'min_rpm':float(v.min()),'max_rpm':float(v.max()),'mean_rpm':float(v.mean()),'median_rpm':float(v.median())})
summary['periodic']={'candidate_peak_nm':float(p.candidate_nm.abs().max()),'applied_peak_nm':float(p.applied_nm.abs().max()),'max_cycles':int(p.cycles.max()),'ready_samples':int(((p['flags'].astype(int)&8)!=0).sum())}
b=d[d['mode']==2]
summary['main_torque_residual_peak_nm']=float((b.torque_cmd_nm-b.base_nm-b.applied_nm).abs().max())
summary['decoder_end']=dec.end
(HERE/'rear_evidence.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
m[(m.t_s>=stop-2)&(m.t_s<=stop+2)].to_csv(HERE/'rear_fault_window.csv',index=False)
fig,axes=plt.subplots(3,1,figsize=(11,9),layout='constrained')
for ax,lo,hi,title in [(axes[0],-1,stop-start+1,'Rear motor-shaft feedback during 20 rpm command'),(axes[1],0,20,'Start and running feedback (before final spikes)'),(axes[2],stop-start-1,stop-start+.5,'Fault window: feedback spikes before overcurrent shutdown')]:
 x=m[(m.since_start_s>=lo)&(m.since_start_s<=hi)]
 ax.plot(x.since_start_s,x.rear_actual_rpm,'o-',ms=2,lw=.8,label='CAN speed feedback (20 Hz)')
 ax.axhline(20,color='orange',ls='--',label='Requested 20 rpm')
 if hi>=stop-start:ax.axvline(stop-start,color='red',ls=':',label='Output disabled; fault 2')
 ax.set(title=title,xlabel='Seconds since first enabled sample',ylabel='Motor rpm');ax.grid(alpha=.25);ax.legend(fontsize=8)
fig.savefig(HERE/'rear_feedback.png',dpi=160)
print(json.dumps(summary,indent=2))
