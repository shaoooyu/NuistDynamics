from pathlib import Path
import sys,json,io,hashlib
import numpy as np
OUT=Path('experiments/2026-11-27_lqr_trial/analysis');ROOT=Path('.').resolve()
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from debug_binary import CaptureDecoder
from config_contract import ConfigMetadata
from analyze_lqr import audit
from scipy.signal import find_peaks
summary=[]
# This audit owns only the original three trial records; later p21/p22 runs
# must not overwrite on_arrays.npz or enter the baseline/impact comparison.
sources = [
 '20261127_165044_106997_LQR172_shadow_baseline_caaf98.csv',
 '20261127_165339_936402_LQR172_on_baseline_ab4ab8.csv',
 '20261127_170214_962846_LQR172_on_impact_a8d7f6.csv',
]
for filename in sources:
 p=OUT.parent/filename
 lines=p.read_text(encoding='utf-8-sig').splitlines()
 h=next(i for i,s in enumerate(lines) if s.startswith('tick,'))
 a=np.loadtxt(io.StringIO('\n'.join(lines[h+1:])),delimiter=',',comments='#')
 d=dict(zip(lines[h].split(','),a.T));d['t']=(d['ms']-d['ms'][0])/1000
 cfg=ConfigMetadata()
 for line in lines[:h]:cfg.feed(line)
 mode=int(cfg.values['lqr.mode']);label='shadow' if mode==1 else 'impact' if 'impact' in p.stem else 'on'
 sink=io.BytesIO();decoder=CaptureDecoder(sink)
 with p.with_suffix('.bin').open('rb') as f:
  while b:=f.read(65536):decoder.feed(b)
 def select(ls):return [l for l in ls if l and (l[0].isdigit() or l.startswith(('tick,','# cfg ','# config ','# lqr ','# identify','# motor_config ','# tuning ','# rate_filter ','# dynamic ')))]
 assert select(lines)==select(sink.getvalue().decode().splitlines())
 assert cfg.values==decoder.config.values
 saved=json.loads(p.with_suffix('.config.json').read_text(encoding='utf-8'));scfg=ConfigMetadata()
 for l in saved['metadata']:scfg.feed(l)
 assert scfg.bits==cfg.bits
 d['valid']=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['lqr_flags'].astype(int)&1)!=0)
 np.savez_compressed(OUT/f'{label}_arrays.npz',**d)
 valid=d['valid'];t=d['t'];q=d['rate_filtered_rad_s']*180/np.pi
 peaks,_=find_peaks(np.where(valid&(t>30),abs(q),0),height=.5,distance=3500,prominence=.3)
 ar=audit(p)
 prev=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
 cont=valid&np.r_[False,np.diff(d['tick'])==1]
 item=dict(label=label,source=p.name,config=cfg.values,quality=decoder.quality(),audit=ar,
 hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ('.csv','.bin','.config.json')},
 duration_s=float(t[-1]),balance_start_s=float(t[valid][0]),balance_end_s=float(t[valid][-1]),fault_samples=int(sum(d['faults']!=0)),
 peaks=[dict(time=float(t[i]),q=float(q[i]),u=float(d['torque_cmd_nm'][i])) for i in peaks],
 previous_row_wheel_max_rad_s=float(max(abs(prev[cont]-d['lqr_wheel_rad_s'][cont]))),
 limits={k:float(max(abs(d[k][valid]))) for k in ('observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm','lqr_raw_nm')},
 slow_start_end_deg=[float(d['slow_applied_rad'][valid][j]*180/np.pi) for j in (0,-1)])
 summary.append(item)
 print(json.dumps({k:item[k] for k in ('label','duration_s','balance_start_s','balance_end_s','fault_samples','peaks','limits','previous_row_wheel_max_rad_s','audit','slow_start_end_deg')},indent=2),flush=True)
(OUT/'initial_audit.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
