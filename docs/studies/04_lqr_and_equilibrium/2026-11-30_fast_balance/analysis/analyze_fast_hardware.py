"""Analyze the three completed fast-balance hardware captures.

The old hold20 file is used only as a qualitative same-object reference. Event
windows are recorded explicitly because hand placement and initial states differ.
"""
from __future__ import annotations
import csv, json, math
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
NEW=ROOT/'experiments/2026-11-30_fast_balance'
OLD=ROOT/'experiments/2026-11-29_equilibrium_v2_hold20'

NEW_FILES={
 'shadow':NEW/'20261130_185956_507298_FAST_shadow_baseline_f126a4.csv',
 'on_baseline':NEW/'20261130_190219_661022_FAST_on_baseline_8fcac8.csv',
 'on_hold20':NEW/'20261130_190853_255873_FAST_on_hold20_11a6e0.csv',
}
OLD_FILE=OLD/'20261129_223055_120960_EQ2_W15_hold20_b352e3.csv'

def load(p:Path):
    lines=p.read_text(encoding='utf8',errors='replace').splitlines()
    h=next(i for i,l in enumerate(lines) if l.startswith('tick,'))
    cols=lines[h].split(','); rows=[]
    for line in lines[h+1:]:
        if not line or line.startswith('#'): continue
        z=line.split(',')
        if len(z)==len(cols) and z[0].lstrip('-').isdigit(): rows.append(dict(zip(cols,z)))
    return {c:np.asarray([float(x[c]) for x in rows],dtype=float) for c in cols}, len(rows)

def reltime(d): return (d['tick']-d['tick'][0])*.002

def window(d,a,b):
    t=reltime(d); return (t>=a)&(t<=b)

def rms(x): return float(np.sqrt(np.mean(np.square(x)))) if len(x) else None

def recovery(d,start,limit=20.0):
    t=reltime(d); ok=(np.abs(d['wheel_rpm'])<=100) & (np.abs(np.degrees(d['rate_rad_s']))<=.3) & (np.abs(np.degrees(d['roll_rad']-d['lqr_reference_rad']))<=.05)
    # Require five seconds of valid, approximately contiguous samples.
    ids=np.flatnonzero((t>=start)&(t<=start+limit))
    if not len(ids): return None
    run_start=None; prev=None
    for i in ids:
        if not ok[i]:
            run_start=None
        elif run_start is None or (prev is not None and t[i]-t[prev]>.05):
            run_start=i
        elif t[i]-t[run_start]>=5.0:
            return float(t[run_start]-start)
        prev=i
    return None

def metrics(d,a,b):
    m=window(d,a,b); err=np.degrees(d['roll_rad']-d['lqr_reference_rad'])[m]
    return {
      'window_s':[a,b], 'samples':int(m.sum()),
      'wheel_mean_rpm':float(np.mean(d['wheel_rpm'][m])),
      'wheel_std_rpm':float(np.std(d['wheel_rpm'][m])),
      'wheel_abs_p95_rpm':float(np.percentile(np.abs(d['wheel_rpm'][m]),95)),
      'wheel_abs_peak_rpm':float(np.max(np.abs(d['wheel_rpm'][m]))),
      'angle_error_rms_deg':rms(err), 'angle_error_abs_peak_deg':float(np.max(np.abs(err))),
      'torque_rms_nm':rms(d['torque_cmd_nm'][m]),
      'torque_abs_peak_nm':float(np.max(np.abs(d['torque_cmd_nm'][m]))),
      'lqr_clip_samples':int(np.sum((d['lqr_flags'][m].astype(np.int64)&8)!=0)),
    }

def parse_config(p):
    result={}
    for line in p.read_text(encoding='utf8',errors='replace').splitlines():
        if line.startswith('# cfg '):
            x=line.split()[2].split('=',1); result[x[0]]=float(x[1])
    return result

def fast_stats(p,a,b):
    f,_=load(p.with_suffix('.fast.csv')); m=window(f,a,b)
    return {'window_s':[a,b], 'samples':int(m.sum()),
            'candidate_abs_peak_nm':float(np.max(np.abs(f['candidate_nm'][m]))),
            'applied_abs_peak_nm':float(np.max(np.abs(f['applied_nm'][m]))),
            'applied_rms_nm':rms(f['applied_nm'][m]),
            'applied_nonzero_fraction':float(np.mean(np.abs(f['applied_nm'][m])>1e-8)),
            'blend_min':float(np.min(f['blend'][m])), 'blend_max':float(np.max(f['blend'][m])),
            'flags':sorted(int(x) for x in np.unique(f['flags'][m]))}

def event_report(label,p,d,windows,recovery_starts=None):
    recovery_starts = recovery_starts or {}
    out={}
    for name,(a,b) in windows.items():
        out[name]=metrics(d,a,b)
        if name.startswith('release'):
            start = recovery_starts.get(name, a)
            out[name]['recovery_start_s'] = float(start)
            out[name]['recovery_s']=recovery(d,start)
            out[name]['recovery_method']='All observed samples within thresholds for 5s; any violation resets; gaps >50ms reset; 20s observation.'
        out[name]['fast']=fast_stats(p,a,b) if p.with_suffix('.fast.csv').exists() else None
    return out

def main():
    result={'files':{},'new_vs_old':{},'caveats':[]}
    for label,p in NEW_FILES.items():
        d,n=load(p); t=reltime(d)
        result['files'][label]={
          'path':str(p), 'samples':n, 'duration_s':float(t[-1]),
          'config':parse_config(p), 'faults':sorted(int(x) for x in np.unique(d['faults'])),
          'overall':metrics(d,30,min(80,float(t[-1]))),
          'fast_30_80':fast_stats(p,30,min(80,float(t[-1]))),
        }
        if label=='on_hold20':
            result['files'][label]['events']=event_report(label,p,d,{
              'load_L':(58,70),'release_L':(78,90),'load_R':(118,130),'release_R':(138,152)},
              {'release_L':83.3,'release_R':143.6})
    old,_=load(OLD_FILE)
    result['old_hold20_reference']={'path':str(OLD_FILE), 'events':event_report('old',OLD_FILE,old,{
      'load_L':(50,60),'release_L':(70,80),'load_R':(110,121),'release_R':(131,141)},
      {'release_L':73.18,'release_R':134.16})}
    n=result['files']['on_hold20']['events']; o=result['old_hold20_reference']['events']
    comp={}
    for k in ('load_L','load_R'):
        comp[k]={}
        for metric in ('wheel_abs_peak_rpm','angle_error_abs_peak_deg','torque_abs_peak_nm'):
            comp[k][metric]={'fast_on':n[k][metric],'previous_eq_v2':o[k][metric],
                'relative_change_pct':100*(n[k][metric]/o[k][metric]-1)}
    result['new_vs_old']['load_peaks']=comp
    result['caveats']=[
      'Shadow and ON are separate runs with different initial wheel/trim states; shadow proves the fast branch is non-invasive, not a paired closed-loop counterfactual.',
      'The previous hold20 windows are hand-aligned to the visible loading/release events; contact force and object mass were not measured.',
      'Main streams contain transport loss and MCU drops; peaks are recorded-sample peaks and have no strict upper bound for missed samples.',
      'The hold20 run used fast=on, equilibrium.moving_mode=off, response=1 and no LQR output clipping; faults were zero.'
    ]
    (HERE/'hardware_metrics.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
    print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__': main()
