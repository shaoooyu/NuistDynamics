"""Read-only observer timing audit. CSV gaps are excluded, never bridged.

Reports correction exposure, not a measured closed-loop bandwidth: the held
prior, clipping and motion gates make the observer nonlinear/time varying.
"""
from pathlib import Path
import hashlib,json,math,subprocess
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
DT=.002

def load(p):
    cfg={}
    wanted=['tick','ms','mode','imu_seq','roll_rad','rate_rad_s',
            'observer_estimate_rad','observer_predicted_rad','observer_bias_rad_s',
            'observer_innovation_rad','observer_correction_rad','observer_flags']
    with p.open(encoding='utf-8-sig') as f:
        for line in f:
            if line.startswith('# cfg '):
                k,v=line.split()[2].split('=');cfg[k]=float(v)
            if line.startswith('tick,'):
                cols=line.strip().split(',');break
        a=np.loadtxt(f,delimiter=',',usecols=[cols.index(k) for k in wanted],ndmin=2)
    return dict(zip(wanted,a.T)),cfg

def audit(p):
    d,c=load(p);fl=d['observer_flags'].astype(np.uint32)
    ok=(d['mode']==2)&((fl&1)!=0)
    contiguous=np.r_[False,np.diff(d['tick'])==1]&ok&np.r_[False,ok[:-1]]
    updated=(fl&1024)!=0;held=(fl&8192)!=0;motion=(fl&16)!=0
    alpha=-math.expm1(-2*math.pi*c['observer.cutoff_hz']*DT)
    ah=-math.expm1(-2*math.pi*min(c['observer.cutoff_hz'],.02)*DT)
    expected=np.zeros(len(fl));expected[updated]=alpha;expected[held]=ah
    lim=math.radians(c['observer.limit_deg'])
    slew=np.full(len(fl),math.radians(c['observer.slew_deg_s'])*DT)
    slew[held]=min(math.radians(c['observer.slew_deg_s']),.0000523598776)*DT
    pred_corr=np.clip(expected*np.clip(d['observer_innovation_rad'],-lim,lim),-slew,slew)
    check=ok&((fl&512)==0)
    err=d['observer_correction_rad']-pred_corr
    predictor=d['observer_predicted_rad'][1:]-(d['observer_estimate_rad'][:-1]+(d['rate_rad_s'][1:]-d['observer_bias_rad_s'][:-1])*DT)
    # New raw values must be inferred only on retained consecutive frames.
    raw_change=np.r_[False,np.diff(d['roll_rad'])!=0]
    rows={}
    for label,mask in [('all',ok),('motion',ok&motion),('quiet',ok&~motion)]:
        n=int(mask.sum());n=max(n,1)
        unclip=mask&((fl&(64|128))==0)
        rows[label]=dict(samples=int(mask.sum()),angle_updates_per_retained_second=float(updated[mask].sum()/(n*DT)),
            angle_update_fraction=float(updated[mask].mean()) if mask.any() else None,
            held_fraction=float(held[mask].mean()) if mask.any() else None,
            correction_clip_fraction=float(((fl[mask]&(64|128))!=0).mean()) if mask.any() else None,
            scheduled_equivalent_hz=float(-np.log1p(-expected[mask]).sum()/(2*np.pi*n*DT)),
            unclipped_local_contraction_hz=float(-np.log1p(-expected[unclip]).sum()/(2*np.pi*n*DT)))
    updates=d['ms'][updated&ok]*.001
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),config=c,
        missing_fraction=float(1-ok.sum()/(d['tick'][ok][-1]-d['tick'][ok][0]+1)),
        raw_change_vs_updated_mismatch=int(np.sum(contiguous&(raw_change!=updated))),
        correction_formula_max_error_rad=float(np.max(abs(err[check]))),
        predictor_max_error_rad=float(np.max(abs(predictor[contiguous[1:]]))),
        observed_angle_update_gap_s_percentiles=np.percentile(np.diff(updates),[0,50,90,99,100]).tolist(),
        strata=rows)

HARNESS=r'''
#include "app_observer.h"
#include <math.h>
#include <stdio.h>
int main(void) {
  for(unsigned period=1;period<=50;period=(period==1?5:period==5?10:50)) {
    app_observer_tuning_t t={.mode=2,.cutoff_hz=.6f,.correction_limit_rad=.01f,
      .slew_rad_s=1,.bias_ki=0,.bias_limit_rad_s=.001f,.motion_gate_rad_s=.01f,.quiet_ms=3000};
    app_observer_reset(); app_observer_update(&t,.001f,0,0,true,false,2);
    double initial=.001,final=initial;unsigned seq=0;
    float raw=.001f;
    for(unsigned k=1;k<=5000;++k) {
      if(k%period==0) {++seq;raw=(seq%2?1e-10f:-1e-10f);}
      final=app_observer_update(&t,raw,0,seq,true,false,2);
    }
    printf("%u %.9g %.9g\n",period, -log(fabs(final/initial))/(2*3.141592653589793*10),.6/period);
    /* Fast case reaches float/noise floor by 10s; audit early contraction below. */
    if(period==50) break;
  }
  return 0;
}
'''

def main():
    cv=json.loads((ROOT/'experiments/2026-12-01_control_cleanup/analysis/cross_validation.json').read_text())
    result={'records':[audit(Path(x['path'])) for x in cv['provenance']],
            'definition':'Per-retained-tick scheduled correction exposure; not physical observer bandwidth. Unclipped contraction excludes clipped correction derivatives; source packet timestamps do not identify internal Euler latency.',
            'hashes':{p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_observer.c','User/config.h','User/driver_imu.c']}}
    # Exact small-signal update exposure avoids finite precision floor in long
    # decay tests; test production alpha directly at every fresh correction.
    h=HARNESS.replace('double initial=.001,final=initial;unsigned seq=0;',
       'double initial=.001,final=initial,exposure=0;unsigned seq=0;')
    h=h.replace('final=app_observer_update(&t,raw,0,seq,true,false,2);',
       'final=app_observer_update(&t,raw,0,seq,true,false,2);exposure-=log1p(-app_observer_debug.alpha);')
    h=h.replace('-log(fabs(final/initial))/(2*3.141592653589793*10)',
       'exposure/(2*3.141592653589793*10)')
    build=ROOT/'build/filter_observer';build.mkdir(exist_ok=True)
    (build/'timing.c').write_text(h)
    subprocess.run(['gcc','-O2','-std=c11','-IUser',str(build/'timing.c'),'User/app_observer.c','-lm','-o',str(build/'timing.exe')],cwd=ROOT,check=True)
    text=subprocess.check_output([str(build/'timing.exe')],text=True)
    result['production_synthetic']=[dict(update_interval_ms=int(x[0])*2,measured_exposure_hz=float(x[1]),theory_hz=float(x[2])) for x in (ln.split() for ln in text.splitlines())]
    for row in result['production_synthetic']:assert abs(row['measured_exposure_hz']-row['theory_hz'])<1e-5
    (OUT/'observer_timing.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    for r in result['records']:print(Path(r['path']).name,r['strata'],r['correction_formula_max_error_rad'],r['predictor_max_error_rad'])
    print(text)
if __name__=='__main__':main()
