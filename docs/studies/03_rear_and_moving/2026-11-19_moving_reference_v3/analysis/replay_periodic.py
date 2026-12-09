"""Feed measured V3 inputs to the real C periodic module. Not a plant simulation."""
from pathlib import Path
import ctypes as ct
import subprocess
import json
import sys
import numpy as np
import pandas as pd

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
DEG=180/np.pi

def main():
    dll=ROOT/'build/periodic_replay.dll'
    subprocess.run(['gcc','-shared','-std=c11','-O2','-Wall','-Wextra','-Werror','-IUser',
        'tests/replay_periodic.c','User/app_periodic.c','-lm','-o',str(dll)],cwd=ROOT,check=True)
    lib=ct.CDLL(str(dll));lib.periodic_step.argtypes=[ct.c_uint]+[ct.c_float]*6+[ct.c_uint,ct.POINTER(ct.c_float)]
    lib.periodic_step.restype=None;lib.periodic_reset.restype=None
    path=next(p for p in HERE.parent.glob('*V3_20_30_20*.csv') if '.' not in p.stem)
    d=pd.read_csv(path,comment='#');m=pd.read_csv(path.with_suffix('.motion.csv'))
    t=(np.arange(int(d.tick.iloc[-1])))*.002
    mt=(m.tick.to_numpy()-1)*.002;dt=(d.tick.to_numpy()-1)*.002
    idx=np.maximum(0,np.searchsorted(mt,t,side='right')-1)
    mainidx=np.maximum(0,np.searchsorted(dt,t,side='right')-1)
    mode=d['mode'].to_numpy()[mainidx]
    values=[np.interp(t,dt,d[k]) for k in ['observer_estimate_rad','rate_rad_s','rate_filtered_rad_s','torque_cmd_nm','dynamic_roll_ref_rad','wheel_rpm']]
    angle,raw,filtered,base,ref,wheel=values
    target=m.rear_target_rpm.to_numpy()[idx]
    flags=m['flags'].to_numpy(int)[idx]
    eligible=((flags&75)==75)&(t-mt[idx]<.1)&(mode==2)&(np.abs(angle-ref)<.01308996939)&(np.abs(wheel)<1200)
    result={};saved={}
    for reconstruction in ['hold','linear']:
        rpm=m.rear_actual_rpm.to_numpy()[idx] if reconstruction=='hold' else np.interp(t,mt,m.rear_actual_rpm)
        mode_arrays={}
        for control_mode in [1,2]:
            lib.periodic_reset();out=(ct.c_float*8)();arr=np.zeros((len(t),8))
            for i in range(len(t)):
                lib.periodic_step(control_mode,float(rpm[i]),float(target[i]),float(angle[i]),float(raw[i]),float(filtered[i]),float(base[i]),int(eligible[i]),out)
                arr[i]=out
            mode_arrays[control_mode]=arr
        shadow,on=mode_arrays[1],mode_arrays[2]
        assert np.all(shadow[:,4]==0)
        assert np.array_equal(shadow[:,3],on[:,3])
        assert np.all(np.isfinite(on))
        assert np.all(np.abs(on[:,4])<=.030001)
        assert np.all(on[:,4]*raw>=-1e-10)
        assert np.all(on[:,4]*filtered>=-1e-10)
        assert np.all(np.abs(base+on[:,4])<=1.600001)
        f=on[:,6].astype(int);stats={}
        # Bound command stages by the available20Hz target snapshots; do not
        # mislabel the last16ms of the held20rpm target as30rpm admission.
        for name,lo,hi in [('20',63.7,96.95),('30',96.95,107.85),('post_stop',107.9,192.4)]:
            mask=(t>=lo)&(t<hi);valid=mask&((f&4)!=0);ready=mask&((f&8)!=0)
            stats[name]=dict(ready_seconds=float(ready.sum()*.002),valid_seconds=float(valid.sum()*.002),
                nonzero_seconds=float(np.sum(mask&(np.abs(on[:,4])>1e-6))*.002),
                peak_added_mNm=float(np.max(np.abs(on[mask,4]))*1000),
                rms_added_mNm=float(np.sqrt(np.mean(on[mask,4]**2)))*1000,
                first_ready_s=float(t[np.flatnonzero(ready)[0]]) if ready.any() else None,
                rate_prediction_rmse_deg_s=float(np.sqrt(np.mean((on[valid,1]-filtered[valid])**2))*DEG) if valid.any() else None)
        assert stats['20']['ready_seconds']>5
        assert stats['post_stop']['nonzero_seconds']==0
        result[reconstruction]=stats;saved[reconstruction]=on
    (HERE/'periodic_replay_results.json').write_text(json.dumps(dict(
        source=path.name,interpretation='Measured-input replay only; no changed physical trajectory prediction',
        checks='Shadow identity, finite states, torque/headroom bounds, raw+filtered damping projection, stop zero',
        results=result),indent=2),encoding='utf-8')
    np.savez_compressed(HERE/'periodic_replay_arrays.npz',t=t,raw=raw,filtered=filtered,**saved)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
