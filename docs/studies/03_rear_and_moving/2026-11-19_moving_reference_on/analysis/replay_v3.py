"""Compile real C modules, replay measured inputs with two rear resamplers.
Rear20Hz telemetry cannot reconstruct all feedback seen at500Hz. Compare hold
and linear reconstructions; this is not closed-loop performance prediction.
"""
from pathlib import Path
import ctypes as ct
import hashlib,json,subprocess
import numpy as np
import pandas as pd
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];DATA=HERE.parent
DLL=ROOT/'build/moving_reference_v3_replay.dll'
subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-shared','-IUser',
    'tests/replay_moving_reference.c','User/app_moving_bias.c','User/app_balance.c',
    'User/app_observer.c','User/pid.c','-lm','-o',str(DLL)],cwd=ROOT,check=True)
class Result(ct.Structure):
    _fields_=[(n,ct.c_float) for n in ('mean','reference','torque','window','turns')]+[(n,ct.c_uint32) for n in ('flags','resets','slow_flags')]
lib=ct.CDLL(str(DLL));lib.replay_reset.argtypes=[];lib.replay_reset.restype=None
lib.replay_step.argtypes=[ct.POINTER(ct.c_float),ct.POINTER(Result)];lib.replay_step.restype=None

def read(p):
    d=pd.read_csv(p,comment='#');d['t']=(d.tick-1)*.002;return d

def replay(path,method):
    d=read(path);m=read(path.with_suffix('.motion.csv'));b=read(path.with_suffix('.bias.csv'))
    t=np.arange(int(d.tick.iloc[-1]))*.002
    ix=np.clip(np.searchsorted(m.t,t,side='right')-1,0,len(m)-1)
    dx=np.clip(np.searchsorted(d.t,t,side='right')-1,0,len(d)-1)
    speed=np.interp(t,m.t,m.rear_actual_rpm) if method=='linear' else m.rear_actual_rpm.to_numpy()[ix]
    mf=m['flags'].to_numpy(int)[ix]
    valid=((mf&67)==67)&(t-m.t.to_numpy()[ix]<.11)&np.isfinite(speed)
    enabled=(mf&8)!=0
    cols=[(d['mode'].to_numpy()[dx]==2).astype(float),enabled.astype(float),enabled.astype(float),valid.astype(float),np.zeros(len(t)),
          speed,m.rear_target_rpm.fillna(0).to_numpy()[ix]]
    cols.extend([np.interp(t,d.t,d[k])*scale for k,scale in [('observer_estimate_rad',1),('rate_rad_s',1),('wheel_rpm',np.pi/30)]])
    inputs=np.array(cols,dtype=np.float32).T.copy()
    lib.replay_reset();result=Result();values=np.zeros((len(t),8))
    for i,row in enumerate(inputs):
        lib.replay_step(row.ctypes.data_as(ct.POINTER(ct.c_float)),ct.byref(result))
        values[i]=[result.mean,result.reference,result.torque,result.window,result.turns,result.flags,result.resets,result.slow_flags]
    flags=values[:,5].astype(np.uint32)
    assert np.isfinite(values[:,1:]).all()
    assert np.max(np.abs(values[:,1]))<=np.deg2rad(.20001)
    assert np.all(values[(flags&4)!=0,3]<=10.0001)
    active=(flags&8)!=0
    assert not np.any(active&((flags&(4194304|1048576|2097152|8388608))!=0))
    windows={'20':(79.65,99.794),'30':(99.8,112.934)} if '_2_' not in path.stem else {'20':(88.3,115.022),'30':(115.05,118.704)}
    summaries={}
    for name,(lo,hi) in windows.items():
        use=(t>=lo)&(t<hi);bb=b[(b.t>=lo)&(b.t<hi)];good=use&((flags&4)!=0)
        summaries[name]=dict(window=[lo,hi],valid_s=float(good.sum()*.002),updating_s=float((active&use).sum()*.002),
            valid_pct=float(good.sum()/use.sum()*100),update_pct=float((active&use).sum()/use.sum()*100),
            first_valid_s=float(t[np.flatnonzero(good)[0]]) if good.any() else None,
            v2_actual_update_snapshot_s=float(np.sum((bb['flags'].to_numpy(int)&8)!=0)*.1),
            resets_delta=int(values[use,6][-1]-values[use,6][0]),
            max_abs_reference_deg=float(np.max(np.abs(values[use,1]))*180/np.pi))
    # Retain compact10Hz replay evidence, separate from actual measured data.
    np.savez_compressed(HERE/f'{path.stem}_v3_replay_{method}.npz',t=t[::50],results=values[::50])
    return summaries

if __name__=='__main__':
    results={'description':'Measured-input real C replay, NOT a changed closed-loop vehicle simulation',
        'assumptions':['main gaps linearly interpolated (observed max14/16ms)',
            'rear hold vs linear reconstruction from20Hz; freshness inferred between snapshots up to110ms',
            'requested rear state approximated by observed output; target from telemetry',
            'rear fault field unavailable; replay covers pre-error moving intervals, faulted stop separately unit-tested'],
        'sources':{},'records':{}}
    for p in sorted(DATA.glob('*ON*.csv')):
        if '.' in p.stem:continue
        results['sources'][p.name]=hashlib.sha256(p.read_bytes()).hexdigest()
        results['records'][p.stem]={method:replay(p,method) for method in ('hold','linear')}
    for stem,variants in results['records'].items():
        for method,segments in variants.items():
            # Regression that v2 failed: each original20rpm test must now
            # establish history and actually pass the shared integral gate.
            assert segments['20']['updating_s']>8,(stem,method,segments)
    results['source_sha256']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in
        ('User/app_moving_bias.c','User/app_balance.c','tests/replay_moving_reference.c')}
    (HERE/'v3_replay_results.json').write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print(json.dumps(results['records'],indent=2))
