"""Paired production-C replay, not closed-loop prediction; includes STOP virtual replay."""
from pathlib import Path
import sys,ctypes as ct,subprocess,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[3];PARENT=OUT.parent
sys.path.insert(0,str(ROOT/'tools'))
from replay_observer import Tuning,Debug,run,read
from config_contract import ConfigMetadata
DEG=180/np.pi

def compile_lib(source,dll):
    subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-shared','-fPIC',
        '-I'+str(source.parent),'-I'+str(ROOT/'User'),str(source),'-lm','-o',str(dll)],check=True)
    lib=ct.CDLL(str(dll));lib.app_observer_configure.argtypes=[ct.POINTER(Tuning)]
    lib.app_observer_configure.restype=None
    lib.app_observer_update.argtypes=[ct.POINTER(Tuning),ct.c_float,ct.c_float,ct.c_uint32,ct.c_bool,ct.c_bool,ct.c_uint32]
    lib.app_observer_update.restype=ct.c_float
    return lib

def cached(name,pattern):
    p=next(PARENT.parent.glob(pattern));cfg=ConfigMetadata()
    with p.open(encoding='utf8') as h:
        for s in h:
            if s.startswith('tick,'):break
            cfg.feed(s.strip())
    z=np.load(PARENT/name);keys=[k for k in z.files if k not in ['t','valid','slow_applied_deg','slow_gate']]
    d=np.zeros(len(z['tick']),dtype=[(k,'f8') for k in keys])
    for k in keys:d[k]=z[k]
    return p,d,cfg

def main():
    old=compile_lib(OUT/'baseline_v3/app_observer.c',OUT/'baseline_v3/replay.dll')
    new=compile_lib(ROOT/'User/app_observer.c',OUT/'replay_v4.dll')
    inputs=[('fixed_STOP_virtual',*cached('stop_fixed_arrays.npz','*221038*.csv')),
            ('Ki110_seven_pushes',*cached('audited_arrays.npz','*210724*.csv')),
            ('long_balance_two_touches',*cached('gyro_fixed_arrays.npz','*214750*.csv'))]
    oldpath=ROOT/'experiments/2026-11-6_observer/20261106_225449_937149_observer_on_b68f8a.csv'
    d,cfg=read(oldpath);inputs.append(('historical_concentrated_updates',oldpath,d,cfg))
    records=[];traces=[]
    for label,p,d,cfg in inputs:
        print('REPLAY',label,flush=True)
        if label=='fixed_STOP_virtual':
            # Observer never ran in the STOP recording. Feed identical inputs
            # to both versions as a bench estimator, not as real ON evidence.
            d=d.copy();d['mode']=2;d['observer_flags']=1;d['observer_flags'][0]=513
        a,imputed=run(old,d,cfg);b,_=run(new,d,cfg);alt,_=run(new,d,cfg,'next');sh,_=run(new,d,cfg,mode=1)
        t=(d['ms']-d['ms'][0])*.001
        valid=np.isfinite(b[:,0]);flags=np.nan_to_num(b[:,5]).astype(int);reset=(flags&512)!=0
        use=valid&~reset;held=use&((flags&8192)!=0);changed=use&((flags&1024)!=0)
        assert np.all(np.isfinite(b[valid,6])) and not np.any(flags[use]&256)
        assert max(abs(b[use,0]-b[use,1]-b[use,2]))<2e-8
        assert max(abs(b[held,2]),default=0)*DEG<=.003*.002+1e-8
        assert np.all(b[use&((flags&8)!=0)&~held,2]==0)
        assert max(abs(sh[valid,6]-d['roll_rad'][valid]))<1e-8
        assert max(abs(sh[valid,0]-b[valid,0]))<1e-8
        assert np.all(b[held,4]==0) # No bias learned from a weak prior.
        comparisons={}
        for w,mask in [('after10',use&(t>=10)),('last60',use&(t>=t[-1]-60))]:
            comparisons[w]={}
            for version,y in [('v3',a),('v4',b)]:
                diff=(y[mask,0]-d['roll_rad'][mask])*DEG
                comparisons[w][version]=dict(rms_deg=float(np.sqrt(np.mean(diff**2))),
                    max_abs_deg=float(max(abs(diff))),last_deg=float(diff[-1]))
        # Exact short-hold window: evaluate discontinuities and residuals at
        # real angle changes >0.05 deg (not at virtual STOP fluctuations).
        hits=np.flatnonzero(changed[1:]&use[:-1]&(np.diff(d['tick'])==1)&(abs(np.diff(d['roll_rad']))*DEG>.05))+1
        events=[dict(t_s=float(t[i]),raw_step_deg=float((d['roll_rad'][i]-d['roll_rad'][i-1])*DEG),
            v3_step_deg=float((a[i,0]-a[i-1,0])*DEG),v4_step_deg=float((b[i,0]-b[i-1,0])*DEG),
            v3_innovation_deg=float(a[i,3]*DEG),v4_innovation_deg=float(b[i,3]*DEG)) for i in hits]
        rows=dict(label=label,file=str(p.relative_to(ROOT)),virtual_STOP=label=='fixed_STOP_virtual',
            source_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),recorded_algorithm=cfg.header['observer'],
            missing_ticks_imputed=imputed,comparison_to_raw= comparisons,
            held_prior_samples=int(held.sum()),held_prior_seconds=float(held.sum()*.002),
            max_held_correction_deg=float(max(abs(b[held,2]),default=0)*DEG),
            gap_sensitivity_max_deg=float(max(abs(alt[valid,0]-b[valid,0]))*DEG),
            max_new_old_estimate_difference_deg=float(max(abs(a[use,0]-b[use,0]))*DEG),
            events=events,hard_rejections=int(np.sum((flags[valid]&256)!=0)))
        records.append(rows);traces.append((label,t,d['roll_rad']*DEG,a[:,0]*DEG,b[:,0]*DEG))
        print(json.dumps(rows),flush=True)
    result=dict(type='Production-C fixed-input replay; not physical angle ground truth or closed-loop wheel-speed prediction',
        config='v4: 8 s grace, 0.02 Hz held prior, 0.003 deg/s held slew; existing runtime quiet/motion gates',
        gap_method='2 ms missing control ticks: previous raw/sequence, previous or next gyro. Saturation held from last received flags; gaps are not fresh observations.',
        source_hashes={s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in ['User/app_observer.c','User/app_observer.h','User/config.h','tools/debug_binary.py','tools/replay_observer.py']},records=records)
    (OUT/'verification.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(4,1,figsize=(13,12),layout='constrained')
    for ax,(label,t,raw,a,b) in zip(axes,traces):
        ax.plot(t[::5],(a-raw)[::5],label='v3 - raw',lw=.8)
        ax.plot(t[::5],(b-raw)[::5],label='v4 - raw',lw=.8)
        ax.set_xlim(10,float(t[-1]));ax.set_ylabel('Difference (deg)');ax.set_xlabel('Time (s)');ax.set_title(label);ax.legend();ax.grid(alpha=.2)
    fig.savefig(OUT/'replay_comparison.png',dpi=150);plt.close(fig)

if __name__=='__main__':main()
