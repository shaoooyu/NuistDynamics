"""Replay the compiled production C observer against recorded IMU inputs.

This is a fixed-input replay, not a closed-loop vehicle simulation. Only use
event continuity / residuals to validate the estimator, not vehicle performance.
"""
import argparse
import ctypes as ct
import hashlib
import json
import re
from pathlib import Path
import subprocess
import sys

import numpy as np
from config_contract import ConfigMetadata

ROOT = Path(__file__).resolve().parents[1]
DEG = 180 / np.pi


def replay_algorithm():
    return re.search(r'#define APP_OBSERVER_ALGORITHM "([^"]+)"',
                     (ROOT/'User/config.h').read_text()).group(1)


class Tuning(ct.Structure):
    _fields_ = [(k, ct.c_float) for k in
                ('mode', 'cutoff', 'limit', 'slew', 'bias_ki', 'bias_limit', 'motion', 'quiet')]


class Debug(ct.Structure):
    _fields_ = [(k, ct.c_float) for k in
                ('estimate', 'predicted', 'bias', 'innovation', 'correction', 'alpha', 'quiet')]
    _fields_ += [('flags', ct.c_uint32)]


def compile_observer(out):
    dll = out / ('observer_replay.dll' if sys.platform == 'win32' else 'observer_replay.so')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-shared',
                    '-fPIC', '-I'+str(ROOT/'User'), str(ROOT/'User/app_observer.c'),
                    '-lm', '-o', str(dll)], check=True)
    lib = ct.CDLL(str(dll))
    lib.app_observer_configure.argtypes = [ct.POINTER(Tuning)]
    lib.app_observer_configure.restype = None
    lib.app_observer_update.argtypes = [ct.POINTER(Tuning), ct.c_float, ct.c_float,
                                       ct.c_uint32, ct.c_bool, ct.c_bool, ct.c_uint32]
    lib.app_observer_update.restype = ct.c_float
    return lib


def read(path):
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    cfg = ConfigMetadata()
    for s in lines:
        if s.startswith('#'): cfg.feed(s)
    if not cfg.complete() or not cfg.header:
        raise ValueError('Full configuration required: '+str(path))
    d = np.genfromtxt((s for s in lines if s and not s.startswith('#')), names=True, delimiter=',')
    return d, cfg


def clipping_gate(d, cfg):
    """Selected base controller plus final clip; shadows do not gate observer."""
    names = d.dtype.names
    if cfg.values.get('lqr.mode', 0) == 2:
        base = (d['lqr_flags'].astype(np.uint32) & 8) != 0
    elif cfg.values.get('dynamic.mode', 0) == 2:
        base = (d['dynamic_flags'].astype(np.uint32) & 16) != 0
    elif 'nominal_raw_nm' in names and 'nominal_limited_nm' in names:
        base = d['nominal_raw_nm'] != d['nominal_limited_nm']
    else:
        raise ValueError('Capture lacks active controller clipping evidence')
    return base | (abs(d['base_nm']+d['applied_nm']) > cfg.values['limit.torque_nm'])


def event_summary(events):
    if not events:
        return dict(update_residual_rmse_deg=None, update_residual_max_deg=None,
                    max_event_step_old_deg=None, max_event_step_new_deg=None)
    return dict(update_residual_rmse_deg=float(np.sqrt(np.mean([e['new_innovation_deg']**2 for e in events]))),
        update_residual_max_deg=float(max(abs(e['new_innovation_deg']) for e in events)),
        max_event_step_old_deg=float(max(abs(e['old_estimate_step_deg']) for e in events)),
        max_event_step_new_deg=float(max(abs(e['new_estimate_step_deg']) for e in events)))


def run(lib, d, cfg, gap_policy='previous', mode=2):
    if gap_policy not in ('previous', 'next'):
        raise ValueError('Unknown gap policy')
    def si(key):
        import struct
        return struct.unpack('<f', struct.pack('<I', cfg.bits['observer.'+key]))[0]
    tuning = Tuning(mode, *(si(k) for k in ('cutoff_hz','limit_deg','slew_deg_s','bias_ki',
                                          'bias_limit_deg_s','motion_gate_deg_s','quiet_ms')))
    debug = Debug.in_dll(lib, 'app_observer_debug')
    lib.app_observer_configure(ct.byref(tuning))
    result = np.full((len(d), 7), np.nan)
    active = False
    imputed = 0
    clipped = clipping_gate(d, cfg)
    for i in range(len(d)):
        # Recorded RESET tells us exactly when the observer was first executed.
        if d['mode'][i] != 2 or not int(d['observer_flags'][i]) & 1:
            if active: lib.app_observer_configure(ct.byref(tuning))
            active = False
            continue
        if not active or int(d['observer_flags'][i]) & 512:
            lib.app_observer_configure(ct.byref(tuning))
        elif i:
            ticks = int(d['tick'][i]-d['tick'][i-1])
            if ticks < 1 or ticks > 10: raise ValueError('Unsupported tick gap')
            for _ in range(ticks-1):
                # Lost capture samples are NOT lost MCU control ticks.
                # Preserve held raw and packet sequence; bracket gyro with
                # previous/next measured values and report sensitivity.
                q = d['rate_rad_s'][i-1 if gap_policy=='previous' else i]
                lib.app_observer_update(ct.byref(tuning), d['roll_rad'][i-1], q,
                    int(d['imu_seq'][i-1]),int(d['ident_phase'][i-1]) in (2,3,4),
                    bool(clipped[i-1]),2)
                imputed += 1
        ret = lib.app_observer_update(ct.byref(tuning),d['roll_rad'][i],d['rate_rad_s'][i],
            int(d['imu_seq'][i]),int(d['ident_phase'][i]) in (2,3,4),
            bool(active and i and clipped[i-1]),2)
        result[i] = [debug.estimate, debug.predicted, debug.correction,
                     debug.innovation, debug.bias, debug.flags, ret]
        active = True
    return result, imputed


def analyze(lib, path, out):
    d,cfg = read(path)
    if float(cfg.values['observer.bias_ki']) != 0:
        raise ValueError('Replay inputs currently validated only for bias_ki=0')
    r,imputed = run(lib,d,cfg)
    alternate,_ = run(lib,d,cfg,'next')
    shadow,_ = run(lib,d,cfg,mode=1)
    t = (d['ms']-d['ms'][0])/1000
    valid = (t>=10) & np.isfinite(r[:,0])
    step = valid[1:] & valid[:-1] & (np.diff(d['tick'])==1)
    reset = (np.nan_to_num(r[:,5]).astype(int)&512)!=0
    applied = np.isfinite(r[:,0]) & ~reset
    flags = np.nan_to_num(r[:,5]).astype(int)
    assert np.all(np.isfinite(r[valid,6])), 'ON confidence guard triggered'
    assert not np.any(flags[valid]&256), 'Hard guard rejected replay candidate'
    assert np.max(abs(r[applied,0]-r[applied,1]-r[applied,2]))<2e-8, 'Correction bypass'
    max_correction = float(cfg.values['observer.slew_deg_s'])*.002
    assert max(abs(r[applied,2]))*DEG <= max_correction+1e-6
    assert max(abs(shadow[valid,6]-d['roll_rad'][valid]))<1e-8, 'Shadow changed raw output'
    assert max(abs(shadow[valid,0]-r[valid,0]))<1e-8, 'SHADOW/ON estimator mismatch'
    prior=applied & ((flags&8192)!=0)
    assert np.all(r[applied & ((flags&8)!=0) & ~prior,2]==0), 'Unexpected held correction'
    assert np.all((flags[prior]&4)!=0) and np.all((flags[prior]&1024)==0)
    assert max(abs(r[prior,2]),default=0)*DEG<=.003*.002+1e-8, 'Held slew exceeded'
    events=[]
    for i in np.flatnonzero(step & (abs(np.diff(d['roll_rad']))*DEG>.05))+1:
        j=i-1
        while j>0 and d['roll_rad'][j-1]==d['roll_rad'][i-1] and d['mode'][j-1]==2: j-=1
        events.append(dict(t_s=float(t[i]),hold_s=float(t[i-1]-t[j]),
            raw_step_deg=float((d['roll_rad'][i]-d['roll_rad'][i-1])*DEG),
            old_estimate_step_deg=float((d['observer_estimate_rad'][i]-d['observer_estimate_rad'][i-1])*DEG),
            new_estimate_step_deg=float((r[i,0]-r[i-1,0])*DEG),
            new_innovation_deg=float(r[i,3]*DEG), correction_deg=float(r[i,2]*DEG)))
    info=dict(file=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        recorded_algorithm=cfg.header.get('observer'),replay_algorithm=replay_algorithm(),
        missing_ticks_imputed=imputed,events=events,
        max_gap_policy_difference_deg=float(max(abs(r[valid,0]-alternate[valid,0]))*DEG),
        correction_max_deg=float(max(abs(r[applied,2]))*DEG),
        max_final_projection_rad=float(max(abs(r[applied,0]-r[applied,1]-r[applied,2]))),
        candidate_raw_difference_max_deg=float(max(abs(r[valid,0]-d['roll_rad'][valid]))*DEG),
        confidence_rejections=int(np.count_nonzero(flags[valid]&256)),
        timeout_warning_samples=int(np.count_nonzero(flags[valid]&4096)),
        recorded_estimate_rmse_deg=float(np.sqrt(np.mean((r[valid,0]-d['observer_estimate_rad'][valid])**2)))*DEG,
        **event_summary(events))
    trace=np.column_stack([t,d['roll_rad'],d['rate_rad_s'],d['observer_estimate_rad'],r])
    np.savetxt(out/(path.stem+'_replay.csv'),trace,delimiter=',',fmt='%.10g',
        header='t_s,raw_rad,gyro_rad_s,recorded_estimate_rad,estimate_rad,predicted_rad,correction_rad,innovation_rad,bias_rad_s,flags,returned_rad',comments='')
    return info,(d,t,r)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('files',type=Path,nargs='+')
    p.add_argument('--out',type=Path,required=True)
    args=p.parse_args(); out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    lib=compile_observer(out)
    results=[]; traces=[]
    for path in args.files:
        info,trace=analyze(lib,path.resolve(),out);results.append(info);traces.append(trace)
    payload={'type':'fixed-recorded-input replay; NOT closed-loop simulation',
        'production_source_sha256':hashlib.sha256((ROOT/'User/app_observer.c').read_bytes()).hexdigest(),
        'gap_method':'fill lost capture ticks at 2 ms using previous raw/sequence/clip gate; compare previous/next gyro. Sensitivity is NOT an error bound: missing packet/angle transitions and clipping are unknown.',
        'runs':results}
    (out/'replay_metrics.json').write_text(json.dumps(payload,indent=2),encoding='utf-8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(len(results),1,figsize=(12,4*len(results)),squeeze=False,layout='constrained')
    for ax,info,(d,t,r) in zip(axes[:,0],results,traces):
        ax.plot(t,d['roll_rad']*DEG,label='raw',lw=.8)
        ax.plot(t,d['observer_estimate_rad']*DEG,label='recorded observer',lw=.8)
        ax.plot(t,r[:,0]*DEG,label=replay_algorithm()+' replay',lw=.8)
        ax.set_xlim(10,90); ax.set_ylim(-1.5,.45); ax.grid(alpha=.25);ax.legend()
        ax.set_title(Path(info['file']).stem);ax.set_ylabel('Angle (deg)');ax.set_xlabel('Recording time (s)')
    fig.savefig(out/'replay_angles.png',dpi=140);plt.close(fig)
    print(json.dumps(payload,indent=2))


if __name__=='__main__': main()
