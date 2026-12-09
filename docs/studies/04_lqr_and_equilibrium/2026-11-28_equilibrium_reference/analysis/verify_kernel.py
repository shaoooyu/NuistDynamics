"""Actual C kernel + exact-ZOH model: offline verification, not hardware results."""
from pathlib import Path
import ctypes,json,sys,subprocess,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'experiments/2026-11-27_lqr_trial/analysis/sustained_load'))
import study as s

def main():
    dll=ROOT/'build/equilibrium_replay.dll'
    sources=['tests/equilibrium_replay.c','User/app_balance.c','User/app_observer.c','User/pid.c']
    subprocess.run(['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror','-shared','-IUser',*sources,'-lm','-o',str(dll)],cwd=ROOT,check=True)
    lib=ctypes.CDLL(str(dll));lib.equilibrium_replay_config.argtypes=[ctypes.c_uint];lib.equilibrium_replay_config.restype=None
    lib.equilibrium_replay_step.argtypes=[ctypes.c_float]*3+[ctypes.POINTER(ctypes.c_float)];lib.equilibrium_replay_step.restype=None
    buf=(ctypes.c_float*5)();members=np.array(s.fit['members']);ratios=members[:,1]/members[:,0]
    models=[('center',s.nom),('recent_min_JG',members[np.argmin(ratios)]),('recent_max_JG',members[np.argmax(ratios)]),('broad_min_G',s.models[np.argmin(s.models[:,0])])]
    result=[];traces={}
    for name,m in models:
      A,B,E=s.plant(m)
      for load in [.15,.25]:
       for mode in [0,2]:
        lib.equilibrium_replay_config(mode);x=np.zeros(8);peak=0.;lastbad=32.;held=[];tr=[];clip_s=0;angle_peak=0
        for k in range(40000):
            t=k*.002;lib.equilibrium_replay_step(x[0],x[1],x[7],buf);u=float(buf[0]);assert np.isfinite(u)
            rpm=(x[2]-x[1])*30/np.pi;peak=max(peak,abs(rpm));angle_peak=max(angle_peak,abs(x[0])*s.DEG)
            assert abs(rpm)<3000 and abs(x[0])*s.DEG<15
            clip_s+=.002*(abs(u)>=1.6)
            if 26<=t<31:held.append(rpm)
            if t>=32 and (abs(rpm)>100 or abs(x[0])*s.DEG>.05 or abs(x[5])*s.DEG>.3):lastbad=t
            if name=='center' and k%50==0:tr.append([t,x[0]*s.DEG,rpm,u,buf[1]*s.DEG,buf[2]*s.DEG,buf[3]*s.DEG,buf[4]])
            x=A@x+B*u+E*load*s.wave(t);x[6]=u
        row=dict(model=name,load_nominal_nm=load,mode=mode,peak_rpm=peak,angle_peak_deg=angle_peak,clip_s=clip_s,held_mean_rpm=float(np.mean(held)),recovery_s=lastbad-32 if lastbad<=75 else None)
        result.append(row);print(row,flush=True)
        if name=='center':traces[f'load{load}_mode{mode}']=np.array(tr)
    np.savez_compressed(OUT/'kernel_traces.npz',**traces)
    report=dict(results=result,models={k:v.tolist() for k,v in models},source_hashes={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in sources+['User/config.h','User/app_balance.h']},
        assumptions='Real C balance kernel; ideal measured angle/rate from linear plant, no nonlinear IMU observer, no sensor noise or contact geometry change. 80s 1s load rise,20s hold,1s release. Same recovery criterion as prior study. Four deterministic models are NOT probability samples.')
    (OUT/'kernel_results.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf8')
    print('Actual C kernel closed-loop scenarios PASS',flush=True)

if __name__=='__main__':main()
