"""Actual-C reference screening; nominal torque units, no hardware operations.

Uses numpy only. ZOH exponential via converged scaling/Taylor/squaring avoids
depending on optional historical scipy installations. All results are scenarios,
not probabilities. The two nonlinear motor assumptions are sensitivity cases.
"""
from pathlib import Path
import argparse, ctypes, hashlib, json, math, subprocess
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
BASE=ROOT/'experiments/2026-11-27_lqr_trial/analysis'
read=lambda p:json.loads(p.read_text(encoding='utf8'))
FIT=read(BASE/'p22_joint_results.json')['model']
MODELS=np.array(read(BASE/'lqr_reserve_scan.json')['models'])
NOM=np.array(FIT['center'])
METRICS=['peak_rpm','peak_angle_deg','clip_s','held_abs_mean_rpm','held_slope_rpm_s',
         'recovery_s','final_angle_deg','final_rpm','trip_s','torque_guard_s','motion_s',
         'reference_peak_deg','tail_mean_angle_deg','tail_mean_abs_rpm','held_rms_rpm','reserved']

def exponential(m):
    scale=max(0,math.ceil(math.log2(max(1.,np.linalg.norm(m,np.inf)/.5))))
    m=m/2**scale;z=np.eye(len(m));term=z.copy()
    for k in range(1,100):
        term=term@m/k;z+=term
        if np.linalg.norm(term,np.inf)<1e-17:break
    else:raise RuntimeError('Matrix exponential did not converge')
    for _ in range(scale):z=z@z
    return z

def plant(m):
    g,j,jw,tq,tw=m[:5]
    a=np.zeros((5,5));b=np.zeros((5,2))
    a[0,1]=1;a[1,0]=g/j;a[1,3]=-1/j;a[2,4]=1/jw
    a[3,3]=-1/tq;a[4,4]=-1/tw;b[3,0]=1/tq;b[4,0]=1/tw;b[1,1]=1/j
    aug=np.zeros((7,7));aug[:5,:5]=a;aug[:5,5:]=b
    z=exponential(aug*.002)
    a=np.zeros((8,8));b=np.zeros((8,2));a[:5,:5]=z[:5,:5];b[:5]=z[:5,5:]
    p=math.tan(math.pi*8*.002);bf=p/(1+p);af=(1-p)/(1+p)
    a[5,:5]=bf*a[1,:5];a[5,1]+=bf;a[5,5]=af;b[5]=bf*b[1]
    a[7,2]=1;a[7,1]=-1
    return tuple(np.ascontiguousarray(v) for v in (a,b[:,0],b[:,1]))

def build(name='v2',scale=1):
    source=ROOT/'User/app_balance.c'
    if name=='v1':source=OUT/'app_balance_v1.c.snapshot'
    code=source.read_text(encoding='utf8')
    if scale>2:
        # Explicit research-only extension for a rejected candidate, never shipped.
        code=code.replace('c->lqr_wheel_scale>2','c->lqr_wheel_scale>5')
    generated=ROOT/'build'/f'eq_research_{name}_{scale}.c';generated.write_text(code,encoding='utf8')
    dll=ROOT/'build'/f'eq_research_{name}_{scale}.dll'
    subprocess.run(['gcc','-O2','-std=c11','-Wall','-Wextra','-Werror','-shared','-IUser',
                    'tests/equilibrium_scenarios.c',str(generated),'User/app_observer.c','User/pid.c','-lm','-o',str(dll)],cwd=ROOT,check=True)
    lib=ctypes.CDLL(str(dll));fn=lib.equilibrium_scenario
    ptr=ctypes.POINTER(ctypes.c_double);fn.argtypes=[ptr]*7;fn.restype=None
    fn.research_scale=scale
    return lib,fn

def run(fn,m,cfg,scene,trace=False):
    arrays=[*plant(m),np.array([*cfg,getattr(fn,'research_scale',1)],dtype=float),np.array(scene,dtype=float),np.zeros(16)]
    ptr=ctypes.POINTER(ctypes.c_double)
    tr=np.full((math.ceil(scene[6]*10),8),np.nan) if trace else None
    fn(*[a.ctypes.data_as(ptr) for a in arrays],tr.ctypes.data_as(ptr) if trace else None)
    return {k:(float(v) if np.isfinite(v) else None) for k,v in zip(METRICS,arrays[-1])},tr

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--full',action='store_true');args=ap.parse_args()
    libs={};fns={}
    for name,scale in [('v1',1),('v2',1),('v2',2),('v2',3),('v2',5)]:
        libs[name,scale],fns[name,scale]=build(name,scale)
    # Five structurally different model members for initial screening.
    members=np.array(FIT['members']);ratio=members[:,1]/members[:,0]
    representative=np.array([NOM,members[ratio.argmin()],members[ratio.argmax()],
                             MODELS[MODELS[:,0].argmin()],MODELS[MODELS[:,0].argmax()]])
    scenes={
        'gentle015':[0,0,.15,1,20,1,70,0],
        'hold060':[0,0,.60,.25,12,.15,65,0],
        'release060':[0,0,.60,2,12,.15,65,1],
        'reverse_bias':[-.2,400,-.60,.25,12,.15,65,1],
        'short_push':[0,0,1.3,.025,.225,.025,45,0],
    }
    candidates={
        'legacy':('v1',1,[0,.1,1.1e-6,.5,.08,.2]),
        'eq_v1':('v1',1,[2,.1,1.1e-6,.5,.08,.2]),
    }
    for fc in [.25,.4,.6]:
        for slew in [.5,1.5]:
            candidates[f'eq2_f{fc}_s{slew}']=('v2',1,[2,fc,4.4e-6,1.,slew,.04])
    for scale in [2,3,5]:
        candidates[f'wheel_x{scale}']=('v2',scale,[0,.4,4.4e-6,1.,1.5,.04])
        candidates[f'eq2_wheel_x{scale}']=('v2',scale,[2,.4,4.4e-6,1.,1.5,.04])
    rows=[]
    for name,(version,scale,cfg) in candidates.items():
        for sn,sc in scenes.items():
            for mi,m in enumerate(representative):
                metrics,_=run(fns[version,scale],m,cfg,sc)
                rows.append(dict(candidate=name,scene=sn,model=mi,**metrics))
        selected=[r for r in rows if r['candidate']==name]
        print(name,'trips',sum(r['trip_s']>=0 for r in selected),'recoveries',sum(r['recovery_s'] is not None for r in selected),flush=True)
    result=dict(candidates=candidates,scenes=scenes,models=representative.tolist(),screen=rows)
    if args.full:
        cfg=[2,.4,4.4e-6,1.,1.5,.04]
        full=[];traces={}
        for scale in [1,2,3]:
            for sn,sc in scenes.items():
                for mi,m in enumerate(MODELS):
                    met,_=run(fns['v2',scale],m,cfg,sc)
                    full.append(dict(scale=scale,scene=sn,model=mi,**met))
                met,tr=run(fns['v2',scale],NOM,cfg,sc,True);traces[f'{sn}_x{scale}']=tr
                print('full',scale,sn,'trip',sum(r['trip_s']>=0 for r in full if r['scene']==sn and r['scale']==scale),flush=True)
        result.update(full=full,full_models=MODELS.tolist())
        np.savez_compressed(OUT/'traces.npz',**traces)
    result['source_hashes']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in
        ['User/app_balance.c','User/config.h','tests/equilibrium_scenarios.c']}
    (OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
