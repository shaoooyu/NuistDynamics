"""Actual-C candidate screen, model-set comparison; no hardware operations."""
from pathlib import Path
import importlib.util, ctypes, subprocess, json, argparse, hashlib
import numpy as np

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('equilibrium_models',ROOT/'experiments/2026-11-29_equilibrium_v2/analysis/verify.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
SCENES={
 'hold048':[0,0,.48,.25,12,.15,40,0,0,0,0],
 'hold060':[0,0,.60,.25,12,.15,40,0,0,0,0],
 'fast_release':[0,0,.48,1,12,.08,40,0,0,0,0],
 'push080':[0,0,.8,.025,.225,.025,25,0,0,0,0],
 'push130':[0,0,1.3,.025,.225,.025,25,0,0,0,0],
 # Contact impulse on top of persistent load: assumed stress, not measured force.
 'contact048':[0,0,-.48,.25,12,.15,40,0,-.9,.025,.25],
 'contact_strong':[0,0,-.48,.25,12,.15,40,0,-1.5,.025,.30],
}
CANDIDATES={
 'baseline':(0,[2,.4,4.4e-6,1,1.5,.04],1.5),
 'predict080':(40,[2,.4,4.4e-6,1,1.5,.04],1.5),
 'predict160':(80,[2,.4,4.4e-6,1,1.5,.04],1.5),
 'predict320':(160,[2,.4,4.4e-6,1,1.5,.04],1.5),
}
for fc in [.25,.4,.6]:
    for w in [1.25,1.5,1.75,2]:
        if fc==.4 and w==1.5:continue
        CANDIDATES[f'f{fc}_w{w}']=(0,[2,fc,4.4e-6,1,1.5,.04],w)
for scale in [1.25,1.5,1.75,2]:
    CANDIDATES[f'response{scale}']=(-int(scale*100),[2,.4,4.4e-6,1,1.5,.04],1.5)

def build(horizon):
    code=(ROOT/'User/app_balance.c').read_text(encoding='utf8')
    if horizon<0:
        scale=-horizon/100
        constants={'MEMORY':1-scale*(1-.9624025050933873),'ANGLE':scale*4.814332377644679,
                   'RATE':scale*1.1485699847787554,'WHEEL':scale*.00014253052374603898}
        injected='\n'.join(f'#undef APP_LQR_{k}\n#define APP_LQR_{k} {value:.14g}f' for k,value in constants.items())
        code=code.replace('#include "config.h"','#include "config.h"\n'+injected,1)
    if horizon>0:
        injected=f'#define RESEARCH_HORIZON_TICKS {horizon}\n'+(OUT/'predictive_guard.c.inc').read_text()
        code=code.replace('static void equilibrium_advance(',injected+'\nstatic void equilibrium_advance(',1)
        assert code.count('eq_candidate+=guarded;')==1
        code=code.replace('eq_candidate+=guarded;','guarded=research_guard(input,wheel,filtered,e->beta_rad,bounded,guarded);\n        eq_candidate+=guarded;',1)
    source=OUT/f'kernel_{horizon}.c';source.write_text(code,encoding='utf8')
    harness=(ROOT/'tests/equilibrium_scenarios.c').read_text()
    needle='next[i]=b[i]*ue+e[i]*sc[2]*wave;'
    assert needle in harness
    harness=harness.replace(needle,'double impulse=fmax(0.,fmin(1.,fmin((t-start)/fmax(.002,sc[9]),(start+sc[10]-t)/fmax(.002,sc[9]))));\n            next[i]=b[i]*ue+e[i]*(sc[2]*wave+sc[8]*impulse);')
    hp=OUT/'scenario.c';hp.write_text(harness,encoding='utf8')
    dll=OUT/f'kernel_{horizon}.dll'
    subprocess.run(['gcc','-O2','-std=c11','-Wall','-Wextra','-Werror','-shared','-IUser',str(hp),str(source),'User/app_observer.c','User/pid.c','-lm','-o',str(dll)],cwd=ROOT,check=True)
    lib=ctypes.CDLL(str(dll));fn=lib.equilibrium_scenario;ptr=ctypes.POINTER(ctypes.c_double)
    fn.argtypes=[ptr]*7;fn.restype=None
    return lib,fn

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--full',nargs='*');args=ap.parse_args()
    selected=list(CANDIDATES) if args.full is None else args.full
    if args.full is None:
        ids=sorted(set([0,127,254]+[int(np.argmin(v.MODELS[:,i])) for i in range(5)]+[int(np.argmax(v.MODELS[:,i])) for i in range(5)]))
        models=np.vstack([v.NOM,v.MODELS[ids]])
    else:models=v.MODELS
    built={h:build(h) for h in sorted(set(CANDIDATES[k][0] for k in selected))}
    rows=[];traces={}
    for name in selected:
        h,cfg,w=CANDIDATES[name];fn=built[h][1];fn.research_scale=w
        for scene,sc in SCENES.items():
            for mi,m in enumerate(models):
                met,_=v.run(fn,m,cfg,sc);rows.append(dict(candidate=name,scene=scene,model=mi,**met))
            met,tr=v.run(fn,v.NOM,cfg,sc,True);traces[f'{name}_{scene}']=tr
        z=[r for r in rows if r['candidate']==name]
        print(name,'trips',sum(r['trip_s']>=0 for r in z),'peak_median',round(float(np.median([r['peak_rpm'] for r in z])),2),'clip_sum',round(sum(r['clip_s'] for r in z),3),flush=True)
    suffix='screen' if args.full is None else 'full'
    result=dict(candidates={k:CANDIDATES[k] for k in selected},scenes=SCENES,models=models.tolist(),rows=rows,
                production_source_sha256=hashlib.sha256((ROOT/'User/app_balance.c').read_bytes()).hexdigest(),
                disclaimer='Deterministic scenario members, not probabilities. Contact impulse is assumed, not measured.')
    (OUT/f'{suffix}.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    np.savez_compressed(OUT/f'{suffix}_traces.npz',**traces)

if __name__=='__main__':main()
