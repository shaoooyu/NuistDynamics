"""Production-C fast compensation screening. No hardware, no old outputs changed."""
from pathlib import Path
import ctypes, importlib.util, json, tempfile, subprocess, hashlib, math
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('r2',ROOT/'experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/round2_audit_and_experiments.py')
r2=importlib.util.module_from_spec(spec);spec.loader.exec_module(r2)

def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.generic):x=x.item()
    if isinstance(x,float) and not math.isfinite(x):return None
    return x

def main():
    harness=r2.ROUND2_HARNESS_C.replace('    app_balance_configure(&c);',
        '    c.fast_mode=(float)cfg[8]; c.equilibrium_moving_mode=0;\n    app_balance_configure(&c);')
    scenes={
        'hold048':[0,0,-.48,.25,12,.15,40,-1,0,0,0,0,0,0,0,0],
        'hold060':[0,0,.60,.25,12,.15,40,-1,0,0,0,0,0,0,0,0],
        'release060':[0,0,.60,2,12,.15,40,-1,0,0,0,0,0,0,0,0],
        'contact048':[0,0,-.48,.25,12,.15,40,-1,-.9,.025,.25,0,0,0,0,0],
        'hesitant048':[0,0,-.50,.30,12,.20,40,-1,-.45,.04,.20,0,0,-.75,.45,.30],
        'push130':[0,0,1.3,.025,.225,.025,25,-1,0,0,0,0,0,0,0,0],
        'offset_reverse':[-.2,400,-.60,.25,12,.15,40,-1,0,0,0,0,0,0,0,0],
    }
    for scene in ('contact048','hesitant048'):
        scenes[scene+'_dG12_dJ0635']=scenes[scene].copy();scenes[scene+'_dG12_dJ0635'][11]=1
    scenes['contact_delay8']=scenes['contact048'].copy();scenes['contact_delay8'][12]=4
    models=r2.v2.MODELS
    plants=[r2.v2.plant(m) for m in models]
    shifted=models.copy();shifted[:,0]+=12.;shifted[:,1]+=.635
    loaded=[r2.v2.plant(m) for m in shifted]
    rows=[];ptr=ctypes.POINTER(ctypes.c_double)
    with tempfile.TemporaryDirectory(prefix='fast_screen_') as tmp:
        tmp=Path(tmp);(tmp/'round2_harness.c').write_text(harness,encoding='utf8')
        lib,fn=r2.build_variant(tmp,'production')
        for sn,sv in scenes.items():
            for mode in (0,1,2):
                cfg=np.array([2,.4,4.4e-6,1,1.5,.04,1.5,1,mode],float)
                sc=np.array(sv,float)
                for mi,p in enumerate(plants):
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(ptr) for v in (*p,*loaded[mi],cfg,sc,out)],None)
                    rows.append(dict(scene=sn,mode=mode,model=mi,peak_rpm=out[0],peak_deg=out[1],clip_s=out[2],
                        hold_mean_abs_rpm=out[3],recovery_s=out[5] if np.isfinite(out[5]) else None,trip_s=out[8]))
                print(sn,mode,'fail',sum(r['trip_s']>=0 for r in rows if r['scene']==sn and r['mode']==mode),flush=True)
        r2._ctypes.FreeLibrary(lib._handle)
    summaries=[]
    for sn in scenes:
        a=[r for r in rows if r['scene']==sn and r['mode']==0]
        shadow=[r for r in rows if r['scene']==sn and r['mode']==1]
        b=[r for r in rows if r['scene']==sn and r['mode']==2]
        assert a and all(all(x[k]==y[k] for k in ('peak_rpm','peak_deg','clip_s','trip_s')) for x,y in zip(a,shadow))
        common=[(x,y) for x,y in zip(a,b) if x['trip_s']<0 and y['trip_s']<0]
        changes={k:float(np.median([100*(y[k]/x[k]-1) for x,y in common if x[k]>1e-8])) for k in ('peak_rpm','peak_deg')}
        summaries.append(dict(scene=sn,baseline_fail=sum(x['trip_s']>=0 for x in a),fast_fail=sum(x['trip_s']>=0 for x in b),
            newly_failed=[x['model'] for x,y in zip(a,b) if x['trip_s']<0<=y['trip_s']],paired_median_pct=changes,
            common_success=len(common),shadow_exact=True))
    result=dict(summaries=summaries,rows=rows,scenes=scenes,
        note='Deterministic equivalent model stress cases, not hardware probabilities or calibrated item masses.',
        hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']})
    (OUT/'screen.json').write_text(json.dumps(clean(result),indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(clean(summaries),indent=2))

if __name__=='__main__':main()
