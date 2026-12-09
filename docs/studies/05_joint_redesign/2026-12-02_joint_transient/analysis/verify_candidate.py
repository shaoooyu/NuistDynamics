"""Verify deployed profile matches research candidate, and legacy trace parity."""
from pathlib import Path
import ctypes as ct, hashlib, json, subprocess, tempfile
import numpy as np
import screen_transient as s
ROOT=s.ROOT;OUT=s.OUT


def main():
    old=(ROOT/'build/joint_transient/app_balance_before.c').read_text(encoding='utf8')
    actual=(ROOT/'User/app_balance.c').read_text(encoding='utf8')
    results={}
    with tempfile.TemporaryDirectory(prefix='verify_transient_') as td:
        tmp=Path(td)
        # Same recorded controller input sequence, entire debug struct + torque.
        paths=[]
        for name,code in [('before',old),('after',actual)]:
            path=tmp/(name+'.c');path.write_text(code,encoding='utf8');exe=tmp/(name+'.exe');out=tmp/(name+'.bin')
            subprocess.run(['gcc','-O2','-std=c11','-I'+str(ROOT/'User'),str(ROOT/'tests/control_cleanup_trace.c'),str(path),str(ROOT/'User/app_observer.c'),str(ROOT/'User/pid.c'),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe),str(out)],check=True);paths.append(out)
        assert paths[0].read_bytes()==paths[1].read_bytes()
        results['legacy_trace']=dict(scenarios=8,ticks=80000,bytes=paths[0].stat().st_size,sha256=hashlib.sha256(paths[0].read_bytes()).hexdigest(),identical=True)
        # Research kernel and production kernel use different harness config.
        (tmp/'round2_harness.c').write_text(s.harness(),encoding='utf8')
        oldlib,oldfn=s.j.s.r.build_variant(tmp,'research',lambda _:s.patch(old)+'\nfloat probe_lead_alpha(void){return research_alpha;}\nfloat probe_fast_alpha(void){return fast_alpha;}')
        h=s.vr.harness().replace('c.fast_profile=2;', 'c.fast_profile=cfg[16]>.1 ? 3:2;')
        (tmp/'round2_harness.c').write_text(h,encoding='utf8')
        newlib,newfn=s.j.s.r.build_variant(tmp,'production',lambda _:actual+'\nfloat probe_lead_alpha(void){return fast_lead_alpha;}\nfloat probe_fast_alpha(void){return fast_alpha;}')
        try:
            models,_=s.j.models();nold=len(s.j.s.r.v2.MODELS)
            ids=s.j.s.representative_ids(models[:nold],17)+[nold+i for i in s.j.s.representative_ids(models[nold:],12)]
            plants={i:s.j.s.r.v2.plant(models[i]) for i in ids}
            loaded=models.copy();loaded[:,0]+=12;loaded[:,1]+=.635
            loads={i:s.j.s.r.v2.plant(loaded[i]) for i in ids}
            maxima=np.zeros(16);cases=0
            for sensor in s.SENSORS:
                cfg=s.config(s.CANDIDATES['T2'],sensor)
                for scene,sc in s.j.SCENES.items():
                    sc=np.array(sc,float)
                    for i in ids:
                        outputs=[]
                        for fn in (oldfn,newfn):
                            out=np.zeros(16);fn(*[v.ctypes.data_as(s.PTR) for v in (*plants[i],*loads[i],cfg,sc,out)],None);outputs.append(out)
                        a,b=outputs;assert np.array_equal(np.isfinite(a),np.isfinite(b))
                        maxima=np.maximum(maxima,np.nan_to_num(abs(a-b)));cases+=1
            results['production_research_parity']=dict(cases=cases,max_metric_differences=maxima.tolist())
            for name,lib in [('research',oldlib),('production',newlib)]:
                for symbol in ('probe_lead_alpha','probe_fast_alpha'):
                    fn=getattr(lib,symbol);fn.restype=ct.c_float
                    results[name+'_'+symbol]=fn()
            # Constant-folded expm1f vs runtime libm differs by one float ULP.
            # Bound the observed closed-loop numerical sensitivity explicitly.
            alpha=results['research_probe_lead_alpha']
            assert abs(alpha-results['production_probe_lead_alpha'])<=float(np.spacing(np.float32(alpha)))
            assert maxima[0]<.05 and maxima[1]<.001
            assert np.all(maxima[[2,5,8,9,10,15]]==0),maxima
            results['numerical_note']='Lead alpha differs by one float ULP (constant-folded vs runtime expm1f). Require <0.05rpm/<0.001deg metric differences and identical clipping/recovery/trip/gate metrics on tested cases.'
            print(json.dumps(results,indent=2),flush=True)
        finally:
            for lib in (oldlib,newlib):s.j.s.r._ctypes.FreeLibrary(lib._handle)
    results['production_sha256']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']}
    (OUT/'verification.json').write_text(json.dumps(results,indent=2),encoding='utf8')
    print(json.dumps(results,indent=2))


if __name__=='__main__':main()
