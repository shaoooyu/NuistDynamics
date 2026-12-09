"""Verify shipped optional profiles against screened temporary kernels, all models."""
import ctypes, hashlib, json, tempfile
from pathlib import Path
import numpy as np
import screen as s

def main():
    prior=json.loads((s.OUT/'full.json').read_text())
    lookup={(x['candidate'],x['scene'],x['model']):x for x in prior['rows']}
    models,_=s.models();plants=[s.s.r.v2.plant(m) for m in models]
    changed=models.copy();changed[:,0]+=12;changed[:,1]+=.635
    loaded=[s.s.r.v2.plant(m) for m in changed]
    harness=s.harness().replace('    c.fast_mode=2;c.fast_profile=2;',
        '    c.fast_mode=2;c.fast_profile=2;c.lqr_feedback_profile=(float)cfg[8];')
    results=[]
    with tempfile.TemporaryDirectory(prefix='joint_runtime_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness,encoding='utf8')
        lib,fn=s.s.r.build_variant(tmp,'production')
        for name,profile,response,wheel,fc in [('P2_current',0,1,1.5,.4),('joint_firm',1,1,1.75,.5),('runtime_response',0,1.2,1.5,.4)]:
            cfg=np.array([2,fc,4.4e-6,1,1.5,.04,wheel,response,profile],float)
            maxerr={k:0. for k in ('peak_rpm','peak_deg','clip_s','trip_s','release_peak_rpm')};mismatches=[]
            for scene,sc in s.SCENES.items():
                sc=np.asarray(sc,float)
                for mi in range(len(models)):
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(s.PTR) for v in (*plants[mi],*loaded[mi],cfg,sc,out)],None)
                    old=lookup[name,scene,mi]
                    if (out[8]>=0)!=(old['trip_s']>=0):mismatches.append([scene,mi])
                    for i,k in [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(8,'trip_s'),(13,'release_peak_rpm')]:
                        maxerr[k]=max(maxerr[k],abs(float(out[i])-old[k]))
            results.append(dict(candidate=name,cases=len(models)*len(s.SCENES),trip_mismatches=mismatches,max_absolute_difference=maxerr))
            print(results[-1],flush=True)
            # Nonlinear clips can amplify a float32 multiply rounding change.
            # Exact for the shipped J1 candidate and original profile. Runtime
            # response multiplication differs from pre-rounded research macros.
            results[-1]['exact']=all(v==0 for v in maxerr.values())
        s.s.r._ctypes.FreeLibrary(lib._handle)
    for item in results:
        assert not item['trip_mismatches']
        if item['candidate']!='runtime_response':assert item['exact']
        else:
            e=item['max_absolute_difference']
            assert e['peak_rpm']<.2 and e['peak_deg']<.005 and e['clip_s']<=.00201 and e['trip_s']==0
    (s.OUT/'runtime_verification.json').write_text(json.dumps(dict(results=results,hashes={p:hashlib.sha256((s.ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']}),indent=2),encoding='utf8')

if __name__=='__main__':main()
