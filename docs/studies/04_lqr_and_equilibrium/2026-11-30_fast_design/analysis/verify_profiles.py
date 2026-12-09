"""Compare actual runtime profiles to screened temporary kernels; extra actuator stress."""
import ctypes, hashlib, json, tempfile
from pathlib import Path
import numpy as np
import joint_screen as s

def main():
    old=json.loads((s.OUT/'full.json').read_text())
    by={(x['candidate'],x['scene'],x['model']):x for x in old['rows']}
    models=s.r.v2.MODELS
    plants=[s.r.v2.plant(m) for m in models]
    changed=models.copy();changed[:,0]+=12;changed[:,1]+=.635
    loaded=[s.r.v2.plant(m) for m in changed]
    harness=s.r.ROUND2_HARNESS_C.replace('    app_balance_configure(&c);',
        '    c.fast_mode=2;c.fast_profile=(float)cfg[8];\n    app_balance_configure(&c);')
    results=[];stress=[];noise={}
    sources=s.noise_inputs()
    with tempfile.TemporaryDirectory(prefix='fast_profiles_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness,encoding='utf8')
        for profile,name in enumerate(('current','g0.65_f2.0','g0.85_f2.0')):
            # No changes to the controller logic. Only the fixed-trajectory test
            # entry point sets which runtime profile is replayed.
            wrapper=s.REPLAY.replace('c.fast_mode=(float)mode;',f'c.fast_mode=(float)mode;c.fast_profile={profile};')
            lib,fn=s.r.build_variant(tmp,'p'+str(profile),lambda code:code+'\n'+wrapper)
            cfg=np.array([2,.4,4.4e-6,1,1.5,.04,1.5,1,profile],float)
            noise[str(profile)]=s.replay(lib,2,sources)
            errors=[];trip_mismatch=0
            extra={}
            for label in ('contact','hesitant_mass'):
                extra[label+'_empirical']=s.SCENES[label].copy()
                extra[label+'_empirical'][7]=.014
            for sn,scene in {**s.SCENES,**extra}.items():
                sc=np.array(scene,float)
                for mi in range(len(models)):
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(s.PTR) for v in (*plants[mi],*loaded[mi],cfg,sc,out)],None)
                    if not np.isfinite(out[[0,1,2,8]]).all():raise ValueError((profile,sn,mi,out))
                    if sn in s.SCENES:
                        prior=by[name,sn,mi]
                        errors.append(max(abs(out[i]-prior[key]) for i,key in [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(8,'trip_s')]))
                        trip_mismatch+=int((out[8]>=0)!=(prior['trip_s']>=0))
                    else:
                        stress.append(dict(profile=profile,scene=sn,model=mi,peak_rpm=out[0],peak_deg=out[1],trip_s=out[8]))
                print('profile',profile,sn,flush=True)
            results.append(dict(profile=profile,compared=len(errors),max_error=max(errors),trip_mismatches=trip_mismatch))
            assert max(errors)<1e-3 and trip_mismatch==0,results[-1]
            s.r._ctypes.FreeLibrary(lib._handle)
    (s.OUT/'production_profiles.json').write_text(json.dumps(s.clean(dict(parity=results,noise=noise,stress=stress,
        hashes={p:hashlib.sha256((s.ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']})),indent=2,allow_nan=False),encoding='utf8')
    print(results,flush=True)

if __name__=='__main__':main()
