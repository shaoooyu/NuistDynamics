"""Old profile identity and exact new profile parity against research C."""
import argparse,hashlib,json,subprocess,tempfile
import numpy as np
import design as d

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--profile',type=int,choices=[2,3],default=2);args=ap.parse_args()
    candidate_name={2:'R04_b50',3:'D116_b50'}[args.profile]
    data=json.loads((d.OUT/'synthesis.json').read_text());candidate=next(r for r in data['candidates'] if r['name']==candidate_name)
    before=d.SOURCE.read_text(encoding='utf8');after=(d.ROOT/'User/app_balance.c').read_text(encoding='utf8');result={}
    with tempfile.TemporaryDirectory(prefix='feedback_parity_') as td:
        tmp=d.Path(td);traces=[]
        for name,src in [('old',before),('new',after)]:
            path=tmp/(name+'.c');path.write_text(src,encoding='utf8');exe=tmp/(name+'.exe');trace=tmp/(name+'.bin')
            subprocess.run(['gcc','-O2','-std=c11','-I'+str(d.ROOT/'User'),str(d.ROOT/'tests/control_cleanup_trace.c'),str(path),str(d.ROOT/'User/app_observer.c'),str(d.ROOT/'User/pid.c'),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe),str(trace)],check=True);traces.append(trace.read_bytes())
        assert traces[0]==traces[1]
        result['old_profiles']=dict(ticks=80000,byte_identical=True,sha256=hashlib.sha256(traces[0]).hexdigest())
        (tmp/'round2_harness.c').write_text(d.harness(),encoding='utf8')
        lib1,fn1=d.j.s.r.build_variant(tmp,'research',lambda _:d.patch(before))
        h=d.vr.harness().replace('c.lqr_feedback_profile=(float)cfg[8];',f'c.lqr_feedback_profile={args.profile};')
        (tmp/'round2_harness.c').write_text(h,encoding='utf8')
        lib2,fn2=d.j.s.r.build_variant(tmp,'production',lambda _:after)
        try:
            models,_=d.j.models();nold=len(d.j.s.r.v2.MODELS)
            ids=sorted(set(d.j.s.representative_ids(models[:nold],17)+[nold+i for i in d.j.s.representative_ids(models[nold:],12)]+[223,303,305,306]))
            plants={i:d.j.s.r.v2.plant(models[i]) for i in ids};loaded=models.copy();loaded[:,0]+=12;loaded[:,1]+=.635
            loads={i:d.j.s.r.v2.plant(loaded[i]) for i in ids};maxerr=np.zeros(16);cases=0
            for sensor in d.SENSORS:
                cfg=d.config(candidate['gains'],sensor)
                for scene,sc in d.j.SCENES.items():
                    sc=np.array(sc,float)
                    for i in ids:
                        outs=[]
                        for fn in (fn1,fn2):
                            out=np.zeros(16);fn(*[v.ctypes.data_as(d.PTR) for v in (*plants[i],*loads[i],cfg,sc,out)],None);outs.append(out)
                        assert np.array_equal(np.isfinite(outs[0]),np.isfinite(outs[1]))
                        maxerr=np.maximum(maxerr,np.nan_to_num(abs(outs[0]-outs[1])));cases+=1
            result['new_profile']=dict(profile=args.profile,candidate=candidate_name,cases=cases,model_ids=ids,max_metric_differences=maxerr.tolist())
            assert np.all(maxerr==0),maxerr
        finally:
            for lib in (lib1,lib2):d.j.s.r._ctypes.FreeLibrary(lib._handle)
    result['hashes']={p:hashlib.sha256((d.ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']}
    target='implementation_verification.json' if args.profile==2 else 'd50_implementation_verification.json'
    (d.OUT/target).write_text(json.dumps(result,indent=2),encoding='utf8');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
