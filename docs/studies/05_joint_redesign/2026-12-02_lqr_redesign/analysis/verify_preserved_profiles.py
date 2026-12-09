"""Compare all existing profiles against the snapshot before D50 was added."""
import hashlib,json,subprocess,tempfile
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
def main():
    trace=(ROOT/'tests/control_cleanup_trace.c').read_text()
    rows=[]
    with tempfile.TemporaryDirectory(prefix='feedback_preserve_') as td:
        tmp=Path(td)
        for profile in (0,1,2):
            test=tmp/'trace.c'
            test.write_text(trace.replace('c.lqr_wheel_scale=1.5f;',f'c.lqr_feedback_profile={profile};c.lqr_wheel_scale={1.75 if profile==1 else 1};'),encoding='utf8')
            data=[]
            for label,source in [('before',ROOT/'build/feedback_pair/app_balance_before.c'),('after',ROOT/'User/app_balance.c')]:
                exe=tmp/(label+'.exe');output=tmp/(label+'.bin')
                subprocess.run(['gcc','-O2','-std=c11','-I'+str(ROOT/'User'),str(test),str(source),str(ROOT/'User/app_observer.c'),str(ROOT/'User/pid.c'),'-lm','-o',str(exe)],check=True)
                subprocess.run([str(exe),str(output)],check=True);data.append(output.read_bytes())
            assert data[0]==data[1],profile
            rows.append(dict(profile=profile,ticks=80000,byte_identical=True,sha256=hashlib.sha256(data[1]).hexdigest()))
    result=dict(rows=rows,source_sha256=hashlib.sha256((ROOT/'User/app_balance.c').read_bytes()).hexdigest())
    (OUT/'preserved_profiles.json').write_text(json.dumps(result,indent=2),encoding='utf8');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
