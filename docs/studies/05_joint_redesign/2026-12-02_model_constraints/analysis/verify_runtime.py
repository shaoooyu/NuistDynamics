"""Production-C counterexamples and before/after governor verification."""
from pathlib import Path
import ctypes as ct
import hashlib
import importlib.util
import json
import subprocess
import sys
import tempfile
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.insert(0, str(ROOT/'tools'))
import replay_observer as replay
sys.path.insert(0, str(ROOT/'experiments/2026-12-01_filter_observer/analysis'))
spec = importlib.util.spec_from_file_location('previous_runtime', ROOT/'experiments/2026-12-01_filter_observer/analysis/verify_runtime.py')
vr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vr)


def observer_counterexample(tmp):
    rows = []
    source = (ROOT/'User/app_observer.c').read_text()
    for candidate in ('current', 'strong_prior_rejected'):
        prefix = '' if candidate == 'current' else '\n#undef APP_OBSERVER_HELD_CUTOFF_HZ\n#define APP_OBSERVER_HELD_CUTOFF_HZ .06f\n#undef APP_OBSERVER_HELD_SLEW_RAD_S\n#define APP_OBSERVER_HELD_SLEW_RAD_S .000174532925f\n'
        path = tmp/(candidate+'.c')
        path.write_text(source.replace('#include "config.h"', '#include "config.h"'+prefix), encoding='utf8')
        dll = tmp/(candidate+'.dll')
        subprocess.run(['gcc', '-O2', '-shared', '-I'+str(ROOT/'User'), str(path), '-lm', '-o', str(dll)], check=True)
        lib = ct.CDLL(str(dll))
        lib.app_observer_configure.argtypes = [ct.POINTER(replay.Tuning)]
        lib.app_observer_update.argtypes = [ct.POINTER(replay.Tuning),ct.c_float,ct.c_float,ct.c_uint32,ct.c_bool,ct.c_bool,ct.c_uint32]
        lib.app_observer_update.restype = ct.c_float
        for packet_ticks in (1, 5):
            t = replay.Tuning(2, .6, np.deg2rad(.5), np.deg2rad(.35), 0, np.deg2rad(.05), np.deg2rad(.3), 2000)
            lib.app_observer_configure(ct.byref(t))
            for tick in range(40001):
                value = lib.app_observer_update(ct.byref(t), 0, np.deg2rad(.003), tick//packet_ticks, False, False, 2)
                assert np.isfinite(value)
            estimate = float(np.rad2deg(value))
            rows.append(dict(candidate=candidate, packet_ms=packet_ticks*2, duration_s=80,
                input_q_deg_s=.003, estimate_deg=estimate,
                stationary_bias_case_error_deg=abs(estimate),
                true_drift_case_error_deg=abs(estimate-.24)))
        vr.j.s.r._ctypes.FreeLibrary(lib._handle)
    return rows


def guard_counts(tmp, source, name):
    # Instrument only temporary sources. Run the same adversarial tests.
    source='static unsigned long guard_calls;\n'+source
    target='app_lqr_coefficients_t app_balance_lqr_coefficients(const app_balance_tuning_t *c)\n{'
    assert target in source
    source=source.replace(target,target+'\n    ++guard_calls;')
    path=tmp/(name+'_balance.c');path.write_text(source, encoding='utf8')
    test=(ROOT/'tests/test_reference_guard.c').read_text().replace('#include "../User/app_balance.c"', '#include "'+path.as_posix()+'"')
    test=test.replace('unsigned constrained=0;', 'unsigned long total_calls=0, constrained_calls=0;unsigned constrained=0;')
    test=test.replace('float result=reference_guard(', 'guard_calls=0;float result=reference_guard(')
    test=test.replace('float old=previous(', 'unsigned long calls=guard_calls;total_calls+=calls;float old=previous(')
    test=test.replace('if(old!=step)++constrained;', 'if(old!=step){++constrained;constrained_calls+=calls;}')
    test=test.replace('    printf("reference guard:', '    printf("COUNTS %lu %lu %u\\n",total_calls,constrained_calls,constrained);\n    printf("reference guard:')
    path=tmp/(name+'_counts.c');path.write_text(test, encoding='utf8')
    exe=tmp/(name+'_counts.exe')
    subprocess.run(['gcc','-O2','-std=c11','-I'+str(ROOT/'User'),str(path),str(ROOT/'User/app_observer.c'),str(ROOT/'User/pid.c'),'-lm','-o',str(exe)],check=True)
    result=subprocess.check_output([str(exe)], text=True)
    a,b,c=map(int,result.splitlines()[0].split()[1:])
    return dict(total_coefficient_calls=a, constrained_coefficient_calls=b, constrained_cases=c,
                mean_coefficient_calls_constrained=b/c, test_output=result)


def main():
    before=(ROOT/'build/dec2_constraints/app_balance_before.c').read_text()
    after=(ROOT/'User/app_balance.c').read_text()
    result=dict(hashes={name: hashlib.sha256(s.encode()).hexdigest() for name,s in [('before_text',before),('after_text',after)]})
    with tempfile.TemporaryDirectory(prefix='dec2_verify_') as td:
        tmp=Path(td)
        result['observer_ambiguity']=observer_counterexample(tmp)
        result['mapping_counts']={name:guard_counts(tmp,src,name) for name,src in [('before',before),('after',after)]}
        (tmp/'round2_harness.c').write_text(vr.harness(), encoding='utf8')
        oldlib,oldfn=vr.j.s.r.build_variant(tmp,'old',lambda _:before)
        newlib,newfn=vr.j.s.r.build_variant(tmp,'new',lambda _:after)
        models,_=vr.j.models()
        plants=[vr.j.s.r.v2.plant(m) for m in models]
        loaded=models.copy();loaded[:,0]+=12;loaded[:,1]+=.635
        loads=[vr.j.s.r.v2.plant(m) for m in loaded]
        cfg=np.array([2,.5,4.4e-6,1,1.5,.04,1.75,1,1,8,0,0,0,0],float)
        maxerr=np.zeros(16);mismatches=[];cases=0;oldfails=0;newfails=0
        for scene,sc in vr.j.SCENES.items():
            sc=np.asarray(sc,float)
            for mi in range(len(models)):
                outputs=[]
                for fn in (oldfn,newfn):
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(vr.PTR) for v in (*plants[mi],*loads[mi],cfg,sc,out)],None)
                    outputs.append(out)
                a,b=outputs
                assert np.array_equal(np.isfinite(a), np.isfinite(b))
                maxerr=np.maximum(maxerr,np.nan_to_num(abs(a-b)))
                oldfails+=int(a[8]>=0);newfails+=int(b[8]>=0)
                if (a[8]>=0)!=(b[8]>=0):mismatches.append([scene,mi])
                cases+=1
            print('verified', scene, cases, flush=True)
        result['closed_loop_parity']=dict(cases=cases,models=len(models),before_failures=oldfails,after_failures=newfails,
            failure_set_changes=mismatches,max_absolute_metric_difference=maxerr.tolist(),
            caveat='Hypothetical model family, ideal angle input. Regression parity only; failures are not hardware risk probabilities.')
        for lib in (oldlib,newlib):vr.j.s.r._ctypes.FreeLibrary(lib._handle)
    (OUT/'runtime_checks.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print(json.dumps(result,indent=2))
    assert not mismatches
    assert maxerr[0]<.5 and maxerr[1]<.01 and maxerr[2]<.0041 and maxerr[8]<.0041


if __name__=='__main__': main()
