"""Joint equilibrium/fast/feed-back screening with production observer in loop.

Temporary research kernels only. Hypothesis counts are NOT probabilities.
"""
from pathlib import Path
import argparse, ctypes as ct, importlib.util, json, hashlib, sys, tempfile
import numpy as np
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'experiments/2026-12-01_filter_observer/analysis'))
sp=importlib.util.spec_from_file_location('prior_runtime',ROOT/'experiments/2026-12-01_filter_observer/analysis/verify_runtime.py')
vr=importlib.util.module_from_spec(sp);sp.loader.exec_module(vr)
j=vr.j;PTR=vr.PTR
BASE=dict(ref=.5,wheel=1.75,response=1,filter=8,fast_gain=.85,fast_hz=2,lead=0,lead_hz=4,angle=1,rate=1)
CANDIDATES={'J1':BASE.copy()}
for name,changes in {
    'J2':dict(filter=6,response=1.2), 'LP6':dict(filter=6),
    'R110':dict(response=1.1), 'W150':dict(wheel=1.5), 'W200':dict(wheel=2),
    'EQ04':dict(ref=.4), 'EQ06':dict(ref=.6),
    'FAST075':dict(fast_gain=.75), 'FAST095':dict(fast_gain=.95),
    'FAST24':dict(fast_hz=2.4),
    'LEAD05':dict(lead=.5), 'LEAD10':dict(lead=1), 'LEAD15':dict(lead=1.5),
    'LEAD05_EQ06':dict(lead=.5,ref=.6), 'LEAD05_R110':dict(lead=.5,response=1.1),
    'LEAD10_LP6':dict(lead=1,filter=6), 'LEAD10_G075':dict(lead=1,fast_gain=.75),
    'LEAD15_LP6':dict(lead=1.5,filter=6),
    'LEAD10_LP6_R110':dict(lead=1,filter=6,response=1.1),
    'RATE105_EQ06':dict(rate=1.05,ref=.6),
    'ANGLE095_RATE105':dict(angle=.95,rate=1.05),
    'JOINT_BASE':dict(ref=.6,response=1.1,wheel=1.9),
    'JOINT_LEAD05':dict(ref=.6,response=1.1,wheel=1.9,lead=.5),
    'JOINT_G095':dict(ref=.6,response=1.1,wheel=1.9,fast_gain=.95),
    'T1':dict(ref=.55,response=1.1,wheel=1.85),
    'T2':dict(ref=.55,response=1.1,wheel=1.85,lead=.5),
    'T1_W175':dict(ref=.55,response=1.1),
    'T1_EQ050':dict(response=1.1,wheel=1.85),
}.items(): CANDIDATES[name]={**BASE,**changes}
SENSORS={'ideal':[0,0,0,0], 'update10_delay10':[5,5,0,0],
         'held020_bias005':[1,10,np.deg2rad(.005),np.deg2rad(.02)]}


def config(spec,sensor):
    return np.array([2,spec['ref'],4.4e-6,1,1.5,.04,spec['wheel'],spec['response'],1,spec['filter'],
        *SENSORS[sensor],spec['fast_gain'],spec['fast_hz'],spec['lead'],spec['lead_hz'],spec['angle'],spec['rate']],float)


def patch(code):
    code=code.replace('app_lqr_coefficients_t app_balance_lqr_coefficients(',
        'static float research_gain=.85f,research_hz=2,research_lead=0,research_lead_hz=4;\n'
        'static float research_angle=1,research_rate=1,research_lp,research_alpha;\n'
        'void research_set(const double *p) {research_gain=p[14];research_hz=p[15];research_lead=p[16];research_lead_hz=p[17];research_angle=p[18];research_rate=p[19];}\n'
        'app_lqr_coefficients_t app_balance_lqr_coefficients(',1)
    code=code.replace('APP_LQR_J1_ANGLE:APP_LQR_ANGLE)*s,','APP_LQR_J1_ANGLE:APP_LQR_ANGLE)*s*research_angle,')
    code=code.replace('APP_LQR_J1_RATE:APP_LQR_RATE)*s,','APP_LQR_J1_RATE:APP_LQR_RATE)*s*research_rate,')
    a=code.index('app_fast_parameters_t app_balance_fast_parameters(');b=code.index('\nstatic void fast_reset',a)
    code=code[:a]+'''app_fast_parameters_t app_balance_fast_parameters(const app_balance_tuning_t *c) {
        (void)c;return (app_fast_parameters_t){research_gain,research_hz};
    }
'''+code[b:]
    code=code.replace('fast_initialized=false; fast_blend=fast_shadow_previous=0;',
        'fast_initialized=false; fast_blend=fast_shadow_previous=0;research_lp=0;research_alpha=-expm1f(-6.28318530718f*research_lead_hz*.002f);')
    code=code.replace('fast_initialized=true; f->flags|=APP_FAST_SEEDED;',
        'fast_initialized=true; f->flags|=APP_FAST_SEEDED;research_lp=in->roll_rad;')
    needle='APP_EQUILIBRIUM_JW_OVER_G*dw/dt;\n    bool held='
    assert needle in code
    code=code.replace(needle,'''APP_EQUILIBRIUM_JW_OVER_G*dw/dt;
    if(research_lead!=0) {
        research_lp+=research_alpha*(f->beta_rad-research_lp);
        f->beta_rad+=research_lead*(f->beta_rad-research_lp);
    }
    bool held=''',1)
    return code


def harness():
    h=vr.harness()
    h=h.replace('void round2_scenario(', 'extern void research_set(const double *);\nvoid round2_scenario(',1)
    h=h.replace('    app_balance_tuning_t c = *app_balance_defaults();','    research_set(cfg);\n    app_balance_tuning_t c = *app_balance_defaults();',1)
    return h


def summary(rows):
    by={(r['candidate'],r['sensor'],r['scene'],r['model']):r for r in rows}
    result={}
    for name in dict.fromkeys(r['candidate'] for r in rows):
        results={}
        for sensor in dict.fromkeys(r['sensor'] for r in rows):
            pairs=[(by['J1',r['sensor'],r['scene'],r['model']],r) for r in rows if r['candidate']==name and r['sensor']==sensor]
            stable=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
            item=dict(cases=len(pairs),failed=sum(b['trip_s']>=0 for a,b in pairs),
                new_failures=sum(a['trip_s']<0<=b['trip_s'] for a,b in pairs),rescued=sum(b['trip_s']<0<=a['trip_s'] for a,b in pairs))
            for key in ('peak_rpm','load_peak_rpm','release_peak_rpm','held_rms_rpm','recovery_s'):
                vals=[100*(b[key]/a[key]-1) for a,b in stable if a[key] is not None and b[key] is not None and a[key]>1e-6]
                item[key+'_change_pct']=np.percentile(vals,[0,50,90,100]).tolist() if vals else None
            item['stable_clip_total_s']=[sum(v['clip_s'] for v in ab) for ab in zip(*stable)] if stable else []
            item['unrecovered']=sum(b['recovery_s'] is None for a,b in pairs)
            results[sensor]=item
        result[name]=results
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--full',action='store_true');ap.add_argument('--candidates',nargs='+',choices=CANDIDATES);ap.add_argument('--stem');ap.add_argument('--source',type=Path);ap.add_argument('--extended-sensors',action='store_true')
    args=ap.parse_args();names=list(dict.fromkeys(['J1',*(args.candidates or CANDIDATES)]))
    if args.extended_sensors:
        SENSORS.update(update20_delay20=[10,10,0,0],bias_minus=[5,5,-np.deg2rad(.005),0],held020_bias_minus=[1,10,-np.deg2rad(.005),np.deg2rad(.02)])
    models,families=j.models();old=len(j.s.r.v2.MODELS)
    ids=list(range(len(models))) if args.full else j.s.representative_ids(models[:old],17)+[old+i for i in j.s.representative_ids(models[old:],12)]
    plants={i:j.s.r.v2.plant(models[i]) for i in ids}
    loaded=models.copy();loaded[:,0]+=12;loaded[:,1]+=.635
    loads={i:j.s.r.v2.plant(loaded[i]) for i in ids}
    rows=[];hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h','User/app_observer.c']}
    source_path=args.source or ROOT/'build/joint_transient/app_balance_before.c';source=source_path.read_text(encoding='utf8')
    with tempfile.TemporaryDirectory(prefix='transient_dec2_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness(),encoding='utf8')
        (tmp/'config.h').write_bytes((ROOT/'User/config.h').read_bytes())
        lib,fn=j.s.r.build_variant(tmp,'joint',lambda _:patch(source))
        try:
            for name in names:
                for sensor in SENSORS:
                    cfg=config(CANDIDATES[name],sensor)
                    for scene,sc in j.SCENES.items():
                        sc=np.array(sc,float)
                        for mi in ids:
                            out=np.zeros(16)
                            fn(*[v.ctypes.data_as(PTR) for v in (*plants[mi],*loads[mi],cfg,sc,out)],None)
                            rows.append(dict(candidate=name,sensor=sensor,scene=scene,model=mi,family=families[mi],
                                **{key:float(out[i]) if np.isfinite(out[i]) else None for i,key in [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(4,'held_rms_rpm'),(5,'recovery_s'),(8,'trip_s'),(12,'load_peak_rpm'),(13,'release_peak_rpm')]}))
                print(name,json.dumps(summary(rows)[name]),flush=True)
        finally:j.s.r._ctypes.FreeLibrary(lib._handle)
    result=dict(candidates={n:CANDIDATES[n] for n in names},sensors=SENSORS,model_ids=ids,models=models[ids].tolist(),
        scenes=j.SCENES,rows=rows,summary=summary(rows),hashes=hashes,
        kernel_source=str(source_path),kernel_text_sha256=hashlib.sha256(source.encode()).hexdigest(),
        caveats=['Model/sensor combinations are hypotheses, not statistical samples or failure probabilities.',
        'Sensor timing/deadband/gyro bias cases are stress assumptions, not identified CH040 behavior.',
        'Loaded mass switch and command-equivalent actuator models retain prior limitations. No steering/moving validation.',
        'Fast lead H(z)=1+gain*(1-LP(z)); unity DC, bounded high-frequency boost. No raw differentiation.'])
    path=OUT/((args.stem or ('full' if args.full else 'pilot'))+'.json');path.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    print('WROTE',path,len(rows),flush=True)


if __name__=='__main__':main()
