"""Research-only joint screening of production C, with inherited assumptions audited.

No hardware access. Macros are varied only in temporary kernel copies. Results
are deterministic sensitivity scenarios, never failure probabilities.
"""
from pathlib import Path
import argparse, ctypes, hashlib, importlib.util, json, tempfile
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,ROOT/path)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
s=module('fast_screen','experiments/2026-11-30_fast_design/analysis/joint_screen.py')
PTR=ctypes.POINTER(ctypes.c_double)
BASE=dict(angle=1.,rate=1.,wheel=1.5,response=1.,fast_gain=.85,fast_hz=2.,ref_hz=.4,
          residual_ki=4.4e-6,leak=.1,model='old')
CANDIDATES={'P2_current':BASE.copy()}
for key,values in dict(angle=(.9,1.1,1.2),rate=(.85,1.15,1.3),wheel=(1.,1.25,1.75,2.),
                       response=(.8,1.2),ref_hz=(.3,.5,.6),fast_gain=(.65,.95),fast_hz=(1.6,2.4),
                       residual_ki=(0.,),leak=(0.,),model=('new',)).items():
    for value in values:CANDIDATES[f'{key}_{value}']={**BASE,key:value}
for name,changes in {
    'joint_soft':dict(angle=.9,rate=1.15,wheel=1.25,ref_hz=.5),
    'joint_firm':dict(angle=1.1,rate=1.15,wheel=1.75,ref_hz=.5),
    'joint_fast':dict(rate=1.15,response=1.2,ref_hz=.5,fast_gain=.95),
    'joint_low_noise':dict(rate=.85,wheel=1.25,fast_gain=.65,ref_hz=.5),
    'runtime_joint':dict(response=1.2,wheel=1.75,ref_hz=.5),
    'runtime_response':dict(response=1.2),
}.items():CANDIDATES[name]={**BASE,**changes}

SCENES={k:v.copy() for k,v in s.SCENES.items() if k in
        ('hold060','hold60s','slow_load_release','contact','hesitant','push','contact_mass','hesitant_mass','contact_delay8')}
SCENES['contact_motor']=SCENES['contact'].copy();SCENES['contact_motor'][7]=.078

NOISE=r'''
double synthetic_rate_gain(double hz) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.slow.mode=2;
    c.equilibrium.mode=2;c.fast_mode=2;c.fast_profile=2;
    c.lqr_wheel_scale=RESEARCH_WHEEL;
    app_balance_configure(&c);
    double re=0,im=0;
    for(unsigned k=0;k<20000;++k) {
        double ph=6.283185307179586*hz*k*.002;
        slow_correction=0;eq_candidate=0;
        app_balance_input_t in={.roll_rate_rad_s=(float)(.00001*cos(ph))};
        double u=app_balance_update(&in,2);
        if(k>=10000) {re+=u*cos(ph)/5000;im-=u*sin(ph)/5000;}
    }
    return hypot(re,im)/.00001;
}
'''

def patch(spec):
    # Keep runtime response=1; change discrete memory and all increments
    # together in the temporary macros. Thus fast and guard remain consistent.
    r=spec['response'];mem=1-r*(1-.9624025050933873)
    macros=dict(APP_LQR_MEMORY=mem,APP_LQR_ANGLE=4.814332377644679*r*spec['angle'],
                APP_LQR_RATE=1.1485699847787554*r*spec['rate'],APP_LQR_WHEEL=.00014253052374603898*r,
                APP_EQUILIBRIUM_RESIDUAL_LEAK_PER_S=spec['leak'])
    if spec['model']=='new':
        macros.update(APP_EQUILIBRIUM_J_OVER_G=318.58124996458054/7569.743271421051,
                      APP_EQUILIBRIUM_JW_OVER_G=1/7569.743271421051,APP_FAST_G_NOM=64.99279779274636)
    g=macros.get('APP_FAST_G_NOM',59.9354934)
    assert macros['APP_LQR_ANGLE']>(1-mem)*spec['fast_gain']*g
    def apply(code):
        code=code.replace('#include "config.h"','#include "config.h"\n'+''.join(
            f'#undef {k}\n#define {k} {float(v):.15e}f\n' for k,v in macros.items())+
            f'#define RESEARCH_WHEEL {spec["wheel"]:.8f}f\n',1)
        a=code.index('app_fast_parameters_t app_balance_fast_parameters(');b=code.index('\nstatic void fast_reset',a)
        code=code[:a]+f'''app_fast_parameters_t app_balance_fast_parameters(const app_balance_tuning_t *c) {{
            (void)c;return (app_fast_parameters_t){{{spec['fast_gain']:.8f}f,{spec['fast_hz']:.8f}f}};
        }}
'''+code[b:]
        return code+'\n'+NOISE
    return apply

def models():
    old=s.r.v2.MODELS
    cv=json.loads((ROOT/'experiments/2026-12-01_control_cleanup/analysis/cross_validation.json').read_text())
    # Keep paired G/J estimates, not unrelated corners of separate ranges.
    ratios=sorted(set((r['train_g_over_jw'],r['train_j_over_jw']) for r in cv['sensitivity_runs']))
    new=[]
    for g,j in ratios:
        for delay in (.004,.014):
            jw=.0085858655257334
            new.append([g*jw,j*jw,jw,delay,delay])
    # Include individual fit extremes, which common-coefficient fits smooth out.
    events=cv['sensitivity_runs']
    extremes=[]
    for field in ('individual_g_over_jw','individual_j_over_jw'):
        extremes.extend([min(events,key=lambda r:r[field]),max(events,key=lambda r:r[field])])
    for row in extremes:
        jw=.0085858655257334
        new.append([row['individual_g_over_jw']*jw,row['individual_j_over_jw']*jw,jw,.014,.014])
    all_models=np.vstack([old[:,:5],np.asarray(new)])
    families=['legacy_command_equivalent']*len(old)+['release_ratio_common_actuator']*len(new)
    return all_models,families

def harness():
    h=s.r.ROUND2_HARNESS_C
    h=h.replace('    app_balance_configure(&c);','    c.fast_mode=2;c.fast_profile=2;\n    app_balance_configure(&c);')
    h=h.replace('double lastbad = end, held = 0.0;','double lastbad = end, held = 0.0, held_square=0;')
    h=h.replace('held += rpm; ++held_n;','held += rpm; held_square+=rpm*rpm; ++held_n;')
    h=h.replace('        out[0] = fmax(out[0], fabs(rpm));','''        out[0] = fmax(out[0], fabs(rpm));
        if(t>=start && t<fall_start) out[12]=fmax(out[12],fabs(rpm));
        if(t>=fall_start) out[13]=fmax(out[13],fabs(rpm));''')
    h=h.replace('    out[3] = held_n ?', '    out[4]=held_n ? sqrt(held_square/held_n):NAN;\n    out[3] = held_n ?')
    return h

def summarize(rows):
    lookup={(r['candidate'],r['scene'],r['model']):r for r in rows}
    summary={}
    for name in dict.fromkeys(r['candidate'] for r in rows):
        pairs=[(lookup['P2_current',r['scene'],r['model']],r) for r in rows if r['candidate']==name]
        good=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
        item=dict(failed=sum(b['trip_s']>=0 for a,b in pairs),
            new_failures=sum(a['trip_s']<0<=b['trip_s'] for a,b in pairs),
            rescued=sum(b['trip_s']<0<=a['trip_s'] for a,b in pairs),total=len(pairs))
        for metric in ('peak_rpm','peak_deg','load_peak_rpm','release_peak_rpm','held_rms_rpm','recovery_s'):
            values=[100*(b[metric]/a[metric]-1) for a,b in good if a[metric] is not None and b[metric] is not None and a[metric]>1e-6]
            item[metric+'_change_pct']=list(map(float,np.percentile(values,[0,50,90,100]))) if values else None
        item['clip_total_s']=sum(b['clip_s'] for a,b in pairs)
        item['unrecovered']=sum(b['recovery_s'] is None for a,b in pairs)
        summary[name]=item
    return summary

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--full',action='store_true');ap.add_argument('--candidates',nargs='+',choices=CANDIDATES);args=ap.parse_args()
    names=list(dict.fromkeys(['P2_current',*(args.candidates or CANDIDATES)]))
    mm,families=models();old_count=len(s.r.v2.MODELS)
    ids=list(range(len(mm))) if args.full else s.representative_ids(mm[:old_count],17)+[old_count+i for i in s.representative_ids(mm[old_count:],12)]
    plants={i:s.r.v2.plant(mm[i]) for i in ids}
    changed=mm.copy();changed[:,0]+=12;changed[:,1]+=.635
    loaded={i:s.r.v2.plant(changed[i]) for i in ids}
    rows=[];noise={}
    source_snapshot=(ROOT/'User/app_balance.c').read_text(encoding='utf8')
    source_hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']}
    with tempfile.TemporaryDirectory(prefix='joint_dec1_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness(),encoding='utf8')
        for ix,name in enumerate(names):
            spec=CANDIDATES[name]
            lib,fn=s.r.build_variant(tmp,'c'+str(ix),lambda _:patch(spec)(source_snapshot))
            ng=lib.synthetic_rate_gain;ng.argtypes=[ctypes.c_double];ng.restype=ctypes.c_double
            noise[name]={str(f):ng(f) for f in (1.,8.,20.,40.,80.)}
            cfg=np.array([2,spec['ref_hz'],spec['residual_ki'],1,1.5,.04,spec['wheel'],1],float)
            for sn,scene in SCENES.items():
                sc=np.array(scene,float)
                for mi in ids:
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(PTR) for v in (*plants[mi],*loaded[mi],cfg,sc,out)],None)
                    assert np.isfinite(out[[0,1,2,8]]).all(),(name,sn,mi,out)
                    rows.append(dict(candidate=name,scene=sn,model=mi,family=families[mi],
                        **{key:float(out[i]) if np.isfinite(out[i]) else None for i,key in
                        [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(3,'held_abs_mean_rpm'),(4,'held_rms_rpm'),
                         (5,'recovery_s'),(8,'trip_s'),(9,'guard_s'),(12,'load_peak_rpm'),(13,'release_peak_rpm')]}))
            s.r._ctypes.FreeLibrary(lib._handle)
            print(name,json.dumps(summarize(rows)[name]),flush=True)
    result=dict(candidates={n:CANDIDATES[n] for n in names},model_ids=ids,models=mm[ids].tolist(),families=[families[i] for i in ids],
        scenes=SCENES,rows=rows,summary=summarize(rows),synthetic_rate_noise_gain=noise,
        assumptions=['Ideal estimated theta and measured q; no simulated IMU observer error.',
            'Legacy plant has separate body/wheel equivalent actuator lags; not an exact angular-momentum physical model.',
            'Added release models use common actuator lag 4/14ms: sensitivity assumptions, not identified motor bandwidth.',
            'Mass switch +12 Nm/rad and +0.635 kg m2 has no contact impulse conservation model.',
            'Static release ratio model does not validate moving-turn dynamics.',
            'Synthetic rate-noise gain uses a fixed zero reference; not measured current noise.',
            'Counts are model/scenario counts, not hardware probabilities.'],
        hashes={**source_hashes,str(Path(__file__).relative_to(ROOT)):hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
    assert source_hashes=={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in source_hashes}, 'Source changed during scan; rerun'
    stem='full' if args.full else 'pilot'
    (OUT/(stem+'.json')).write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    print('WROTE',stem,len(rows),flush=True)

if __name__=='__main__':main()
