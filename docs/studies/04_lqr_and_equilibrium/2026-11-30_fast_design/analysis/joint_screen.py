"""Production-kernel candidate screening, no hardware access or firmware edits.

Research constants are changed only in temporary copies. Two-stage model sweep
and fixed measured-trajectory replay do not constitute hardware validation.
"""
from pathlib import Path
import argparse, ctypes, hashlib, importlib.util, json, math, tempfile
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
def module(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT/path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m

r = module('round2', 'experiments/2026-11-29_transient_design/analysis/round2_open_reassessment/round2_audit_and_experiments.py')
h = module('hardware', 'experiments/2026-11-30_fast_balance/analysis/analyze_fast_hardware.py')
PTR = ctypes.POINTER(ctypes.c_double)
CANDIDATES = {'off': [0, .65, 1.6, .4], 'current': [2, .65, 1.6, .4]}
for gain in (.45, .65, .85):
    for fc in (1.2, 1.6, 2.):
        if (gain, fc) != (.65, 1.6):
            CANDIDATES[f'g{gain}_f{fc}'] = [2, gain, fc, .4]
for fc in (.3, .5, .6):
    CANDIDATES[f'ref{fc}'] = [2, .65, 1.6, fc]

SCENES = {
    'hold060': [0,0,.60,.25,12,.15,40,-1,0,0,0,0,0,0,0,0],
    'hold60s': [0,0,-.50,.5,60,.15,85,-1,0,0,0,0,0,0,0,0],
    'slow_load_release': [0,0,.60,2,12,.15,40,-1,0,0,0,0,0,0,0,0],
    'contact': [0,0,-.48,.25,12,.15,40,-1,-.9,.025,.25,0,0,0,0,0],
    'hesitant': [0,0,-.50,.30,12,.20,40,-1,-.45,.04,.20,0,0,-.75,.45,.30],
    'push': [0,0,1.3,.025,.225,.025,25,-1,0,0,0,0,0,0,0,0],
    'offset_reverse': [-.2,400,-.60,.25,12,.15,40,-1,0,0,0,0,0,0,0,0],
}
for label in ('contact','hesitant'):
    SCENES[label+'_mass'] = SCENES[label].copy()
    SCENES[label+'_mass'][11] = 1
SCENES['contact_delay8'] = SCENES['contact'].copy()
SCENES['contact_delay8'][12] = 4

# Same measured sensor/reference sequence, independent output memory for every
# candidate. Intentionally freeze the measured reference: not a new closed loop.
REPLAY = r'''
void fixed_replay(int n, const double *theta, const double *q, const double *w,
                  const double *ref, double *out, int mode) {
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
    c.slow.mode=2;c.momentum.mode=1;c.equilibrium.mode=2;
    c.lqr_wheel_scale=1.5f;c.fast_mode=(float)mode;c.upright_rad=0;
    app_balance_configure(&c);
    for(int k=0;k<n;k++) {
        slow_correction=(float)ref[k];
        eq_candidate=(float)ref[k];
        app_balance_input_t in={.roll_rad=(float)theta[k],
            .roll_rate_rad_s=(float)q[k],.reaction_wheel_speed_rad_s=(float)w[k]};
        out[k]=app_balance_update(&in,2);
    }
}
'''

def research_patch(spec):
    mode, gain, fc, ref = spec
    def patch(src):
        needle = '#include "config.h"'
        assert src.count(needle) == 1
        # Exact governor uses the same macros, including the monotonicity margin.
        assert 4.814332377644679 > (1-.9624025050933873)*gain*59.9354934
        src = src.replace(needle, needle+f'\n#undef APP_FAST_GAIN\n#define APP_FAST_GAIN {gain}f\n#undef APP_FAST_CUTOFF_HZ\n#define APP_FAST_CUTOFF_HZ {fc}f')
        return src+'\n'+REPLAY
    return patch

def representative_ids(models, count=21):
    z=(models-models.mean(axis=0))/np.maximum(models.std(axis=0),1e-12)
    chosen=[int(np.argmin(np.linalg.norm(z,axis=1)))]
    for col in range(z.shape[1]):
        chosen += [int(np.argmin(z[:,col])),int(np.argmax(z[:,col]))]
    chosen=list(dict.fromkeys(chosen))
    while len(chosen)<count:
        dist=np.min(np.linalg.norm(z[:,None,:]-z[chosen][None,:,:],axis=2),axis=1)
        chosen.append(int(np.argmax(dist)))
    return chosen

def noise_inputs():
    sources={}
    for label in ('shadow','on_baseline'):
        d,_=h.load(h.NEW_FILES[label])
        t=h.reltime(d)
        grid=np.arange(0,80,.002)
        cols=('observer_estimate_rad','rate_rad_s','lqr_wheel_rad_s','lqr_reference_rad')
        arrays=[np.ascontiguousarray(np.interp(grid,t,d[c])) for c in cols]
        # Reconstruct the wheel input used by control, not the newer post-motor
        # telemetry snapshot (which can differ by a tick).
        arrays[2]-=arrays[1]
        sources[label]=(grid, arrays)
    return sources

def replay(lib, mode, sources):
    fn=lib.fixed_replay
    fn.argtypes=[ctypes.c_int]+[PTR]*5+[ctypes.c_int]
    fn.restype=None
    out={}
    for label,(t,arrays) in sources.items():
        y=np.zeros(len(t))
        fn(len(t),*[a.ctypes.data_as(PTR) for a in arrays],y.ctypes.data_as(PTR),mode)
        assert np.isfinite(y).all()
        y=y[t>=30]
        # Hann energy normalization avoids boundary leakage into the HF metric.
        win=np.hanning(len(y)); spec=np.abs(np.fft.rfft((y-y.mean())*win))**2
        spec*=2/(len(y)*np.sum(win**2));spec[0]/=2
        if len(y)%2==0:spec[-1]/=2
        f=np.fft.rfftfreq(len(y),.002)
        out[label]={'rms_nm':float(np.sqrt(np.mean(y*y))),
                    'hf8_rms_nm':float(np.sqrt(spec[f>=8].sum())),
                    'hf20_rms_nm':float(np.sqrt(spec[f>=20].sum()))}
    return out

def summarize(rows):
    by={(x['candidate'],x['scene'],x['model']):x for x in rows}
    summaries={}
    for name in dict.fromkeys(x['candidate'] for x in rows):
        sub=[x for x in rows if x['candidate']==name]
        stats={}
        for scene in SCENES:
            vals=[x for x in sub if x['scene']==scene]
            pairs=[(by['current',scene,x['model']],x) for x in vals]
            good=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
            stats[scene]={'failed':sum(x['trip_s']>=0 for x in vals),
                'new_failed_vs_current':[b['model'] for a,b in pairs if a['trip_s']<0<=b['trip_s']],
                'rescued_vs_current':[b['model'] for a,b in pairs if b['trip_s']<0<=a['trip_s']],
                'common_success':len(good)}
            for key in ('peak_rpm','peak_deg'):
                changes=[100*(b[key]/a[key]-1) for a,b in good if a[key]>1e-9]
                stats[scene][key+'_change_pct']=dict(zip(('min','median','max'),map(float,np.percentile(changes,[0,50,100])))) if changes else None
        summaries[name]=stats
    return summaries

def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,list):return [clean(v) for v in x]
    if isinstance(x,np.generic):x=x.item()
    if isinstance(x,float) and not math.isfinite(x):return None
    return x

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--full',action='store_true')
    ap.add_argument('--candidates',nargs='+',choices=CANDIDATES)
    args=ap.parse_args()
    names=args.candidates or list(CANDIDATES)
    names=list(dict.fromkeys(['current',*names]))
    models=r.v2.MODELS
    ids=list(range(len(models))) if args.full else representative_ids(models)
    plants={i:r.v2.plant(models[i]) for i in ids}
    changed=models.copy();changed[:,0]+=12;changed[:,1]+=.635
    loaded={i:r.v2.plant(changed[i]) for i in ids}
    sources=noise_inputs()
    harness=r.ROUND2_HARNESS_C.replace('    app_balance_configure(&c);',
        '    c.fast_mode=(float)cfg[8]; c.equilibrium_moving_mode=0;\n    app_balance_configure(&c);')
    rows=[];noise={}
    with tempfile.TemporaryDirectory(prefix='joint_fast_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness,encoding='utf8')
        for index,name in enumerate(names):
            spec=CANDIDATES[name]
            lib,fn=r.build_variant(tmp,'candidate'+str(index),research_patch(spec))
            noise[name]=replay(lib,spec[0],sources)
            cfg=np.array([2,spec[3],4.4e-6,1,1.5,.04,1.5,1,spec[0]],float)
            for sn,scene in SCENES.items():
                sc=np.array(scene,float)
                for mi in ids:
                    out=np.zeros(16)
                    fn(*[v.ctypes.data_as(PTR) for v in (*plants[mi],*loaded[mi],cfg,sc,out)],None)
                    if not np.isfinite(out[[0,1,2,8]]).all():raise ValueError((name,sn,mi,out))
                    rows.append(dict(candidate=name,scene=sn,model=mi,peak_rpm=out[0],peak_deg=out[1],
                        clip_s=out[2],hold_abs_mean_rpm=out[3],recovery_s=out[5],trip_s=out[8],
                        guard_s=out[9],ref_peak_deg=out[11],reserve_s=out[15]))
                print(name,sn,'failed',sum(x['trip_s']>=0 for x in rows if x['candidate']==name and x['scene']==sn),flush=True)
            r._ctypes.FreeLibrary(lib._handle)
    result=dict(candidates={k:CANDIDATES[k] for k in names},candidate_fields=['mode','fast_gain','fast_hz','reference_hz'],
        model_ids=ids,models=models[ids].tolist(),scenes=SCENES,rows=rows,summaries=summarize(rows),noise=noise,
        hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h']},
        method='Deterministic model ranges, not confidence intervals. Fixed-trajectory noise replay, not candidate hardware response. Mass switches have no impact/momentum reset model.')
    stem='full' if args.full else 'pilot'
    (OUT/(stem+'.json')).write_text(json.dumps(clean(result),indent=2,allow_nan=False),encoding='utf8')
    print('WROTE',stem,len(rows),'trajectories',flush=True)

if __name__=='__main__':main()
