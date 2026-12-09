"""Compare to prespecified damping targets; quantify state/window sensitivity.

No retuning of metrics after observing the outcome. Modal prediction only
describes late short-push response, not force-to-angle gain or saturation margin.
"""
from pathlib import Path
import importlib.util
import json
import sys
import hashlib
import numpy as np
OUT = Path(__file__).resolve().parent; ROOT = OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.optimize import least_squares


def read(p): return json.loads(p.read_text(encoding='utf8'))
def span(v): return np.quantile(v,[0,.5,1]).tolist() if len(v) else None
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m


def design(t,p):
    s,f=p;d=np.exp(-s*t)
    return np.column_stack([d*np.cos(2*np.pi*f*t),d*np.sin(2*np.pi*f*t),np.ones_like(t)])


def main():
    data=read(OUT/'results.json'); rows=data['records'];z=np.load(OUT/'audited_arrays.npz')
    oldpath=ROOT/'experiments/2026-11-9_kw_scan/analysis/followup_results.json'
    candidate=read(oldpath)['candidates'][1]
    for r in rows:
        for ext,digest in r['hashes'].items():
            assert hashlib.sha256((OUT.parent/r['file']).with_suffix(ext).read_bytes()).hexdigest()==digest
    a,b=rows[:2]
    ratios={k:b['event_medians'][k]/a['event_medians'][k] for k in a['event_medians']}
    paired=[]
    for j in range(6):
        med=[{key:float(np.median([e['mode_fits'][j][key] for e in r['events']]))
              for key in ['sigma','frequency_hz','zeta']} for r in [a,b]]
        fit=a['events'][0]['mode_fits'][j]
        paired.append(dict(start=fit['start'],end=fit['end'],trend=fit['trend'],medians=med,
            ratios={key:med[1][key]/med[0][key] for key in med[0]},
            sigma_delta=med[1]['sigma']-med[0]['sigma']))
    # Explicitly keep the prespecified primary estimate and 8% test threshold.
    primary_gain=paired[3]['ratios']['sigma']-1
    hf=[];windows=[w for w in data['hf_windows'] if w['qf_rms']<.1]
    for width in [25,50,100]:
        for min_n in [2,3]:
            bins=[]
            for lo in np.arange(-600,600,width):
                samples=[[w for w in windows if w['group']==g and lo<=w['rpm']<lo+width] for g in [0,1]]
                if min(map(len,samples))<min_n:continue
                power=[np.mean(np.array([w['rms'] for w in s])**2,axis=0) for s in samples]
                bins.append(dict(lo=float(lo),hi=float(lo+width),counts=list(map(len,samples)),power=np.array(power).tolist()))
            if bins:
                rms=np.sqrt(np.mean([b['power'] for b in bins],axis=0))
                hf.append(dict(width=width,min_windows=min_n,bins=bins,rms=rms.tolist(),ratio=(rms[1]/rms[0]).tolist()))
    events_by_group=[];shared=[];gap_audit=[]
    for g,r in enumerate(rows):
        t=z[f'{g}_t'];valid=z[f'{g}_valid'];q=z[f'{g}_rate_filtered_rad_s']*180/np.pi
        ee=[];evg=[]
        for e in r['events']:
            tt=t-e['anchor_s'];ix=np.flatnonzero(valid&(tt>=.5)&(tt<3))
            ix=ix[:len(ix)//5*5].reshape(-1,5)
            ee.append((tt[ix].mean(axis=1)-.5,q[ix].mean(axis=1)*e['direction']))
            fit=valid&(tt>=.35)&(tt<3.5)
            evg.append(dict(number=e['number'],fit_max_gap_ms=float(max(np.diff(t[fit]))*1000)))
        def fit(indices):
            def fun(p):
                rr=[]
                for j in indices:
                    tt,y=ee[j];X=design(tt,p);coef=np.linalg.lstsq(X,y,rcond=None)[0]
                    rr.extend((X@coef-y)/np.std(y))
                return rr
            fits=[least_squares(fun,seed,bounds=([.05,.2],[5,1.5]),ftol=1e-10,xtol=1e-10,gtol=1e-10) for seed in [[1.5,.55],[1,.7]]]
            return min(fits,key=lambda f:sum(f.fun**2)).x
        poles=fit(range(len(ee)));loo=[]
        for j in range(len(ee)):
            p=fit([k for k in range(len(ee)) if k!=j]);tt,y=ee[j];X=design(tt,p);train=tt<1;test=(tt>=1)&(tt<2)
            coef=np.linalg.lstsq(X[train],y[train],rcond=None)[0]
            err=float(np.sqrt(np.mean((X[test]@coef-y[test])**2)))
            loo.append(dict(number=j+1,sigma=float(p[0]),frequency_hz=float(p[1]),rmse_over_initial_q=err/r['events'][j]['q_initial_deg_s']))
        shared.append(dict(name=r['name'],sigma=float(poles[0]),frequency_hz=float(poles[1]),
            leave_one_out=loo,prediction_error_fraction=span([e['rmse_over_initial_q'] for e in loo])))
        events_by_group.append(ee)
        gaps=np.flatnonzero(np.diff(t)>.034)
        gap_audit.append(dict(name=r['name'],events=evg,
            gaps_over34ms=[dict(start_s=float(t[k]),end_s=float(t[k+1])) for k in gaps]))
    # Predict D15 using current RL14 shared poles plus previously frozen model
    # increments. Each event sets amplitude/phase/offset from .5..1.5 s only.
    model=module('damping_prior',ROOT/'docs/research/next_controller_20261103/analyze_next.py')
    pool=np.load(ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz')['members']
    base=dict(K=106.,V=.0036414/106,R=8.,Rlow=14.,shelf_hz=2.5)
    increments=[]
    for p in pool:
        poles=[max([v for v in model.poles(p,c)[0] if .2<v.imag/(2*np.pi)<1.5],key=lambda v:v.real)
               for c in [base,dict(base,Rlow=15.)]]
        increments.append(np.array([-poles[1].real,poles[1].imag/(2*np.pi)])-np.array([-poles[0].real,poles[0].imag/(2*np.pi)]))
    current=np.array([shared[0]['sigma'],shared[0]['frequency_hz']]);increment=np.median(increments,axis=0)
    predictions=[]
    for j,(tt,y) in enumerate(events_by_group[1]):
        train=tt<1;test=(tt>=1)&(tt<2);errors={}
        for key,p in [('unchanged_RL14_poles',current),('predicted_RL15_poles',current+increment)]:
            X=design(tt,p);coef=np.linalg.lstsq(X[train],y[train],rcond=None)[0]
            errors[key]=float(np.sqrt(np.mean((X[test]@coef-y[test])**2))/b['events'][j]['q_initial_deg_s'])
        predictions.append(dict(number=j+1,errors=errors))
    result=dict(ratios=ratios,paired_window_sensitivity=paired,
        primary_sigma_gain_fraction=primary_gain,primary_8percent_threshold_pass=bool(primary_gain>=.08),
        frozen_candidate=candidate,
        hf_conditioned=hf,hf_conditioned_q_ratio_range=span([v['ratio'][0] for v in hf]),
        shared_modes=shared,gap_audit=gap_audit,
        fixed_increment_prediction=dict(base_poles=current.tolist(),increment=increment.tolist(),events=predictions,
            errors={key:span([e['errors'][key] for e in predictions]) for key in predictions[0]['errors']}),
        sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [OUT/'results.json',oldpath]},
        interpretation='Fixed primary target retained; shared-mode and matched comparisons are secondary sensitivity, not replacement endpoints.')
    (OUT/'validation.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps({k:v for k,v in result.items() if k not in ['hf_conditioned','frozen_candidate','sources']},indent=2))


if __name__=='__main__':main()
