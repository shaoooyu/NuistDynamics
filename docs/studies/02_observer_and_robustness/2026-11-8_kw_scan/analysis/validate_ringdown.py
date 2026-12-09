"""Leave-one-event-out shared-pole fit and held-out tail prediction.

Fit modal poles on five events. On event six only use .5..1.5 s to set its
amplitude, phase and constant offset; predict 1.5..2.5 s. No future angle
reference or fitted trend is used for this prediction.
"""
from pathlib import Path
import sys,json,importlib.util
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.optimize import least_squares
def span(x):return np.quantile(x,[0,.5,1]).tolist()
def design(t,p):
    s,f=p;return np.column_stack([np.exp(-s*t)*np.cos(2*np.pi*f*t),np.exp(-s*t)*np.sin(2*np.pi*f*t),np.ones_like(t)])
def main():
    records=json.loads((OUT/'results.json').read_text());results=json.loads((OUT/'ringdown_results.json').read_text());z=np.load(OUT/'audited_arrays.npz')
    spec=importlib.util.spec_from_file_location('validated_mode',ROOT/'docs/research/next_controller_20261103/analyze_next.py');prior=importlib.util.module_from_spec(spec);spec.loader.exec_module(prior)
    center=np.load(ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz')['center']
    output=[]
    for i,r in enumerate(records):
        t=z[f'{i}_t'];q=z[f'{i}_rate_filtered_rad_s']*180/np.pi;valid=z[f'{i}_valid'];events=[]
        cfg=r['config'];con=dict(K=cfg['dynamic.k'],V=cfg['dynamic.w']/cfg['dynamic.k'],R=8.,Rlow=14.,shelf_hz=2.5)
        zz=prior.poles(center,con)[0];zz=max([v for v in zz if .2<v.imag/(2*np.pi)<1.5],key=lambda x:x.real)
        old=[-zz.real,zz.imag/(2*np.pi)]
        for e in r['events']:
            tt=t-e['anchor_s'];ix=np.flatnonzero(valid&(tt>=.5)&(tt<3))
            ix=ix[:len(ix)//5*5].reshape(-1,5)
            events.append((tt[ix].mean(axis=1)-.5,q[ix].mean(axis=1)*e['direction']))
        def fit(indices):
            def residual(p):
                rr=[]
                for j in indices:
                    tt,y=events[j];X=design(tt,p);b=np.linalg.lstsq(X,y,rcond=None)[0];rr.extend((X@b-y)/np.std(y))
                return rr
            opts=[least_squares(residual,seed,bounds=([.05,.2],[5,1.5]),max_nfev=100,ftol=1e-9,xtol=1e-9,gtol=1e-9) for seed in [[1.5,.5],[1,.7]]]
            return min(opts,key=lambda v:sum(v.fun**2)).x
        shared=fit(range(6));rows=[]
        for j in range(6):
            poles=fit([k for k in range(6) if k!=j]);tt,y=events[j];train=tt<1;test=(tt>=1)&(tt<2)
            errors={}
            for key,p in [('new_shared',poles),('old_raw_roll',old)]:
                X=design(tt,p);b=np.linalg.lstsq(X[train],y[train],rcond=None)[0];pred=X@b
                err=np.sqrt(np.mean((pred[test]-y[test])**2))
                errors[key]=dict(rmse_deg_s=float(err),rmse_over_initial_rate=float(err/r['events'][j]['q_initial_deg_s']))
            rows.append(dict(number=j+1,leave_one_out_sigma=float(poles[0]),leave_one_out_frequency_hz=float(poles[1]),errors=errors))
        row=dict(name=r['name'],shared_sigma=float(shared[0]),shared_frequency_hz=float(shared[1]),
          shared_zeta=float(shared[0]/np.hypot(shared[0],2*np.pi*shared[1])),
          leave_one_out_frequency_hz=span([v['leave_one_out_frequency_hz'] for v in rows]),leave_one_out_sigma=span([v['leave_one_out_sigma'] for v in rows]),
          tail_prediction_error={k:{metric:span([v['errors'][k][metric] for v in rows]) for metric in ['rmse_deg_s','rmse_over_initial_rate']} for k in ['new_shared','old_raw_roll']},events=rows)
        output.append(row);print(json.dumps(row,indent=2),flush=True)
    (OUT/'ringdown_validation.json').write_text(json.dumps(dict(records=output,method=__doc__),indent=2),encoding='utf8')
if __name__=='__main__':main()
