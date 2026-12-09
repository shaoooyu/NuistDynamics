"""Further analysis: zero-reference sensitivity, gyro ringdown, fixed-pole fit.

Uses audited arrays; hashes checked against raw capture inputs. Fits describe
closed-loop tails conditional on assumed release time, not mechanical COM.
"""
from pathlib import Path
import json,sys,hashlib,importlib.util
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parent
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.optimize import least_squares
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi

def pack(x):return np.quantile(x,[0,.5,1]).tolist()

def fit_mode(t,y,start,end,trend=True):
    sel=(t>=start)&(t<end)
    # Box averages of five successive valid samples, retaining actual mean
    # timestamps; avoids fitting high-frequency noise and no gap interpolation.
    ix=np.flatnonzero(sel);ix=ix[:len(ix)//5*5].reshape(-1,5)
    tt=t[ix].mean(axis=1)-start;yy=y[ix].mean(axis=1)
    def design(sigma,f):
        decay=np.exp(-sigma*tt);osc=2*np.pi*f*tt
        cols=[decay*np.cos(osc),decay*np.sin(osc),np.ones_like(tt)]
        if trend:cols.append(tt-tt.mean())
        return np.column_stack(cols)
    scale=max(np.std(yy),1e-6)
    def residual(p):
        X=design(*p);coef=np.linalg.lstsq(X,yy,rcond=None)[0]
        return (X@coef-yy)/scale
    opts=[least_squares(residual,seed,bounds=([.05,.2],[5,1.5]),ftol=1e-9,xtol=1e-9,gtol=1e-9,max_nfev=100) for seed in [[1,.55],[1.8,.75]]]
    opt=min(opts,key=lambda v:sum(v.fun**2));sigma,f=opt.x
    X=design(sigma,f);coef=np.linalg.lstsq(X,yy,rcond=None)[0]
    pred=X@coef;rmse=float(np.sqrt(np.mean((pred-yy)**2)))
    return dict(start=start,end=end,trend=trend,sigma=float(sigma),frequency_hz=float(f),zeta=float(sigma/np.hypot(sigma,2*np.pi*f)),
      rmse_deg_s=rmse,nrmse=rmse/scale,r2=1-rmse**2/scale**2,coef=coef.tolist(),
      at_bound=bool(np.any(np.isclose(opt.x,[.05,.2],atol=.005)) or np.any(np.isclose(opt.x,[5,1.5],atol=.005))),success=bool(opt.success))

def settling(t,valid,good,anchor):
    cs=np.r_[0,np.cumsum(~(valid&good))];gaps=np.r_[False,np.diff(t)>.034];gc=np.r_[0,np.cumsum(gaps)]
    ii=np.flatnonzero((t>=anchor)&(t<anchor+8)&valid&good);jj=np.searchsorted(t,t[ii]+2)
    ok=jj<len(t);ii=ii[ok];jj=jj[ok]
    ok=(cs[jj+1]-cs[ii]==0)&(gc[jj+1]-gc[ii+1]==0)
    return float(t[ii[ok][0]]-anchor) if ok.any() else None

def main():
    records=json.loads((OUT/'results.json').read_text());a=np.load(OUT/'audited_arrays.npz')
    spec=importlib.util.spec_from_file_location('ring_prior',ROOT/'docs/research/next_controller_20261103/analyze_next.py')
    prior=importlib.util.module_from_spec(spec);spec.loader.exec_module(prior)
    modelpath=ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz'
    pool=np.load(modelpath)['members'];out=[]
    fig,axes=plt.subplots(3,3,figsize=(14,11),layout='constrained')
    for group,r in enumerate(records):
        for ext,digest in r['hashes'].items():
            assert hashlib.sha256((OUT.parent/r['file']).with_suffix(ext).read_bytes()).hexdigest()==digest
        t=a[f'{group}_t'];valid=a[f'{group}_valid'];q=a[f'{group}_rate_filtered_rad_s']*DEG
        angle=a[f'{group}_observer_estimate_rad']*DEG;rpm=a[f'{group}_wheel_rpm'];events=[]
        for e in r['events']:
            anchor=e['anchor_s'];tt=t-anchor;direction=e['direction']
            pre=(tt>=-3)&(tt<-1)&valid;post=(tt>=6)&(tt<10)&valid
            base_pre=float(np.median(angle[pre]));base_post=float(np.median(angle[post]));bq=float(np.median(q[pre]))
            refs={'pre':np.full(len(t),base_pre),'post':np.full(len(t),base_post),
                  'linear_bridge':base_pre+(base_post-base_pre)*np.clip((tt+2)/10,0,1)}
            refmetrics={};first=valid&(tt>=-.5)&(tt<1);rev=valid&(tt>=.15)&(tt<4)
            for key,ref in refs.items():
                y=angle-ref;f=float(max(direction*y[first]));back=float(max(0,max(-direction*y[rev])))
                refmetrics[key]=dict(first_deg=f,reverse_deg=back,ratio=back/f,
                  recovery_s=settling(t,valid,(abs(y)<=.05)&(abs(q)<=.3),anchor))
            qrel=direction*(q-bq)
            reverse_window=valid&(tt>=.2)&(tt<1.4);second=valid&(tt>=1)&(tt<2.8)
            gyro=dict(reverse_ratio=float(max(-qrel[reverse_window])/e['q_initial_deg_s']),
                       second_forward_ratio=float(max(qrel[second])/e['q_initial_deg_s']),
                       recovery_s=settling(t,valid,abs(q-bq)<=.3,anchor))
            fits=[fit_mode(tt[valid],qrel[valid],start,end,trend) for start,end in [(.35,2.5),(.5,3),(.7,3.5)] for trend in [False,True]]
            # Primary window fixed before looking at ranks; show all alternatives.
            primary=next(v for v in fits if v['start']==.5 and v['trend'])
            x=tt[(tt>=.5)&(tt<3)&valid];xs=x-.5;co=primary['coef'];sg=primary['sigma'];f=primary['frequency_hz']
            yy=np.exp(-sg*xs)*(co[0]*np.cos(2*np.pi*f*xs)+co[1]*np.sin(2*np.pi*f*xs))+co[2]+co[3]*(xs-xs.mean())
            scale=e['q_initial_deg_s']
            axes[0,group].plot(x,qrel[(tt>=.5)&(tt<3)&valid]/scale,alpha=.5,lw=.7)
            axes[0,group].plot(x,yy/scale,lw=1,label=str(e['number']))
            axes[1,group].scatter([v['frequency_hz'] for v in fits],[v['sigma'] for v in fits],s=15,alpha=.7)
            # Raw q-only integral provides a separate reference-free consistency
            # diagnostic; observer angle itself is not independent truth.
            ix=np.flatnonzero(valid&(tt>=0)&(tt<3));dt=np.diff(t[ix]);integ=np.r_[0,np.cumsum((a[f'{group}_rate_rad_s'][ix][1:]+a[f'{group}_rate_rad_s'][ix][:-1])*.5*dt)]*DEG
            obs_delta=angle[ix]-angle[ix[0]];err=obs_delta-integ
            events.append(dict(number=e['number'],direction=direction,anchor_s=anchor,pre_rpm=e['pre_rpm'],
              pre_angle_deg=base_pre,post_angle_deg=base_post,baseline_shift_deg=base_post-base_pre,
              pre_q_deg_s=bq,references=refmetrics,gyro=gyro,mode_fits=fits,
              primary_fit=primary,observer_minus_gyro_integral_span_deg=pack(err)))
        cfg=r['config'];controller=dict(K=cfg['dynamic.k'],V=cfg['dynamic.w']/cfg['dynamic.k'],R=8.,Rlow=14.,shelf_hz=2.5)
        modes=[]
        for model in pool:
            poles=prior.poles(model,controller)[0];candidates=[v for v in poles if .2<v.imag/(2*np.pi)<1.5]
            v=max(candidates,key=lambda z:z.real);modes.append([v.imag/(2*np.pi),-v.real,-v.real/abs(v)])
        modes=np.array(modes);axes[1,group].scatter(modes[:,0],modes[:,1],marker='x',s=12,color='k',label='Old model')
        summary=dict(name=r['name'],pre_rpm_median=float(np.median([e['pre_rpm'] for e in events])),
          references={key:{m:pack([8 if e['references'][key][m] is None else e['references'][key][m] for e in events]) for m in ['ratio','recovery_s']} for key in refs},
          gyro={k:pack([8 if e['gyro'][k] is None else e['gyro'][k] for e in events]) for k in ['reverse_ratio','second_forward_ratio','recovery_s']},
          mode_primary={k:pack([e['primary_fit'][k] for e in events]) for k in ['frequency_hz','sigma','zeta','r2','rmse_deg_s']},
          mode_all_sensitivity={k:pack([v[k] for e in events for v in e['mode_fits']]) for k in ['frequency_hz','sigma','zeta','r2']},
          mode_group_median_sensitivity={k:pack([np.median([e['mode_fits'][j][k] for e in events]) for j in range(6)]) for k in ['frequency_hz','sigma','zeta']},
          old_model_modes={k:pack(modes[:,j]) for j,k in enumerate(['frequency_hz','sigma','zeta'])},
          baseline_shift_deg=pack([e['baseline_shift_deg'] for e in events]),
          observer_minus_gyro_integral_max_deg=float(max(max(abs(np.array(e['observer_minus_gyro_integral_span_deg']))) for e in events)))
        axes[0,group].set_title(r['name']);axes[0,group].legend(fontsize=7,ncol=3)
        axes[1,group].set(xlabel='Fitted damped frequency (Hz)',ylabel='Decay rate (1/s)');axes[1,group].legend()
        keys=list(refs);axes[2,group].boxplot([[e['references'][k]['ratio'] for e in events] for k in keys],tick_labels=keys)
        for ax in axes[:,group]:ax.grid(alpha=.2)
        out.append(dict(summary=summary,events=events))
        print(json.dumps(summary,indent=2),flush=True)
    axes[0,0].set_ylabel('LP8 rate / initial peak');axes[0,0].set_xlabel('Seconds after initial rate peak')
    axes[2,0].set_ylabel('Angle reverse / first peak')
    fig.savefig(OUT/'ringdown_sensitivity.png',dpi=160);plt.close(fig)
    result=dict(records=out,source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [OUT/'results.json',OUT/'audited_arrays.npz',modelpath]},
      assumptions=['Damped oscillation plus constant/linear trend is a local closed-loop fit, not an open-loop identification.',
      'Hand release unmeasured: start .35/.5/.7 s after initial LP8 rate peak brackets fitting windows, not known release.',
      'LP8 rate reduces angle-zero sensitivity, but remains a feedback-dependent output, not input force.',
      'Old model poles belong to raw-roll controller; observer changes the measurement path.',
      'All events retained; ranges are deterministic event/window sensitivity, not confidence intervals.'])
    (OUT/'ringdown_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')

if __name__=='__main__':main()
