"""Conditional low-frequency free-decay fits, not physical-parameter identification.
Uses pre-75s isolated events and two assumed release exclusions; reports all fits.
"""
from pathlib import Path
import io,json,argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--analysis-dir',type=Path,default=OUT)
parser.add_argument('--cutoff-s',type=float,default=75.,help='Last allowed end of a decay window')
parser.add_argument('--signal',choices=['roll','rate','wheel'],default='roll')
parser.add_argument('--suffix',default='',help='Output filename suffix, preserving the primary analysis')
args=parser.parse_args();OUT=args.analysis_dir.resolve()
source=json.loads((OUT/'manual_results.json').read_text())
result=[]
for rec in source['records']:
    lines=(OUT.parent/'raw'/(rec['name']+'.csv')).read_text().splitlines()
    header=next(x for x in lines if x.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
    d=dict(zip(header,a.T));t=(d['ms']-d['ms'][0])*.001
    ids=np.floor(t/.1+1e-6).astype(int);counts=np.bincount(ids)
    signal={'roll':d['roll_rad']*180/np.pi,'rate':d['rate_rad_s']*180/np.pi,'wheel':d['wheel_rpm']}[args.signal]
    tt=np.bincount(ids,weights=t)/counts;angle=np.bincount(ids,weights=signal)/counts
    fits=[]
    for index,e in enumerate(rec['events']):
        start=e['candidate_time_s']
        next_event=rec['events'][index+1]['candidate_time_s'] if index+1<len(rec['events']) else t[-1]
        # Predetermined isolation/duration rule; no choosing a fit by residual.
        if next_event-start<6.5 or start+5.5>args.cutoff_s:continue
        for exclusion in [1.,1.5]:
            mask=(tt>=start+exclusion)&(tt<start+5.5)
            x=tt[mask]-tt[mask][0];y=angle[mask]
            best=None
            for sigma in np.arange(.1,2.001,.025):
                env=np.exp(-sigma*x)
                for f in np.arange(.35,.851,.005):
                    mat=np.column_stack([np.ones(len(x)),x,env*np.cos(2*np.pi*f*x),env*np.sin(2*np.pi*f*x)])
                    beta=np.linalg.lstsq(mat,y,rcond=None)[0]
                    error=np.sqrt(np.mean((mat@beta-y)**2))
                    if best is None or error<best[0]:best=(error,float(f),float(sigma),beta)
            err,f,sigma,beta=best
            fits.append(dict(event_index=index+1,event_time_s=start,excluded_initial_s=exclusion,
                window_start_s=float(tt[mask][0]),window_end_s=float(tt[mask][-1]),
                frequency_hz=f,decay_per_s=sigma,damping_ratio=float(sigma/np.sqrt(sigma*sigma+(2*np.pi*f)**2)),
                rms_error=float(err),relative_to_signal_std=float(err/np.std(y)),
                fitted_start_amplitude=float(np.hypot(beta[2],beta[3])),
                units={'roll':'deg','rate':'deg/s','wheel':'rpm'}[args.signal],
                grid_boundary=bool(abs(f-.35)<1e-6 or abs(f-.85)<1e-6 or abs(sigma-.1)<1e-6 or abs(sigma-2)<1e-6)))
    # Compare with frozen candidate poles; no re-fitting ensemble parameters.
    pool=np.load(OUT.parents[2]/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    tu=rec['tuning'];r=tu['rate_kp'];k=r*tu['roll_kp'];w=k*tu['speed_kp']
    predicted=[]
    for g,j,jw,tq,tw,alpha,tz,tp in pool:
        body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]));wheel=np.polymul([jw,0],[tw,1])
        poly=np.polyadd(np.polymul(body,wheel),-k*alpha*np.polymul([tz,1],wheel))
        poly=np.polyadd(poly,-w*body)
        if rec.get('feedback_audit',{}).get('structure')=='inferred_active_lp8':
            # Continuous first-order equivalent of the explicit controller LP8;
            # plant channel lags remain as fitted, wheel correction stays raw.
            tf=.002/(2*np.tan(np.pi*8*.002))
            poly=np.polymul(poly,[tf,1])
        poly=np.polyadd(poly,-r*np.polymul(np.polymul([1,0],[tp,1]),wheel))
        roots=np.roots(np.trim_zeros(poly,'f'))
        modes=[z for z in roots if z.imag>2*np.pi*.15 and z.imag<2*np.pi*3]
        assert modes
        z=max(modes,key=lambda v:v.real)
        predicted.append([z.imag/(2*np.pi),-z.real])
    predicted=np.array(predicted)
    result.append(dict(name=rec['name'],group=rec['group'],fits=fits,
        feedback_structure=rec.get('feedback_audit',{}).get('structure','raw'),
        prediction_filter_approximation='For active LP8: F(s)=1/(1+Tf*s), Tf=Ts/(2*tan(pi*8*Ts)); raw wheel correction unchanged.',
        frozen_model_prediction=dict(members=len(pool),frequency_hz_range=[float(predicted[:,0].min()),float(predicted[:,0].max())],
            decay_per_s_range=[float(predicted[:,1].min()),float(predicted[:,1].max())]),
        summary=dict(event_count=len(fits)//2,
            frequency_hz_range=[min(v['frequency_hz'] for v in fits),max(v['frequency_hz'] for v in fits)],
            decay_per_s_range=[min(v['decay_per_s'] for v in fits),max(v['decay_per_s'] for v in fits)],
            median_relative_error=float(np.median([v['relative_to_signal_std'] for v in fits])),
            grid_boundary_count=sum(v['grid_boundary'] for v in fits))))
(OUT/('ringdown'+args.suffix+'.json')).write_text(json.dumps(dict(
    model='signal = offset + drift*t + exp(-sigma*t)*(a*cos(2*pi*f*t)+b*sin(2*pi*f*t))',signal=args.signal,
    cutoff_s=args.cutoff_s,
    assumptions=f'Push has ended after excluding 1 or 1.5 s from detected event; no further contact in fit window. User did not provide exact release times. Pre-{args.cutoff_s:g}s only, next detected event >=6.5s away, window ends 5.5s after candidate. Assumes one dominant mode with slow drift. Ranges are sensitivity descriptions, not confidence intervals.',
    records=result),indent=2,allow_nan=False),encoding='utf-8')
for rec in result:print(rec['name'],rec['summary'])
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for i,rec in enumerate(result):
    for ax,key,pkey in zip(axes,['frequency_hz','decay_per_s'],['frequency_hz_range','decay_per_s_range']):
        yy=[v[key] for v in rec['fits']]
        jitter=np.linspace(-.15,.15,len(yy))
        ax.scatter(i+jitter,yy,s=20,label='Conditional fits' if i==0 else None)
        lo,hi=rec['frozen_model_prediction'][pkey]
        ax.fill_between([i-.25,i+.25],lo,hi,color='gray',alpha=.2,label='Frozen 524-model range' if i==0 else None)
        ax.plot([i-.2,i+.2],[np.median(yy)]*2,'k-')
for ax,label in zip(axes,['Oscillation frequency (Hz)','Decay rate (1/s)']):
    ax.set_xticks(range(len(result)),[r['group'] for r in result]);ax.set_ylabel(label);ax.grid(alpha=.2)
axes[0].legend(fontsize=8,loc='upper right');fig.suptitle(f'Manual-push {args.signal} decay fits; assumed contact has ended, no physical calibration')
fig.savefig(OUT/('ringdown_comparison'+args.suffix+'.png'),dpi=150);plt.close(fig)
