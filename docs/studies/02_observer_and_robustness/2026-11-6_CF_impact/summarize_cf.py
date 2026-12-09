"""Prespecified metric summaries, user exclusion, amplitude/direction matching.

Full valid events remain visible; quiet subsets and baseline choices are
sensitivity analyses, not a randomized causal treatment-effect estimate.
"""
import json,itertools
import numpy as np
from analyze_cf import BASE,OUT,engine
import matplotlib.pyplot as plt

NAMES=['C_before_manual','F_manual','C_after_manual']
KEYS=['first_peak_deg','reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s','command_peak_nm','wheel_excursion_rpm']
def span(x):return np.quantile(x,[0,.5,1]).tolist()
def recovery(e):return e['recovery']['angle0.05_rate0.3_hold2']
def summaries(events):
    return dict(count=len(events),numbers=[e['number'] for e in events],
        metrics={k:span([e[k] for e in events]) for k in KEYS},
        recoveries=[recovery(e) for e in events],recovery_censored_count=sum(recovery(e) is None for e in events),
        recovery_median_s=float(np.median([8 if recovery(e) is None else recovery(e) for e in events])),
        baseline_rpm=span([e['baseline_rpm'] for e in events]),
        halfcycle_s=span([e['reverse_peak_time_s']-e['first_peak_time_s'] for e in events]))

def main():
    D=json.loads((OUT/'results.json').read_text());valid={};quiet={};results={}
    for name in NAMES:
        for e in D[name]['events']:
            e['source']=name
            e['excluded_by_user']=name=='C_before_manual' and e['number']==1
            e['quiet_pre']=e['baseline_roll_std_deg']<=.01
            e['censored_recovery']=recovery(e) is None
        valid[name]=[e for e in D[name]['events'] if not e['excluded_by_user']]
        quiet[name]=[e for e in valid[name] if e['quiet_pre']]
        results[name]=dict(all=summaries(valid[name]),quiet=summaries(quiet[name]),
            by_direction={str(s):summaries([e for e in quiet[name] if e['initial_sign']==s]) for s in [1,-1]})
    effects={}
    for selection,sets in [('all',valid),('quiet',quiet)]:
        cc=sets[NAMES[0]]+sets[NAMES[2]];ff=sets[NAMES[1]]
        effects[selection]={}
        for k in ['reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s']:
            c=np.array([e[k] for e in cc]);f=np.array([e[k] for e in ff])
            effects[selection][k]=dict(C_median=float(np.median(c)),F_median=float(np.median(f)),
                ratio=float(np.median(f)/np.median(c)),
                F_leave_one_out_ratio=span([np.median(np.delete(f,i))/np.median(c) for i in range(len(f))]))
    sensitivity=[]
    for selection,sets in [('all',valid),('quiet',quiet)]:
        for j in range(3):
            cc=[e['baseline_sensitivity'][j] for n in [NAMES[0],NAMES[2]] for e in sets[n]]
            ff=[e['baseline_sensitivity'][j] for e in sets[NAMES[1]]]
            sensitivity.append(dict(selection=selection,window=ff[0]['window'],
                rebound_ratio=float(np.median([e['ratio'] for e in ff])/np.median([e['ratio'] for e in cc])),
                tail_ratio=float(np.median([e['tail_iae_over_first'] for e in ff])/np.median([e['tail_iae_over_first'] for e in cc]))))
    # Pair by observed direction and first excursion. Matching this output does
    # not equate unknown force/contact duration; report multiple tolerances.
    matches={}
    cs=quiet[NAMES[0]]+quiet[NAMES[2]];fs=quiet[NAMES[1]]
    for tol in [.1,.15,.2]:
        pairs=[]
        for f,c in itertools.product(fs,cs):
            amp=f['first_peak_deg']/c['first_peak_deg']
            if f['initial_sign']!=c['initial_sign'] or not 1-tol<=amp<=1+tol:continue
            pairs.append(dict(F=f['number'],C_source=c['source'],C=c['number'],first_peak_ratio=amp,
                rebound_ratio=f['reverse_over_first']/c['reverse_over_first'],
                tail_ratio=f['tail_2_6_iae_over_first_s']/c['tail_2_6_iae_over_first_s'],
                recovery_ratio=recovery(f)/recovery(c),
                baseline_sensitivity_rebound_ratio=[f['baseline_sensitivity'][j]['ratio']/c['baseline_sensitivity'][j]['ratio'] for j in range(3)]))
        matches[str(tol)]=dict(pairs=pairs,ratio_summary={key:span([p[key] for p in pairs]) for key in ['rebound_ratio','tail_ratio','recovery_ratio']},
            improved_rebound_pairs=sum(p['rebound_ratio']<1 for p in pairs),
            baseline_sensitivity_median_ratio=[float(np.median([p['baseline_sensitivity_rebound_ratio'][j] for p in pairs])) for j in range(3)])
    # All feasible maximal one-to-one matches (C events cannot be reused).
    options=[]
    for f in fs:
        options.append([None]+[c for c in cs if c['initial_sign']==f['initial_sign'] and .85<=f['first_peak_deg']/c['first_peak_deg']<=1.15])
    assignments=[]
    for assignment in itertools.product(*options):
        used=[(c['source'],c['number']) for c in assignment if c is not None]
        if len(used)!=len(set(used)):continue
        pairs=[(f,c) for f,c in zip(fs,assignment) if c is not None]
        assignments.append(dict(count=len(pairs),pairs=[dict(F=f['number'],C_source=c['source'],C=c['number']) for f,c in pairs],
            median_rebound_ratio=float(np.median([f['reverse_over_first']/c['reverse_over_first'] for f,c in pairs])) if pairs else None))
    maxcount=max(x['count'] for x in assignments);assignments=[x for x in assignments if x['count']==maxcount]
    matching_unique=dict(tolerance=.15,max_pair_count=maxcount,assignments=assignments,
        median_rebound_ratio_range=span([x['median_rebound_ratio'] for x in assignments]))
    # Use identical capture-time intervals across all three runs. Exclude every
    # run's known push neighborhoods, including the user-excluded touched event.
    datasets={}
    for name in NAMES:
        _,data,_,_,_=engine.prev.load(BASE/D[name]['source']);t=(data['ms']-data['ms'][0])*.001
        datasets[name]=(data,t)
    lo=max(D[n]['balance_start_s'] for n in NAMES)+5
    hi=min(D[n]['duration_s'] for n in NAMES)-2
    excluded=[(e['time_s']-3,e['time_s']+8) for n in NAMES for e in D[n]['events']]
    grid=np.arange(np.ceil(lo/.002)*.002,hi,.002);mask=np.ones(len(grid),bool)
    for a,b in excluded:mask&=~((grid>=a)&(grid<b))
    groups=np.split(np.flatnonzero(mask),np.flatnonzero(np.diff(np.flatnonzero(mask))>1)+1)
    intervals=[[float(grid[g[0]]),float(grid[g[-1]]+.002)] for g in groups if len(g)>=1000]
    hf={};background=[]
    for name,(data,t) in datasets.items():
        good=(data['mode']==2)&(data['faults']==0)&(data['filter_valid']==1)
        mask=np.zeros(len(t),bool)
        for a,b in intervals:mask|=(t>=a)&(t<b)
        mask&=good
        hf[name]={str(n):engine.spectrum(data,t,mask,n) for n in [512,1024]}
        for a,b in intervals:
            m=good&(t>=a)&(t<b);ids=np.flatnonzero(m)
            if len(ids)<2:continue
            background.append(dict(source=name,interval=[a,b],rate_filtered_rms=float(np.sqrt(np.mean((data['rate_filtered_rad_s'][m]*engine.DEG)**2))),
                roll_std_deg=float(np.std(data['roll_rad'][m])*engine.DEG),mean_rpm=float(np.mean(data['wheel_rpm'][m])),
                spectrum512=engine.spectrum(data,t,m,512)))
    hf_effects={}
    for n in ['512','1024']:
        hf_effects[n]={}
        for band in ['band_20_30','band_20_200']:
            vals=[hf[name][n][band]['rate_rms_deg_s'] for name in NAMES]
            hf_effects[n][band]=dict(values=vals,F_over_C_before=vals[1]/vals[0],F_over_C_after=vals[1]/vals[2],
                F_over_pooled_C=vals[1]/np.sqrt((vals[0]**2+vals[2]**2)/2),C_after_over_before=vals[2]/vals[0])
    out=dict(groups=results,effects=effects,baseline_sensitivity=sensitivity,matching=matches,unique_matching=matching_unique,
        hf_common_intervals=intervals,hf=hf,hf_effects=hf_effects,background_intervals=background,
        user_exclusion=dict(source=NAMES[0],event=1,reason='User confirmed accidental touch; retained in raw audit only.'),
        exclusions_from_quiet={n:[e['number'] for e in valid[n] if not e['quiet_pre']] for n in NAMES},
        caveats=['Pre-event quiet means roll std <=0.01 deg over [-2,-0.5]s; not proof of zero external input.',
            'All eligible matched pairs share events; they are sensitivity comparisons, not independent replicates.',
            'Matching first excursion is matching a controller-dependent output, not matching applied force.',
            'Recovery None means no 2s band hold by 8s using that local baseline; not a fall or control failure.',
            'Changing baseline windows may change metrics; full events and quiet subsets both retained.'])
    (OUT/'summary.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    (OUT/'annotated_events.json').write_text(json.dumps({n:D[n]['events'] for n in NAMES},indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    colors=['tab:blue','tab:orange','tab:green']
    for name,col in zip(NAMES,colors):
        for e in valid[name]:
            marker='o' if e['initial_sign']>0 else 's'
            axes[0].scatter(e['first_peak_deg'],e['reverse_over_first'],marker=marker,facecolors=col if e['quiet_pre'] else 'none',edgecolors=col)
            axes[0].annotate(str(e['number']),(e['first_peak_deg'],e['reverse_over_first']),xytext=(3,3),textcoords='offset points',fontsize=8,color=col)
            axes[1].scatter(e['first_peak_deg'],recovery(e) if recovery(e) is not None else 8.2,marker=marker,facecolors=col if e['quiet_pre'] else 'none',edgecolors=col)
        axes[0].plot([],[],color=col,label=name)
    axes[0].set(xlabel='First excursion (deg)',ylabel='Reverse / first excursion');axes[0].legend(fontsize=8)
    axes[1].set(xlabel='First excursion (deg)',ylabel='Recovery time (s; 8.2 = censored)')
    for k,n in enumerate(['512','1024']):
        vals=hf_effects[n]['band_20_30']['values'];axes[2].plot(range(3),vals,'o-',label=f'{n}-sample Hann')
    axes[2].set_xticks(range(3),['C before','F','C after']);axes[2].set_ylabel('Background 20-30 Hz rate RMS (deg/s)');axes[2].legend()
    for ax in axes:ax.grid(alpha=.25)
    fig.suptitle('C / F / C: filled = quiet pre-event; circles/squares = opposite push directions; C before #1 excluded')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(groups=results,effects=effects,baseline=sensitivity,matching=matches,unique=matching_unique,hf_effects=hf_effects),indent=2))

if __name__=='__main__':main()
