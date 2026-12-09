"""Compare all events and pre-event-quiet, same-direction amplitude matches."""
import json,itertools
import numpy as np
from analyze_ef import OUT,BASE,DEG
import matplotlib.pyplot as plt

def span(x):return np.quantile(x,[0,.5,1]).tolist() if len(x) else None
def rec(e):return e['recovery']['angle0.05_rate0.3_hold2']

def main():
    d=json.loads((OUT/'results.json').read_text());E=d['E_manual']['events'];F=d['F_after_manual']['events']
    groups={};effects={}
    for name,events in [('E',E),('F',F)]:
        groups[name]={}
        for label,selected in [('all',events),('quiet',[e for e in events if e['baseline_roll_std_deg']<=.01])]:
            groups[name][label]=dict(count=len(selected),numbers=[e['number'] for e in selected],
                metrics={k:span([e[k] for e in selected]) for k in ['first_peak_deg','reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s','baseline_rpm']},
                recovery_s=span([rec(e) for e in selected if rec(e) is not None]),censored_count=sum(rec(e) is None for e in selected))
    sensitivity=[]
    for label in ['all','quiet']:
        ee=E if label=='all' else [e for e in E if e['baseline_roll_std_deg']<=.01]
        ff=F if label=='all' else [e for e in F if e['baseline_roll_std_deg']<=.01]
        effects[label]={k:float(np.median([e[k] for e in ee])/np.median([e[k] for e in ff])) for k in ['reverse_over_first','iae_over_first_s','tail_2_6_iae_over_first_s']}
        for j in range(3):
            sensitivity.append(dict(subset=label,window=ee[0]['baseline_sensitivity'][j]['window'],
                rebound_ratio=float(np.median([e['baseline_sensitivity'][j]['ratio'] for e in ee])/np.median([e['baseline_sensitivity'][j]['ratio'] for e in ff])),
                tail_ratio=float(np.median([e['baseline_sensitivity'][j]['tail_iae_over_first'] for e in ee])/np.median([e['baseline_sensitivity'][j]['tail_iae_over_first'] for e in ff]))))
    matching={}
    for tol in [.1,.15,.2]:
        matches=[]
        for e,f in itertools.product(E,F):
            if (e['baseline_roll_std_deg']>.01 or f['baseline_roll_std_deg']>.01 or e['initial_sign']!=f['initial_sign'] or not 1-tol<=e['first_peak_deg']/f['first_peak_deg']<=1+tol):continue
            matches.append(dict(E=e['number'],F=f['number'],first_E=e['first_peak_deg'],first_F=f['first_peak_deg'],
                rpm_E=e['baseline_rpm'],rpm_F=f['baseline_rpm'],
                rebound_ratio=e['reverse_over_first']/f['reverse_over_first'],tail_ratio=e['tail_2_6_iae_over_first_s']/f['tail_2_6_iae_over_first_s'],
                total_iae_ratio=e['iae_over_first_s']/f['iae_over_first_s'],recovery_E=rec(e),recovery_F=rec(f),
                recovery_ratio=rec(e)/rec(f),
                sensitivity=[dict(window=e['baseline_sensitivity'][j]['window'],
                    rebound_ratio=e['baseline_sensitivity'][j]['ratio']/f['baseline_sensitivity'][j]['ratio'],
                    tail_ratio=e['baseline_sensitivity'][j]['tail_iae_over_first']/f['baseline_sensitivity'][j]['tail_iae_over_first'],
                    recovery_ratio=e['baseline_sensitivity'][j]['recovery']/f['baseline_sensitivity'][j]['recovery']) for j in range(3)]))
        matching[str(tol)]=dict(pairs=matches,median_rebound_ratio=float(np.median([p['rebound_ratio'] for p in matches])) if matches else None)
    hf={n:{band:{key:d['E_manual']['hf'][n][band][key]/d['F_after_manual']['hf'][n][band][key]-1 for key in ['rate_rms_deg_s','command_rms_nm','iq_rms_A']} for band in ['band_20_30','band_20_200']} for n in ['512','1024']}
    # Old F event3 is a supplemental near-exact amplitude/work-point comparison
    # for unmatched E event1. Do not pool it into same-session primary results.
    old=json.loads((BASE.parent/'2026-11-6_CF_impact/analysis/results.json').read_text())['F_manual']['events'][2]
    e=E[0]
    supplemental=dict(E=1,historical_source='2026-11-6_CF_impact/F_manual #3',first_E=e['first_peak_deg'],first_F=old['first_peak_deg'],rpm_E=e['baseline_rpm'],rpm_F=old['baseline_rpm'],
        rebound_ratio=e['reverse_over_first']/old['reverse_over_first'],tail_ratio=e['tail_2_6_iae_over_first_s']/old['tail_2_6_iae_over_first_s'],recovery_ratio=rec(e)/rec(old))
    result=dict(groups=groups,effects=effects,baseline_sensitivity=sensitivity,matching=matching,hf_E_over_F_change=hf,supplemental_historical_match=supplemental,
        decision='Do not promote E over F; quiet matched events show no reliable rebound benefit and larger tails. Fixed-input E profile21 can test the model independently of hand-force variability.',
        limitations=['Two primary amplitude-matched quiet pairs, both left pushes; not a universal or statistical ranking.',
            'All right pushes in both records fail the predefined 0.01deg pre-event standard-deviation criterion; retain in all-event analysis.',
            'Matching first excursion matches an output, not unknown input impulse or contact duration.',
            'E BEGIN and stream metadata are missing; recovery uses separately supported schema, valid CRC samples and recurrence audits, not fabricated headers.'])
    (OUT/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for name,events,color in [('E',E,'tab:orange'),('F',F,'tab:blue')]:
        for e in events:
            marker='o' if e['initial_sign']>0 else 's';fc=color if e['baseline_roll_std_deg']<=.01 else 'none'
            for ax,k in zip(axes,['reverse_over_first','tail_2_6_iae_over_first_s','recovery']):
                y=rec(e) if k=='recovery' else e[k]
                ax.scatter(e['first_peak_deg'],y,marker=marker,facecolors=fc,edgecolors=color)
                ax.annotate(str(e['number']),(e['first_peak_deg'],y),xytext=(4,3),textcoords='offset points',fontsize=8,color=color)
        axes[0].plot([],[],color=color,label=name)
    for ax,label in zip(axes,['Reverse / first','Tail 2-6s IAE / first (s)','Recovery time (s)']):ax.set(xlabel='First excursion (deg)',ylabel=label);ax.grid(alpha=.25)
    axes[0].legend();fig.suptitle('E / F: filled = quiet pre-event; circles = left, squares = right; same metric definitions')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
