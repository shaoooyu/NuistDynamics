"""Shadow/ON comparison; no hardware access or edits to source data.

Ranges are within-run window sensitivity and observed between-run differences,
not population confidence intervals. Rear phase is integrated measured rpm.
"""
import json, re, sys
from pathlib import Path
import numpy as np
import pandas as pd
import analyze_good_30_40 as common
import analyze_30_repeats as repeats

HERE=Path(__file__).resolve().parent
DATA=HERE.parent
STEM='20261120_121529_924329_shadow_30_734cca'
DEG=180/np.pi

def get_window(x,lo,hi):
    stat=common.stats(x,lo,hi)
    d=common.part(x['main'],lo,hi)
    stat['rate_ac_rms_deg_s']=float(np.std(d.rate_filtered_rad_s)*DEG)
    p=common.part(x['periodic'],lo,hi)
    stat['periodic']=repeats.periodic_metrics(x,lo,hi)
    stat['candidate_peak_mnm']=float(abs(p.candidate_nm).max()*1000)
    stat['candidate_rms_mnm']=float(np.sqrt(np.mean(p.candidate_nm**2))*1000)
    stat['raw_rate_peak_deg_s']=float(abs(d.rate_rad_s).max()*DEG)
    return stat

def cycle_metrics(x,start,stop):
    # Integrate phase continuously after 8 seconds; fixed complete two-turn
    # blocks avoid conflating a partial waveform with a changing mean.
    m=common.part(x['motion'],start+8,stop-.2)
    mt=m.t.to_numpy();r=m.rear_actual_rpm.to_numpy()
    turns=np.r_[0,np.cumsum(.5*(r[1:]+r[:-1])*np.diff(mt)/60)]
    result=[]
    for j in range(int(turns[-1]//2)):
        lo,hi=np.interp([2*j,2*j+2],turns,mt)
        v=get_window(x,lo,hi)
        result.append(dict(cycle=j+1,lo=float(lo),hi=float(hi),relative_start=float(lo-start),
            angle=v['angle_deg']['detrended_rms'],rate=v['rate_deg_s']['rms'],
            angle_ac=float(np.std(common.part(x['main'],lo,hi).observer_estimate_rad)*DEG),
            rate_ac=v['rate_ac_rms_deg_s'],torque=v['torque_nm']['rms'],
            mean_angle=v['angle_deg']['mean'],mean_wheel=v['wheel_rpm']['mean'],
            slow=v['slow_deg_first_last'],ready=v['periodic']['flags_pct']['ready']))
    return result

def plot(trials,results):
    sys.path.insert(0,str(common.ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(6,3,figsize=(17,15),sharex='col',layout='constrained')
    for j,(x,res) in enumerate(zip(trials,results)):
        start,stop=res['start'],res['stop']
        d=x['main'];d=d[d['mode']==2].iloc[::5]
        m,s,p=[x[k] for k in ('motion','slow','periodic')]
        axs[0,j].plot(m.t-start,m.rear_actual_rpm,lw=.65)
        axs[1,j].plot(d.t-start,d.observer_estimate_rad*DEG,lw=.65)
        axs[2,j].plot(d.t-start,d.wheel_rpm,lw=.65)
        axs[3,j].plot(s.t-start,s.slow_applied_rad*DEG)
        axs[3,j].axhline(.2,color='grey',ls=':');axs[3,j].axhline(-.2,color='grey',ls=':')
        axs[4,j].plot(d.t-start,d.rate_filtered_rad_s*DEG,lw=.65)
        axs[5,j].plot(p.t-start,p.candidate_nm*1000,label='Candidate',lw=.75)
        axs[5,j].plot(p.t-start,p.applied_nm*1000,label='Applied (10 Hz)',lw=.75)
        axs[5,j].legend(fontsize=8)
        for ax in axs[:,j]:
            ax.grid(alpha=.25);ax.axvspan(0,stop-start,color='orange',alpha=.09)
            ax.axvline(0,color='grey',ls='--');ax.axvline(stop-start,color='grey',ls='--')
            ax.set_xlim(-10,min(res['duration']-start,80))
        axs[0,j].set_title(res['label'])
        axs[5,j].set_xlabel('Time since rear enabled (s)')
    for row,lab in enumerate(['Rear shaft rpm','Observer (deg)','Flywheel rpm','Slow reference (deg)','Rate (deg/s)','Periodic (mNm)']):
        axs[row,0].set_ylabel(lab)
        lims=[ax.get_ylim() for ax in axs[row]]
        for ax in axs[row]:ax.set_ylim(min(a[0] for a in lims),max(a[1] for a in lims))
    fig.savefig(HERE/'shadow30_three_run_comparison.png',dpi=140);plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(11,9),sharex=True,layout='constrained')
    for res in results:
        cycles=res['cycles']
        for ax,key in zip(axs,('angle_ac','rate_ac','torque')):
            ax.plot([v['relative_start'] for v in cycles],[v[key] for v in cycles],'-o',label=res['label'],ms=4)
    for ax,lab in zip(axs,['Angle AC RMS (deg)','Rate AC RMS (deg/s)','Torque RMS (Nm)']):
        ax.set_ylabel(lab);ax.grid(alpha=.25);ax.legend(fontsize=8)
    axs[-1].set_xlabel('Start time of each complete two-shaft-turn window (s after rear enabled)')
    fig.savefig(HERE/'shadow30_cycle_metrics.png',dpi=140);plt.close(fig)

def main():
    old=json.loads((HERE/'on30_repeats_results.json').read_text(encoding='utf-8'))
    trials=[common.load(DATA/r['file']) for r in old]
    shadow=common.load(DATA/(STEM+'.csv'))
    sr=repeats.analysis(shadow,'R30-SHADOW')
    trials.append(shadow);results=old+[sr]
    cfg=[dict(re.findall(r'# cfg (\S+)=(\S+)',' '.join(r['config']['metadata']))) for r in results]
    assert {k for k in cfg[0] if cfg[0][k]!=cfg[2][k]}=={'periodic.mode'}
    for x,res in zip(trials,results):
        s,e=res['start'],res['stop']
        windows={'pre_move':[s-20,s-2], 'aligned_8_20':[s+8,s+20],
                 'aligned_10_20':[s+10,s+20], 'aligned_12_20':[s+12,s+20],
                 'aligned_12_24':[s+12,s+24], 'aligned_12_32':[s+12,min(s+32,e-.2)],
                 'aligned_16_32':[s+16,min(s+32,e-.2)],
                 'late_12s':[e-12.2,e-.2], 'last15':[res['duration']-15,res['duration']+.001]}
        res['comparison_windows']={k:get_window(x,*v) for k,v in windows.items()}
        res['cycles']=cycle_metrics(x,s,e)
        res['comparison_orders']={k:common.prior.order_fit(x,*windows[k]) for k in ('aligned_8_20','aligned_12_32','aligned_16_32','late_12s')}
        if res['label']=='R30-SHADOW':
            m=common.part(x['motion'],s,s+12)
            abnormal=m[(m.rear_actual_rpm<0)|(m.rear_actual_rpm>60)]
            res['startup_abnormal_feedback']=dict(first=float(abnormal.t.min()),last=float(abnormal.t.max()),
                min_rpm=float(m.rear_actual_rpm.min()),max_rpm=float(m.rear_actual_rpm.max()),
                comparison_start=s+12)
            res['comparison_windows']['steady_12_to_stop']=get_window(x,s+12,e-.2)
            res['comparison_windows']['ready_17_to_stop']=get_window(x,s+17,e-.2)
            res['holdout_steady']=common.holdout(x,s+12,(s+12+e-.2)/2,e-.2)
    ratios={}
    for idx in (0,1):
        ratios[results[idx]['label']]={}
        for window in ('aligned_8_20','aligned_10_20','aligned_12_20','aligned_12_24','aligned_12_32','aligned_16_32'):
            if idx==0 and window in ('aligned_12_32','aligned_16_32'):continue
            a=results[idx]['comparison_windows'][window];b=sr['comparison_windows'][window]
            ratios[results[idx]['label']][window]={k:100*(v/w-1) for k,v,w in [
                ('angle_pct',a['angle_deg']['detrended_rms'],b['angle_deg']['detrended_rms']),
                ('rate_pct',a['rate_deg_s']['rms'],b['rate_deg_s']['rms']),
                ('rate_ac_pct',a['rate_ac_rms_deg_s'],b['rate_ac_rms_deg_s']),
                ('torque_pct',a['torque_nm']['rms'],b['torque_nm']['rms'])]}
    out=dict(trials=results, on_vs_shadow_pct=ratios)
    (HERE/'shadow30_compare_results.json').write_text(json.dumps(repeats.clean(out),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    pd.DataFrame([dict(label=r['label'],**v) for r in results for v in r['cycles']]).to_csv(HERE/'shadow30_cycle_metrics.csv',index=False)
    plot(trials,results)
    print(json.dumps(repeats.clean({k:sr[k] for k in ('start','stop','moving_duration','metrics','cycle_transitions','blocks','slow_limit_spans','rate_mean_diagnostic','holdout')}),ensure_ascii=False,indent=2))
    print(json.dumps(ratios,indent=2))

if __name__=='__main__':main()
