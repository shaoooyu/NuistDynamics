"""Quantify the observed winner, uncertainty and the 2 ms speed-log alignment."""
from pathlib import Path
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
OUT=BASE/'analysis'
sys.path.insert(0,str(ROOT/'docs/research/joint_gain_design_20261103'))
import analyze_joint_design as model


def main():
    r=json.loads((OUT/'comparison.json').read_text())
    records={x['name']:x for x in r['records']}
    winner=records['R85_V35']
    metrics=dict(low_q=lambda x,k:x[k+'_low']['0.15-3']['rate_rad_s'],
                 roll_std=lambda x,k:x[k+'_stats']['roll_rad']['std'],
                 hf_q=lambda x,k:x[k+'_high']['bands']['20-200']['rms']['rate_rad_s'],
                 iq=lambda x,k:x[k+'_stats']['iq_ma']['rms'])
    comparisons={}
    for name,x in records.items():
        comparisons[name]={metric:dict(
            ratio_two_intervals=[fn(winner,k)/fn(x,k) for k in ['primary','sensitivity']],
            reversal_bias_primary=abs(fn(winner,'primary')/fn(x,'primary')-1)/(fn(winner,'primary')/fn(x,'primary')+1))
            for metric,fn in metrics.items()}
    pool=np.load(ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    old=json.loads((ROOT/'docs/research/joint_gain_design_20261103/results.json').read_text())
    frozen={c['name']:c for c in old['candidates']}
    f=model.FREQ;s=2j*np.pi*f
    q,w,theta=model.old.components(pool,f)
    used_w=np.exp(-s*.002)*(w-q)+q
    base=q/(1-104.04*theta-9*model.old.filt(f)*q-104.04*.00005*used_w)
    delayed={}
    for name,x in records.items():
        K=x['K'];R=x['tuning']['rate_kp'];V=x['tuning']['speed_kp']
        new=q/(1-K*theta-R*model.old.filt(f)*q-K*V*used_w)
        ratio=np.max(abs(new),axis=1)/np.max(abs(base),axis=1)
        ff=f[np.argmax(abs(new),axis=1)]
        delayed[name]=dict(q_peak_ratio_minmax=[float(ratio.min()),float(ratio.max())],
            peak_frequency_minmax=[float(ff.min()),float(ff.max())],
            frozen_q_peak_ratio_minmax=[frozen[name]['full_pool']['peak_ratios']['q'][i] for i in [0,2]])
    # Combined spectral maximum uses the exact primary/sensitivity windows.
    peaks={}
    for name,x in records.items():
        peaks[name]={}
        for end in [140,200]:
            ws=[v for v in x['low_windows'] if v['start_s']<end]
            a=np.array([v['spectrum_peak_deg_s'] for v in ws]);freq=np.arange(1,101)/20
            m=(freq>=.15)&(freq<=3)
            combined=np.sqrt(np.mean(a*a,axis=0))
            peaks[name][str(end)]=dict(combined_peak_hz=float(freq[m][np.argmax(combined[m])]),
                per20s_peak_range=[min(v['peak_hz'] for v in ws),max(v['peak_hz'] for v in ws)],
                per20s_peak_median=float(np.median([v['peak_hz'] for v in ws])))
    # Peak position changes; no conversion to a physical natural frequency.
    out=dict(selected_working_point='R85_V35',comparisons_to_selected=comparisons,
             wheel_lag_sensitivity=delayed,observed_spectral_peaks=peaks,
             independent_replications_per_setting=1,
             uncertainty_interpretation='Observed interval sensitivity and reversal bias, not a 95% cross-run confidence interval.')
    (OUT/'design_feedback.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    for j,(name,x) in enumerate(records.items()):
        color=plt.rcParams['axes.prop_cycle'].by_key()['color'][j]
        vals=[v['low_q'] for v in x['window60']]
        mean=x['primary_low']['0.15-3']['rate_rad_s']
        axes[0].plot([min(vals),max(vals)],[name,name],lw=3,color=color)
        axes[0].plot(mean,name,'o',color=color)
        sens=x['sensitivity_low']['0.15-3']['rate_rad_s']
        axes[0].plot(sens,name,'x',color='black')
        for k,marker in [('primary','o'),('sensitivity','x')]:
            a=x[k+'_stats']['roll_rad']['std'];b=x[k+'_high']['bands']['20-200']['rms']['rate_rad_s']
            axes[1].plot(a,b,marker,color=color)
            if k=='sensitivity':axes[1].annotate(name,(a,b),xytext=(-65,-12) if name=='K96_V40' else (4,4),textcoords='offset points',fontsize=9)
    axes[0].set(xlabel='0.15-3 Hz gyro RMS (deg/s)',title='Line: observed 60 s range; dot: primary; x: 20-200 s')
    axes[1].set(xlabel='Demeaned roll std (deg)',ylabel='20-200 Hz gyro RMS (deg/s)',title='Lower-left is preferable; dot / x are the two windows')
    axes[1].margins(.14)
    for ax in axes:ax.grid(alpha=.25)
    fig.savefig(OUT/'decision.png',dpi=150);plt.close(fig)
    print(json.dumps(out,indent=2))


if __name__=='__main__':main()
