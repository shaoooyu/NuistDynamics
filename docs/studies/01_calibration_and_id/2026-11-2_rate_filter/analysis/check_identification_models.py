"""Prospective check of frozen models against LP8 data; never refit the pool.

The compatibility envelope is measured period scatter, not a confidence region.
The 1.0/1.5/2.0 sensitivity is reported together to avoid an arbitrary hard cull.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parent
OUT=BASE/'combined_20261103'


def predict(p,f,tuning):
    s=2j*np.pi*np.atleast_1d(f)[None,:]
    g,j,jw,tq,tw,alpha,tz,tp=[p[:,i,None] for i in range(8)]
    pq=s/((g-j*s*s)*(1+tq*s))
    pw=1/(jw*s*(1+tw*s))
    pt=pq/s*alpha*(1+tz*s)/(1+tp*s)
    z=np.exp(-s*.002)
    filt=.04789820313*(1+z)/(1-.90420359374*z)
    k=tuning['rate_kp']*tuning['roll_kp']
    w=k*tuning['speed_kp']
    den=1-k*pt-tuning['rate_kp']*filt*pq-w*pw
    return pq/den,pq


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    records=[]
    for source in ['identification_20261103','amplitude_20261103']:
        records.extend(json.loads((BASE/source/'summary.json').read_text())['records'])
    archive=np.load(ROOT/'docs/research/model_ensemble_20261102/model_members.npz')
    result=dict(method='Frozen strict/relaxed pools, exact digital LP8 on gyro branch, unchanged angle and absolute wheel feedback. No fitting.',
        caveat='Low-frequency nominal models omit observed high-frequency modes. Sampled frequency response does not prove sampled-data stability.',
        operator_confirmation='11 then 13 then 14: explicitly confirmed no contact or configuration changes. 15/16 supplied later; no additional exceptions reported.',
        compatibility_rule='For 1.6, 2.2, 3 Hz only: abs(predicted/observed-1) <= factor*max(relative_period_scatter,0.10), jointly over all five points (including repeats). Descriptive, not statistical.',
        pools={},period_checks=[],amplitude_pairs=[])
    for name in ['strict','relaxed']:
        p=archive[name];worst=np.zeros(len(p));enhanced_worst=np.zeros(len(p));points=[]
        for r in records:
            for q in r['fourier']['rate_rad_s']:
                f=q['frequency_hz']
                predicted,_=predict(p,f,r['tuning']);predicted=predicted[:,0]
                observed=(q['h_real']+1j*q['h_imag'])*np.pi/180
                error=abs(predicted/observed-1)
                radius=max(q['relative_period_scatter'],.10)
                if f>=1:
                    worst=np.maximum(worst,error/radius)
                    if r['name'] in ['A_lp8_p11','A_lp8_p15','A_lp8_p16']:
                        enhanced_worst=np.maximum(enhanced_worst,error/radius)
                points.append(dict(record=r['name'],frequency_hz=f,
                    predicted_gain_min_median_max=np.quantile(abs(predicted)*180/np.pi,[0,.5,1]).tolist(),
                    predicted_phase_min_median_max=np.quantile(np.angle(predicted,deg=True),[0,.5,1]).tolist(),
                    observed_gain=q['gain_abs'],observed_phase_deg=q['phase_deg'],
                    complex_relative_error_min_median_max=np.quantile(error,[0,.5,1]).tolist(),
                    scatter_radius=radius,within_one_scatter=int(sum(error<=radius))))
        result['pools'][name]=dict(total=len(p),points=points,
            joint_counts={str(factor):int(sum(worst<=factor)) for factor in [1.,1.5,2.]},
            enhanced_plus_3Hz_joint_counts={str(factor):int(sum(enhanced_worst<=factor)) for factor in [1.,1.5,2.]},
            tentative_indices_within_one_scatter=np.flatnonzero(worst<=1).tolist())
    for r in records:
        for q,u,w in zip(r['fourier']['rate_rad_s'],r['fourier']['torque_cmd_nm'],r['fourier']['wheel_rpm']):
            h=q['h_real']+1j*q['h_imag'];hu=u['h_real']+1j*u['h_imag']
            point=dict(record=r['name'],frequency_hz=q['frequency_hz'],
                q_coherent_peak_deg_s=q['coherent_output_peak'],q_period_rms_peak_deg_s=q['rms_period_output_peak'],
                q_period_peaks_deg_s=q['period_output_peak'],q_period_phase_deg=q['period_response_phase_deg'],
                q_period_consistency=q['repeat_consistency'],wheel_period_consistency=w['repeat_consistency'],
                tone_to_adjacent=q['tone_to_adjacent'],q_scatter_relative=q['relative_period_scatter'],
                apparent_Pq_magnitude_rad_s_per_nominal_Nm=abs(h/hu)*np.pi/180,
                apparent_Pq_phase_deg=float(np.angle(h/hu,deg=True)))
            result['period_checks'].append(point)
    by_profile={r['schedule']['profile']:r for r in records}
    for low,high,f in [(13,15,1.6),(14,16,2.2)]:
        pair=dict(low_profile=low,high_profile=high,frequency_hz=f,channels={})
        for key in ['rate_rad_s','roll_rad','wheel_rpm','torque_cmd_nm','iq_ma']:
            a=next(v for v in by_profile[low]['fourier'][key] if v['frequency_hz']==f)
            b=next(v for v in by_profile[high]['fourier'][key] if v['frequency_hz']==f)
            ha=a['h_real']+1j*a['h_imag'];hb=b['h_real']+1j*b['h_imag']
            pair['channels'][key]=dict(input_ratio=b['input_peak_nm']/a['input_peak_nm'],
                output_amplitude_ratio=b['coherent_output_peak']/a['coherent_output_peak'],
                normalized_gain_change_percent=100*(b['gain_abs']/a['gain_abs']-1),
                phase_change_deg=float(np.angle(hb/ha,deg=True)),
                complex_response_difference_relative=abs(hb/ha-1),
                low_gain=a['gain_abs'],high_gain=b['gain_abs'],
                low_consistency=a['repeat_consistency'],high_consistency=b['repeat_consistency'],
                low_tone_to_adjacent=a['tone_to_adjacent'],high_tone_to_adjacent=b['tone_to_adjacent'],
                low_scatter=a['relative_period_scatter'],high_scatter=b['relative_period_scatter'])
        result['amplitude_pairs'].append(pair)
    (OUT/'model_check.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    frequencies=np.array([.55,.7,1.6,2.2,3.])
    pred,_=predict(archive['relaxed'],frequencies,records[0]['tuning'])
    # Individual vertical ranges avoid suggesting interpolation through phase wrap.
    for ax,values in zip(axes,[abs(pred)*180/np.pi,np.angle(pred,deg=True)]):
        lo,med,hi=np.quantile(values,[0,.5,1],axis=0)
        ax.errorbar(frequencies,med,yerr=[med-lo,hi-med],fmt='s',color='gray',capsize=7,label='Frozen 524 models: min/median/max')
    for r,marker in zip(records,['o','^','D','v','*']):
        rows=r['fourier']['rate_rad_s'];f=[x['frequency_hz'] for x in rows]
        axes[0].plot(f,[x['gain_abs'] for x in rows],marker,ms=7,label=r['name'])
        axes[1].plot(f,[x['phase_deg'] for x in rows],marker,ms=7,label=r['name'])
    for ax,ylabel in zip(axes,['Raw gyro / injection (deg/s/Nm)','Phase relative to injection (deg)']):
        ax.set_xlabel('Hz');ax.set_ylabel(ylabel);ax.grid(alpha=.25);ax.legend(fontsize=8)
    axes[0].set_yscale('log');axes[1].set_ylim(-185,185)
    fig.suptitle('Frozen model predictions vs measured coherent means (period scatter in report)')
    fig.savefig(OUT/'model_check.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    for col,(low,high,f) in enumerate([(13,15,1.6),(14,16,2.2)]):
        for x,profile,color in [(0,low,'tab:blue'),(1,high,'tab:orange')]:
            row=next(v for v in by_profile[profile]['fourier']['rate_rad_s'] if v['frequency_hz']==f)
            gains=np.array(row['period_output_peak'])/np.array(row['period_input_peak_nm'])
            axes[0,col].scatter(x+np.linspace(-.1,.1,5),gains,color=color,s=26)
            axes[0,col].scatter(x,row['gain_abs'],color='black',marker='D',s=50)
            axes[1,col].scatter(x+np.linspace(-.1,.1,5),row['period_response_phase_deg'],color=color,s=26)
            axes[1,col].scatter(x,row['phase_deg'],color='black',marker='D',s=50)
        for ax in axes[:,col]:
            ax.set_xticks([0,1],[f'6 mNm (P{low})',f'9 mNm (P{high})']);ax.set_xlim(-.4,1.4);ax.grid(alpha=.25)
        axes[0,col].set_title(f'{f:g} Hz raw gyro response')
        axes[0,col].set_ylabel('Gain (deg/s/Nm)');axes[1,col].set_ylabel('Phase relative to injection (deg)')
    fig.suptitle('Each dot: one 20 s period; black diamond: coherent mean. Same A + LP8 gains.')
    fig.savefig(OUT/'amplitude_comparison.png',dpi=150);plt.close(fig)
    print(json.dumps({k:v['joint_counts'] for k,v in result['pools'].items()}))


if __name__=='__main__':main()
