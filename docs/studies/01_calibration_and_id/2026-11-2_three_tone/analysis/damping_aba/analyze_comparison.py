"""Audit the held-out rate-gain A/B/A experiment without deleting periods.

Uses actual gains (including rounded roll P) and frozen pre-test predictions.
High-frequency episodes are measured, not diagnosed or attributed to a gain.
"""
from pathlib import Path
import importlib.util
import io
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[3]
RAW=OUT.parents[1]/'raw'
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module
audit=load('audit',ROOT/'tools/analyze_identification.py')
models=load('models',ROOT/'experiments/2026-11-1_multisine/analysis/qualify_models.py')
records=json.loads((OUT/'summary.json').read_text())['records']
assert [r['name'] for r in records]==['profile_011','profile_011_B','profile_011_A']
prior=json.loads((OUT.parent/'summary.json').read_text())['records']
labels=['A0','B','A return']
result={'primary_window_s':[30,130],
        'user_note':'B then restored A; user confirms no contact and unchanged hardware. Earlier A0 had steering touched before Enter.',
        'records':[],'predictions':[],'comparisons':[],
        'caveat':'One B recording, differing wheel direction/workpoint, and a high-frequency episode. Periods are not independent experimental replicates.'}

def phasors(r,period=None):
    return models.data(r,period)

def predict(source,target):
    s=source['tuning'];t=target['tuning'];d=phasors(source)
    k=s['rate_kp']*s['roll_kp'];kn=t['rate_kp']*t['roll_kp']
    delta=((kn-k)*d['H_theta']+(t['rate_kp']-s['rate_kp'])*d['H_q']
           +(kn*t['speed_kp']-k*s['speed_kp'])*d['P_wheel']*d['H_torque'])
    h=d['H_q']/(1-delta)
    assert np.allclose(abs(h/d['H_q']),models.retune(source,t['rate_kp'],t['roll_kp'],t['speed_kp']),rtol=1e-12)
    return h

for label,r in zip(labels,records):
    lines=(RAW/(r['name']+'.csv')).read_text(encoding='utf-8-sig').splitlines()
    cols=next(v for v in lines if v.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(v for v in lines if v and v[0].isdigit())),delimiter=',')
    d=dict(zip(cols,a.T));t=d['ident_tick']*.002
    valid=(d['run_id']>0)&(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
    steady=valid&(d['ident_phase']==3)&(t>=30)&(t<130)
    keys=['roll_rad','rate_rad_s','wheel_rpm','torque_cmd_nm']
    scale=np.array([180/np.pi,180/np.pi,1,1])
    y=np.column_stack([d[k] for k in keys])*scale
    bands=[]
    for start in [30,50,70,90,110]:
        mask=steady&(t>=start)&(t<start+20)
        coefs=audit.fourier_fit(t[mask],y[mask])
        rms=np.sqrt(np.sum(abs(coefs[3:60])**2,axis=0)/2)
        bands.append(dict(start_s=start,low_band_rms=dict(zip(keys,map(float,rms))),
             mean_rpm=float(d['wheel_rpm'][mask].mean()),
             high_band=audit.high_band(d,mask)))
    low=np.sqrt(np.mean([[b['low_band_rms'][k]**2 for k in keys] for b in bands],axis=0))
    tg=r['tuning'];k=tg['rate_kp']*tg['roll_kp']
    item=dict(name=r['name'],label=label,K=k,R=tg['rate_kp'],W=k*tg['speed_kp'],
         low_band_rms=dict(zip(keys,map(float,low))),bands=bands,
         high_band=audit.high_band(d,steady),
         steady_mean_rpm=float(d['wheel_rpm'][steady].mean()),
         steady_mean_roll_deg=float(d['roll_rad'][steady].mean()*180/np.pi),
         steady_mean_vbus_v=float(d['vbus_mv'][steady].mean()/1000),
         baseline_to_recovery_rpm=r['intervals'][-1]['metrics']['wheel_rpm']['mean']-r['intervals'][0]['metrics']['wheel_rpm']['mean'],
         frequencies=r['fourier']['rate_rad_s'])
    result['records'].append(item)

for source in [prior[0],prior[1],records[2]]:
    target=records[1];h=predict(source,target);observed=phasors(target)['H_q']
    result['predictions'].append(dict(source=source['name'],target=target['name'],
        role='post-test reference' if source['name'].endswith('_A') else 'pre-test reference',
        frequencies_hz=phasors(target)['f'].tolist(),
        predicted_gain_deg_s_nm=(abs(h)*180/np.pi).tolist(),
        predicted_phase_deg=np.angle(h,deg=True).tolist(),
        observed_over_predicted_gain=(abs(observed)/abs(h)).tolist(),
        observed_minus_predicted_phase_deg=np.angle(observed/h,deg=True).tolist(),
        relative_complex_error=abs((h-observed)/observed).tolist()))

for source,target in [(records[0],records[1]),(records[2],records[1]),(records[0],records[2])]:
    hs=phasors(source)['H_q'];ht=phasors(target)['H_q']
    result['comparisons'].append(dict(source=source['name'],target=target['name'],
        gain_ratio=(abs(ht)/abs(hs)).tolist(),phase_difference_deg=np.angle(ht/hs,deg=True).tolist()))

fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
x=np.arange(3);colors=['#2879ab','#d77b26','#4c9482']
for j,f in enumerate([.55,.7]):
    ax=axes[0,j]
    for i,r in enumerate(records):
        p=r['fourier']['rate_rad_s'][j]
        ax.scatter([i]*5,p['period_output_peak'],color=colors[i],s=28)
        ax.plot([i-.18,i+.18],[p['coherent_output_peak']]*2,color='black',lw=2)
    # Predictions fixed before the experiment; actual target gains used.
    preds=[p['predicted_gain_deg_s_nm'][j]*records[1]['fourier']['applied_nm'][j]['input_peak_nm'] for p in result['predictions'][:2]]
    ax.hlines(preds,.7,1.3,color='purple',linestyle='--',label='Pre-test predictions')
    ax.set_title(f'{f} Hz');ax.set_ylabel('Rate peak (deg/s)');ax.legend(fontsize=8)
axes[1,0].bar(x,[r['low_band_rms']['rate_rad_s'] for r in result['records']],color=colors)
axes[1,0].set_ylabel('0.2-3 Hz rate RMS (deg/s)')
for i,r in enumerate(result['records']):
    axes[1,0].scatter([i]*5,[b['low_band_rms']['rate_rad_s'] for b in r['bands']],s=18,color='black')
    axes[1,1].plot([b['start_s']+10 for b in r['bands']],
                   [b['high_band']['rate_rms_20_200_deg_s'] for b in r['bands']],'o-',color=colors[i],label=r['label'])
axes[1,1].set_xlabel('Period midpoint after Enter (s)')
axes[1,1].set_ylabel('20-200 Hz rate RMS (deg/s)');axes[1,1].legend()
for ax in [axes[0,0],axes[0,1],axes[1,0]]: ax.set_xticks(x,labels)
for ax in axes.flat:ax.grid(alpha=.2,axis='y')
fig.suptitle('Damping experiment: retain all periods; separate low-frequency response and high-frequency episode')
fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
(OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
for r in result['records']:
    print(r['label'],'K/R/W',r['K'],r['R'],r['W'],'rpm',r['steady_mean_rpm'],'V',r['steady_mean_vbus_v'])
    print('low',r['low_band_rms'],'high',r['high_band'],'drift',r['baseline_to_recovery_rpm'])
print('predictions',json.dumps(result['predictions'],indent=2))
print('comparisons',json.dumps(result['comparisons'],indent=2))
