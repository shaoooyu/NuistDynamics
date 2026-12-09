"""Repeated B runs; classify by recorded gains, never by filename.

All five predetermined periods are retained. High-frequency diagnosis is deferred.
Historical audited metrics are reused, new raw files are read without alteration.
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
new=json.loads((OUT/'summary.json').read_text())['records']
historical=json.loads((OUT.parent/'damping_aba/summary.json').read_text())['records']
old_metrics=json.loads((OUT.parent/'damping_aba/comparison.json').read_text())['records']
phase_records=json.loads((OUT.parent/'summary.json').read_text())['records']
records=historical+new
labels=['A0','B1','A return','B2','B2-2','B3','A2-2']
groups=[]
for r in records:
    t=r['tuning']
    assert all(t[f'{loop}_{term}']==0 for loop in ['rate','roll','speed'] for term in ['ki','kd'])
    assert abs(t['speed_kp']-5e-5)<1e-9 and r['schedule']['profile']==11
    if abs(t['rate_kp']-9)<1e-6 and abs(t['roll_kp']-11.56)<1e-5:
        groups.append('A')
    elif abs(t['rate_kp']-9.5)<1e-6 and abs(t['roll_kp']-10.952)<1e-5:
        groups.append('B')
    else: raise ValueError('Unexpected tuning: inspect rather than infer group')
assert groups==['A','B','A','B','B','B','A']
result={'method':'Actual-time harmonic regression, fixed 30-130 s, all five 20 s periods retained. Group determined from metadata.',
        'user_note':'Original A2 was B; renamed all raw companions to B3 with hashes verified. A2-2 is newly confirmed A by metadata. High-frequency diagnosis deferred. Contact status for the latest runs was not explicitly confirmed.',
        'records':old_metrics,'predictions':[], 'group_descriptive':{},'comparisons_to_return_A':[],
        'comparisons_to_latest_A':[]}

for r in new:
    lines=(RAW/(r['name']+'.csv')).read_text(encoding='utf-8-sig').splitlines()
    cols=next(v for v in lines if v.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(v for v in lines if v and v[0].isdigit())),delimiter=',')
    d=dict(zip(cols,a.T));t=d['ident_tick']*.002
    valid=(d['run_id']>0)&(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
    steady=valid&(d['ident_phase']==3)&(t>=30)&(t<130)
    keys=['roll_rad','rate_rad_s','wheel_rpm','torque_cmd_nm']
    scales=np.array([180/np.pi,180/np.pi,1,1]);y=np.column_stack([d[k] for k in keys])*scales
    bands=[];sparse=[]
    for start in [30,50,70,90,110]:
        mask=steady&(t>=start)&(t<start+20)
        c=audit.fourier_fit(t[mask],y[mask])
        low=np.sqrt(np.sum(abs(c[3:60])**2,axis=0)/2)
        bands.append(dict(start_s=start,low_band_rms=dict(zip(keys,map(float,low))),
             mean_rpm=float(d['wheel_rpm'][mask].mean()),high_band=audit.high_band(d,mask)))
        phase=2*np.pi*(t[mask,None]-10)*np.array([.55,.7,3.])
        x=np.column_stack([np.ones(mask.sum()),(t[mask]-t[mask].mean())/20,np.cos(phase),np.sin(phase)])
        beta=np.linalg.lstsq(x,np.column_stack([d['applied_nm'][mask],y[mask,1]]),rcond=None)[0]
        sparse.append(beta[2:5]-1j*beta[5:8])
    low=np.sqrt(np.mean([[b['low_band_rms'][k]**2 for k in keys] for b in bands],axis=0))
    sparse=np.array(sparse)
    hs=np.sum(sparse[:,:,1]*np.conj(sparse[:,:,0]),axis=0)/np.sum(abs(sparse[:,:,0])**2,axis=0)
    h=models.data(r)['H_q']*180/np.pi
    tt=r['tuning'];k=tt['rate_kp']*tt['roll_kp']
    result['records'].append(dict(name=r['name'],K=k,R=tt['rate_kp'],W=k*tt['speed_kp'],
        low_band_rms=dict(zip(keys,map(float,low))),bands=bands,
        high_band=audit.high_band(d,steady),
        steady_mean_rpm=float(d['wheel_rpm'][steady].mean()),
        steady_mean_roll_deg=float(d['roll_rad'][steady].mean()*180/np.pi),
        steady_mean_vbus_v=float(d['vbus_mv'][steady].mean()/1000),
        baseline_to_recovery_rpm=r['intervals'][-1]['metrics']['wheel_rpm']['mean']-r['intervals'][0]['metrics']['wheel_rpm']['mean'],
        sparse_vs_full_relative_error=abs(hs/h-1).tolist(),frequencies=r['fourier']['rate_rad_s']))

for label,group,item,r in zip(labels,groups,result['records'],records):
    assert item['name']==r['name']
    item['label']=label;item['actual_group']=group
    tone_power=sum(np.mean(np.square(p['period_output_peak']))/2 for p in item['frequencies'])
    total_power=item['low_band_rms']['rate_rad_s']**2
    assert tone_power<=total_power+1e-10
    item['three_tone_rate_rms_deg_s']=float(np.sqrt(tone_power))
    item['other_low_frequency_rate_rms_deg_s']=float(np.sqrt(max(0,total_power-tone_power)))
    item['three_tone_energy_fraction']=float(tone_power/total_power)
    if group=='B':
        ref=result['records'][2]
        result['comparisons_to_return_A'].append(dict(name=item['name'],
            gain_ratio=[v['gain_abs']/a['gain_abs'] for v,a in zip(item['frequencies'],ref['frequencies'])],
            low_band_ratio={k:item['low_band_rms'][k]/ref['low_band_rms'][k] for k in ref['low_band_rms']}))

for item in result['records']:
    if item['actual_group']=='B':
        ref=result['records'][-1]
        result['comparisons_to_latest_A'].append(dict(name=item['name'],
            gain_ratio=[v['gain_abs']/a['gain_abs'] for v,a in zip(item['frequencies'],ref['frequencies'])],
            low_band_ratio={k:item['low_band_rms'][k]/ref['low_band_rms'][k] for k in ref['low_band_rms']}))

for source in [phase_records[0],phase_records[1],historical[2]]:
    s=source['tuning'];k=s['rate_kp']*s['roll_kp'];d=models.data(source)
    for target in [historical[1]]+[r for r in new if r['tuning']['rate_kp']==9.5]:
        tt=target['tuning'];kn=tt['rate_kp']*tt['roll_kp']
        delta=((kn-k)*d['H_theta']+(tt['rate_kp']-s['rate_kp'])*d['H_q']
               +(kn*tt['speed_kp']-k*s['speed_kp'])*d['P_wheel']*d['H_torque'])
        predicted=d['H_q']/(1-delta);observed=models.data(target)['H_q']
        assert np.allclose(abs(predicted/d['H_q']),models.retune(source,tt['rate_kp'],tt['roll_kp'],tt['speed_kp']),rtol=1e-12)
        result['predictions'].append(dict(source=source['name'],target=target['name'],
            predicted_gain=(abs(predicted)*180/np.pi).tolist(),
            measured_over_predicted_gain=(abs(observed)/abs(predicted)).tolist(),
            phase_error_deg=np.angle(observed/predicted,deg=True).tolist(),
            relative_complex_error=abs((predicted-observed)/observed).tolist()))

for group in ['A','B']:
    subset=[r for r in result['records'] if r['actual_group']==group]
    gain=np.array([[v['gain_abs'] for v in r['frequencies']] for r in subset])
    result['group_descriptive'][group]=dict(record_count=len(subset),gain_mean=gain.mean(axis=0).tolist(),
         gain_min=gain.min(axis=0).tolist(),gain_max=gain.max(axis=0).tolist(),
         warning='Record-weighted description only, no confidence interval or causal estimate; A0 workpoint differed.')

recent_a=[r for r in result['records'] if r['name'] in ['profile_011_A','profile_011_A2-2']]
all_b=[r for r in result['records'] if r['actual_group']=='B']
result['recent_A_vs_B_descriptive']={}
for label,subset in [('recent_A',recent_a),('all_B',all_b)]:
    result['recent_A_vs_B_descriptive'][label]=dict(names=[r['name'] for r in subset],
        coherent_peaks_mean=[float(np.mean([r['frequencies'][i]['coherent_output_peak'] for r in subset])) for i in range(3)],
        rate_low_rms_mean=float(np.mean([r['low_band_rms']['rate_rad_s'] for r in subset])))

fig,axes=plt.subplots(2,2,figsize=(13,8),layout='constrained')
x=np.arange(len(records));colors=['#237ba7' if g=='A' else '#cb762d' for g in groups]
for j in [0,1]:
    for i,r in enumerate(records):
        p=r['fourier']['rate_rad_s'][j]
        axes[0,j].scatter([i]*5,p['period_output_peak'],s=22,color=colors[i])
        axes[0,j].plot([i-.2,i+.2],[p['coherent_output_peak']]*2,'k-',lw=2)
    axes[0,j].set_title(f'{[.55,.7][j]} Hz');axes[0,j].set_ylabel('Rate peak (deg/s)')
axes[1,0].bar(x,[r['low_band_rms']['rate_rad_s'] for r in result['records']],color=colors)
axes[1,0].set_ylabel('0.2-3 Hz rate RMS (deg/s)')
for i,r in enumerate(result['records']):
    axes[1,0].scatter([i]*5,[b['low_band_rms']['rate_rad_s'] for b in r['bands']],color='black',s=14)
    axes[1,1].plot([b['start_s']+10 for b in r['bands']],[b['mean_rpm'] for b in r['bands']],'o-',label=labels[i])
axes[1,1].set_ylabel('Period mean wheel speed (rpm)');axes[1,1].set_xlabel('Period midpoint (s)');axes[1,1].legend(fontsize=8)
for ax in [axes[0,0],axes[0,1],axes[1,0]]:ax.set_xticks(x,labels,rotation=18)
for ax in axes.flat:ax.grid(alpha=.2)
fig.suptitle('Repeated B settings and restored A: B3 was previously named A2')
fig.savefig(OUT/'low_frequency_comparison.png',dpi=145);plt.close(fig)

(OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
for r in result['records']:
    print(r['label'],r['actual_group'],'low',r['low_band_rms'],'rpm',r['steady_mean_rpm'],'V',r['steady_mean_vbus_v'],
          'drift',r['baseline_to_recovery_rpm'],'HF',r['high_band']['rate_rms_20_200_deg_s'])
    print(' tone/other RMS',r['three_tone_rate_rms_deg_s'],r['other_low_frequency_rate_rms_deg_s'])
    if 'sparse_vs_full_relative_error' in r:print(' sparse sensitivity',r['sparse_vs_full_relative_error'])
print('vs restored A',json.dumps(result['comparisons_to_return_A']))
print('vs latest A2-2',json.dumps(result['comparisons_to_latest_A']))
print('descriptive',json.dumps(result['group_descriptive']))
print('predictions',json.dumps(result['predictions']))
