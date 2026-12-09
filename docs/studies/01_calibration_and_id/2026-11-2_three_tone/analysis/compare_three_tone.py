"""Compare audited three-tone records with frozen legacy models.

Input: summary.json from tools/analyze_identification.py.
Raw files are only read. Candidate ratios are conditional, not validated tuning.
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
OLD=OUT.parents[1]/'2026-11-1_multisine'/'analysis'
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module
m=load('models',OLD/'qualify_models.py')
audit=load('audit',OUT.parents[2]/'tools'/'analyze_identification.py')
new=json.loads((OUT/'summary.json').read_text())['records']
old=json.loads((OLD/'existing_data_review'/'summary.json').read_text())['records']
legacy=json.loads((OLD/'existing_data_review'/'model_review.json').read_text())
old_map={r['name']:r for r in old}
freq=np.array([.55,.7,3.]); omega=2*np.pi*freq
mask=np.ones(3,dtype=bool)
result={'user_note':'11 touched steering/head before Enter to bring reported roll near zero; no further contact. 12 no contact. Hardware/IMU unchanged per user.',
        'window_s':[30,130],'records':[],'cross_validation':[],
        'caveat':'Only three excited frequencies; period ranges are descriptive, not confidence bounds. Closed-loop ratios are not independently calibrated mechanics.'}

for r in new:
    d=m.data(r); assert np.allclose(d['f'],freq)
    lines=(OUT.parent/'raw'/(r['name']+'.csv')).read_text(encoding='utf-8-sig').splitlines()
    cols=next(x for x in lines if x.startswith('tick,')).split(',')
    arr=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
    raw=dict(zip(cols,arr.T));t=raw['ident_tick']*.002
    valid=(raw['run_id']>0)&(raw['mode']==2)&(raw['faults']==0)&((raw['flags'].astype(int)&159)==159)
    steady=valid&(raw['ident_phase']==3)&(t>=30)&(t<130)
    bands=[]; input_rms=[]; band_powers=[]; sparse=[]
    for start in r['schedule']['period_starts_s']:
        ix=steady&(t>=start)&(t<start+20)
        ys=np.column_stack([raw[k][ix]*scale for k,scale in
                           [('rate_rad_s',180/np.pi),('wheel_rpm',1),('torque_cmd_nm',1)]])
        coef=audit.fourier_fit(t[ix],ys)
        phase=2*np.pi*(t[ix,None]-10)*freq
        design=np.column_stack([np.ones(ix.sum()),(t[ix]-t[ix].mean())/20,np.cos(phase),np.sin(phase)])
        beta=np.linalg.lstsq(design,np.column_stack([raw['applied_nm'][ix],ys[:,0]]),rcond=None)[0]
        sparse.append(beta[2:5]-1j*beta[5:8])
        bins=(np.arange(1,101)>=4)&(np.arange(1,101)<=60)
        powers=abs(coef[bins])**2/2
        bands.append(np.sqrt(powers.sum(axis=0)))
        band_powers.append(float(np.sum(abs(coef[np.array([11,14,60])-1,0])**2/2)))
        input_rms.append(float(np.sqrt(np.mean(raw['applied_nm'][ix]**2))))
    motion=np.sqrt(np.mean(np.array(bands)**2,axis=0))
    b=m.body_fit(d,mask); w=m.wheel_fit(d,mask)
    pb=[m.body_fit(m.data(r,p),mask) for p in range(5)]
    pw=[m.wheel_fit(m.data(r,p),mask) for p in range(5)]
    old_b=m.body_predict(legacy['frozen_body'],omega)
    old_w=m.wheel_predict(legacy['frozen_wheel'],omega)
    tt=r['tuning']; k=tt['rate_kp']*tt['roll_kp']; wg=k*tt['speed_kp']
    frozen_hq=old_b/(1-k*old_b/(1j*omega)-tt['rate_kp']*old_b-wg*old_w)
    sparse=np.array(sparse)
    hs=np.sum(sparse[:,:,1]*np.conj(sparse[:,:,0]),axis=0)/np.sum(abs(sparse[:,:,0])**2,axis=0)
    item={'name':r['name'],'body_fit_three_points':b,'wheel_fit_three_points':w,
          'body_period_fits':pb,'wheel_period_fits':pw,
          'steady_mean_rpm':float(raw['wheel_rpm'][steady].mean()),
          'steady_mean_roll_deg':float(raw['roll_rad'][steady].mean()*180/np.pi),
          'steady_input_rms_nm':float(np.mean(input_rms)),
          'low_band_rms':dict(zip(['rate_deg_s','wheel_rpm','torque_nm'],map(float,motion))),
          'rate_energy_fraction_at_three_tones':float(np.mean(band_powers)/motion[0]**2),
          'baseline_recovery_rpm_delta':r['intervals'][-1]['metrics']['wheel_rpm']['mean']-r['intervals'][0]['metrics']['wheel_rpm']['mean'],
          'old_body_error':m.error(old_b,d['P_q'],mask),
          'old_wheel_error':m.error(old_w,d['P_wheel'],mask),
          'old_ideal_closed_loop_error':m.error(frozen_hq,d['H_q'],mask),
          'sparse_vs_full_fourier_relative_difference':abs(hs/(d['H_q']*180/np.pi)-1).tolist(),
          'points':[], 'conditional_candidates':[]}
    for i,f in enumerate(freq):
        q=r['fourier']['rate_rad_s'][i]
        item['points'].append({'frequency_hz':float(f),
              'q_gain':q['gain_abs'],'q_phase_deg':q['phase_deg'],
              'q_consistency':q['repeat_consistency'],'q_adjacent_ratio':q['tone_to_adjacent'],
              'Pq_gain_rad_s_per_nm':float(abs(d['P_q'][i])),
              'Pq_phase_deg':float(np.angle(d['P_q'][i],deg=True)),
              'Pwheel_gain_rad_s_per_nm':float(abs(d['P_wheel'][i])),
              'Pwheel_phase_deg':float(np.angle(d['P_wheel'][i],deg=True)),
              'iq_proxy_gain':float(abs(d['P_iq'][i])),
              'wheel_J_per_frequency':float(1/(omega[i]*abs(d['P_wheel'][i]))),
              'old_body_error':float(abs(old_b[i]/d['P_q'][i]-1)),
              'old_wheel_error':float(abs(old_w[i]/d['P_wheel'][i]-1))})
    # Decouple damping exploration from the nested controller's angle stiffness.
    for rate in [9.5,10.]:
        roll=k/rate
        ratio=m.retune(r,rate,roll,tt['speed_kp'])
        periods=np.array([m.retune(r,rate,roll,tt['speed_kp'],p) for p in range(5)])
        # With K and W fixed, only delta_R remains. Verify the simplification.
        assert np.allclose(ratio,1/abs(1-(rate-tt['rate_kp'])*d['H_q']),rtol=1e-12)
        item['conditional_candidates'].append(dict(rate_p=rate,roll_p=roll,speed_p=tt['speed_kp'],
             gain_ratio=ratio.tolist(),period_ratio_min=periods.min(axis=0).tolist(),
             period_ratio_max=periods.max(axis=0).tolist()))
    result['records'].append(item)

for a,b in [(new[0],new[1]),(new[1],new[0])]:
    da,db=m.data(a),m.data(b)
    body=m.body_fit(da,mask); wheel=m.wheel_fit(da,mask)
    result['cross_validation'].append(dict(train=a['name'],test=b['name'],
        body=m.error(m.body_predict(body,omega),db['P_q'],mask),
        wheel=m.error(m.wheel_predict(wheel,omega),db['P_wheel'],mask),
        measured_q_complex_error=m.error(da['H_q'],db['H_q'],mask),
        q_gain_ratio=(abs(db['H_q'])/abs(da['H_q'])).tolist(),
        q_phase_difference_deg=np.angle(db['H_q']/da['H_q'],deg=True).tolist(),
        q_point_complex_error=abs(da['H_q']/db['H_q']-1).tolist()))

fig,axes=plt.subplots(2,3,figsize=(13,7.5),layout='constrained')
selected=[old_map[x] for x in ['profile_009','profile_010','profile_009_A2']]+new
names=['9 (A1)','10','9 (A2)','11','12']
for j,f in enumerate(freq):
    for x,r in enumerate(selected):
        row=next(v for v in r['fourier']['rate_rad_s'] if v['frequency_hz']==f)
        amps=np.array(row['period_output_peak'])/np.array(row['period_input_peak_nm'])
        phases=np.angle(np.array(row['period_h_real'])+1j*np.array(row['period_h_imag']),deg=True)
        # Display circular phase centered on the record mean to avoid wrap artifacts.
        phases=row['phase_deg']+(phases-row['phase_deg']+180)%360-180
        if f==.55:
            phases=(phases+180)%360-180
            phases[phases>0]-=360
        color='#2679ad' if x<3 else '#ce6b22'
        axes[0,j].scatter(np.full(len(amps),x),amps,s=18,color=color,alpha=.7)
        axes[0,j].plot([x-.18,x+.18],[row['gain_abs']]*2,'k-',lw=2)
        phase=row['phase_deg'];phase=phase-360 if f==.55 and phase>0 else phase
        axes[1,j].scatter(np.full(len(phases),x),phases,s=18,color=color,alpha=.7)
        axes[1,j].plot([x-.18,x+.18],[phase]*2,'k-',lw=2)
    axes[0,j].set_title(f'{f:g} Hz')
    for ax in axes[:,j]:ax.set_xticks(range(5),names);ax.grid(axis='y',alpha=.25)
axes[0,0].set_ylabel('Rate / injection gain ((deg/s)/Nm)')
axes[1,0].set_ylabel('Response phase (deg)')
fig.suptitle('Period estimates (dots) and coherent estimates (bars); input-normalized comparison')
fig.savefig(OUT/'old_new_comparison.png',dpi=150);plt.close(fig)

(OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
print(json.dumps(result,indent=2))
