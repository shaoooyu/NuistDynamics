"""Freeze profile 9 models, validate later records, and retain period scatter.

Run after tools/analyze_identification.py has populated this directory.
No controller selection or physical COM calibration is performed.
"""
from pathlib import Path
import importlib.util
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('models', OUT.parent/'qualify_models.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
records = json.loads((OUT/'summary.json').read_text())['records']
by_name = {r['name']: r for r in records}
labels = {'profile_005':'5', 'profile_007':'7', 'profile_008':'8',
          'profile_009':'A1 (9)', 'profile_010':'10', 'profile_009_B1':'B1',
          'profile_009_A2':'A2', 'profile_009_B1-2':'B1-2'}
train = m.data(by_name['profile_009'])
bm = m.body_fit(train, train['f'] >= .3)
wm = m.wheel_fit(train, train['f'] >= .45)
train_t=by_name['profile_009']['tuning']
train_k=train_t['rate_kp']*train_t['roll_kp']
train_w=train_k*train_t['speed_kp']
results = {'training_record':'profile_009', 'frozen_body':bm, 'frozen_wheel':wm,
           'metric':'Equal-weight RMS relative complex frequency-point error; not time-series accuracy or a confidence bound.',
           'records':[]}

for r in records:
    d = m.data(r)
    body = m.body_fit(d, d['f'] >= .3)
    wheel = m.wheel_fit(d, d['f'] >= .45)
    t = r['tuning']; k = t['rate_kp']*t['roll_kp']; wgain = k*t['speed_kp']
    pq = m.body_predict(bm, d['w']); pw = m.wheel_predict(wm, d['w'])
    ideal_hq = pq/(1-k*pq/(1j*d['w'])-t['rate_kp']*pq-wgain*pw)
    # A separate test freezes the measured full observation chain from A1.
    # H_new = H_old/(1 - delta_C*H_old); training recovery is an identity.
    empirical_hq = train['H_q']/(1-(k-train_k)*train['H_theta']
                        -(t['rate_kp']-train_t['rate_kp'])*train['H_q']
                        -(wgain-train_w)*train['P_wheel']*train['H_torque'])
    assert np.allclose(abs(empirical_hq/train['H_q']),
                       m.retune(by_name['profile_009'],t['rate_kp'],t['roll_kp'],t['speed_kp']),
                       rtol=1e-12,atol=1e-12)
    closure = d['H_torque']-(1+k*d['H_theta']+t['rate_kp']*d['H_q']
                            +wgain*d['P_wheel']*d['H_torque'])
    item = dict(name=r['name'], label=labels[r['name']], body=body, wheel=wheel,
        body_period_fits=[m.body_fit(m.data(r,p),d['f']>=.3) for p in range(r['schedule']['analyzed_periods'])],
        frozen_body_error=m.error(pq,d['P_q'],d['f']>=.3),
        frozen_wheel_error=m.error(pw,d['P_wheel'],d['f']>=.45),
        frozen_ideal_closed_loop_error=m.error(ideal_hq,d['H_q'],d['f']>=.3),
        frozen_empirical_closed_loop_error=m.error(empirical_hq,d['H_q'],d['f']>=.3),
        controller_identity_max_error=float(np.max(abs(closure))),
        low_input_torque_consistency=[v['repeat_consistency'] for v in r['fourier']['torque_cmd_nm']],
        points=[])
    for i,f in enumerate(d['f']):
        q=r['fourier']['rate_rad_s'][i]
        item['points'].append(dict(frequency_hz=float(f), gain=q['gain_abs'], phase_deg=q['phase_deg'],
            repeat_consistency=q['repeat_consistency'], adjacent_ratio=q['tone_to_adjacent'],
            trend_sensitivity=q['trend_sensitivity_relative'], coherent_peak_deg_s=q['coherent_output_peak'],
            rms_period_peak_deg_s=q['rms_period_output_peak'],
            coherent_to_period_rms=q['coherent_output_peak']/q['rms_period_output_peak'],
            phase_difference_from_A1_deg=float(np.angle(d['H_q'][i]/train['H_q'][i],deg=True)),
            frozen_ideal_complex_error=float(abs((ideal_hq[i]-d['H_q'][i])/d['H_q'][i])),
            frozen_empirical_complex_error=float(abs((empirical_hq[i]-d['H_q'][i])/d['H_q'][i]))))
    results['records'].append(item)

# Verify that the retained A/B motion metrics use the same audited Fourier data.
aba = json.loads((OUT.parent/'aba_speed/comparison.json').read_text())
for r in aba['records']:
    fresh=by_name[r['name']]['fourier']['rate_rad_s'][3]
    assert abs(fresh['coherent_output_peak']-r['response_0_55']['coherent_peak_deg_s']) < 1e-12
results['aba_motion_metrics'] = aba['records']

# Synthetic recovery check for the reused parameter fits and complex errors.
freq=train['f']; omega=train['w']
synthetic_body={'G_nm_per_rad':60.,'J_kg_m2':3.4,'delay_s':.012}
synthetic_wheel={'J_command_equivalent_kg_m2':.0086,'delay_s':.018}
syn={'f':freq,'w':omega,'P_q':m.body_predict(synthetic_body,omega),
     'P_wheel':m.wheel_predict(synthetic_wheel,omega)}
sb=m.body_fit(syn,freq>=.3); sw=m.wheel_fit(syn,freq>=.45)
for key in synthetic_body: assert abs(sb[key]-synthetic_body[key]) < 1e-10
for key in synthetic_wheel: assert abs(sw[key]-synthetic_wheel[key]) < 1e-10
assert m.error(syn['P_q'],syn['P_q'],freq>=.3)['relative_complex_rms']==0
results['synthetic_parameter_recovery_passed']=True
(OUT/'model_review.json').write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf-8')

strong=[r for r in results['records'] if r['name'] not in ['profile_005','profile_007','profile_008']]
fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
for r in strong:
    xs=[p['frequency_hz'] for p in r['points']]
    axes[0,0].semilogx(xs,[p['gain'] for p in r['points']],'o-',label=r['label'])
    axes[0,1].semilogx(xs,[p['repeat_consistency'] for p in r['points']],'o-')
axes[0,0].set_ylabel('Rate gain ((deg/s)/Nm)'); axes[0,0].legend(fontsize=8)
axes[0,1].set_ylabel('Repeat consistency (3 periods)'); axes[0,1].set_ylim(0,1.03)
ix=np.arange(len(strong))
axes[1,0].bar(ix-.18,[100*r['frozen_wheel_error']['relative_complex_rms'] for r in strong],.36,label='Wheel, 0.45-3 Hz')
axes[1,0].bar(ix+.18,[100*r['frozen_body_error']['relative_complex_rms'] for r in strong],.36,label='Body, 0.3-3 Hz')
axes[1,0].set_ylabel('Frozen A1 component error (%)'); axes[1,0].legend(fontsize=8)
axes[1,1].bar(ix-.18,[100*r['frozen_ideal_closed_loop_error']['relative_complex_rms'] for r in strong],.36,label='Ideal attitude model')
axes[1,1].bar(ix+.18,[100*r['frozen_empirical_closed_loop_error']['relative_complex_rms'] for r in strong],.36,label='Measured full chain')
axes[1,1].set_ylabel('Frozen A1 closed-loop error (%)'); axes[1,1].legend(fontsize=8)
for ax in axes[1]: ax.set_xticks(ix,[r['label'] for r in strong])
for ax in axes[0]: ax.set_xlabel('Frequency (Hz)')
for ax in axes.flat: ax.grid(alpha=.2,axis='y')
fig.suptitle('Existing records: component agreement does not establish closed-loop predictability')
fig.savefig(OUT/'model_validation.png',dpi=145);plt.close(fig)

for r in results['records']:
    print(r['label'], 'Je',round(r['wheel']['J_command_equivalent_kg_m2'],7),
          'Tw_ms',round(1000*r['wheel']['delay_s'],2),
          'J/G',round(r['body']['J_kg_m2'],3),round(r['body']['G_nm_per_rad'],2),
          'frozen errors wheel/body/ideal/empirical',
          [round(100*r[key]['relative_complex_rms'],2) for key in
           ['frozen_wheel_error','frozen_body_error','frozen_ideal_closed_loop_error','frozen_empirical_closed_loop_error']])
    for p in r['points']:
        if p['frequency_hz'] in [.55,.7,3.]:
            print(' ',p['frequency_hz'],'gain',round(p['gain'],3),'phase',round(p['phase_deg'],1),
                  'consistency',round(p['repeat_consistency'],3),'adjacent',round(p['adjacent_ratio'],2),
                  'phase_delta_A1',round(p['phase_difference_from_A1_deg'],1))
