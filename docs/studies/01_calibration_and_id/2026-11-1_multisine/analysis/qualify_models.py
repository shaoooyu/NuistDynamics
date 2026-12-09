"""Qualify exploratory command-to-wheel/body models on independent profiles.

Uses injected command as the external reference. Ratio estimates are fragile
when the reference-correlated total command is weak. No physical calibration,
confidence interval or controller optimum is claimed by this script.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent

def transfer(record, channel, period=None):
    values = record['fourier'][channel]
    if period is None:
        return np.array([complex(v['h_real'], v['h_imag']) for v in values])
    return np.array([complex(v['period_h_real'][period], v['period_h_imag'][period]) for v in values])

def data(record, period=None):
    f = np.array([v['frequency_hz'] for v in record['fourier']['applied_nm']])
    torque = transfer(record, 'torque_cmd_nm', period)
    q = transfer(record, 'rate_rad_s', period)*np.pi/180
    relative_wheel = transfer(record, 'wheel_rpm', period)*np.pi/30
    return dict(f=f, w=2*np.pi*f, H_torque=torque, H_q=q,
                H_theta=transfer(record, 'roll_rad', period)*np.pi/180,
                P_q=q/torque, P_wheel=(relative_wheel+q)/torque,
                P_iq=transfer(record, 'iq_ma', period)*.032/torque)

def body_fit(d, mask):
    # Magnitude-only inverse compliance: omega/|Pq| = G + J*omega^2.
    # Fit relative inverse-magnitude residuals; this is a transparent exploratory
    # estimator, not maximum likelihood for noisy closed-loop data.
    w = d['w'][mask]
    p = d['P_q'][mask]
    z = w/abs(p)
    x = np.column_stack([np.ones(len(w)), w*w])
    g, j = np.linalg.lstsq(x/z[:, None], np.ones(len(w)), rcond=None)[0]
    delay = np.sum(w*(np.pi/2-np.angle(p)))/np.sum(w*w)
    return dict(G_nm_per_rad=float(g), J_kg_m2=float(j),
                delay_s=float(max(0, delay)), unconstrained_delay_s=float(delay))

def body_predict(model, w):
    return 1j*w*np.exp(-1j*w*model['delay_s'])/(model['G_nm_per_rad']+model['J_kg_m2']*w*w)

def wheel_fit(d, mask):
    w = d['w'][mask]
    p = d['P_wheel'][mask]
    j = 1/(w*abs(p))
    delay = -np.sum(w*(np.angle(p)+np.pi/2))/np.sum(w*w)
    return dict(J_command_equivalent_kg_m2=float(np.median(j)),
                per_frequency_J_min=float(j.min()), per_frequency_J_max=float(j.max()),
                delay_s=float(delay))

def wheel_predict(model, w):
    return np.exp(-1j*w*model['delay_s'])/(model['J_command_equivalent_kg_m2']*1j*w)

def error(predicted, measured, mask):
    # Equal relative weight per frequency, so a large low-frequency peak cannot
    # silently dominate. This percentage is not time-domain prediction fit.
    e = (predicted[mask]-measured[mask])/measured[mask]
    return dict(relative_complex_rms=float(np.sqrt(np.mean(abs(e)**2))),
                max_relative_complex=float(np.max(abs(e))))

def retune(record, rate_p, roll_p, speed_p, period=None):
    d = data(record, period)
    old = record['tuning']
    old_k = old['rate_kp']*old['roll_kp']
    new_k = rate_p*roll_p
    delta_feedback = ((new_k-old_k)*d['H_theta']
                      +(rate_p-old['rate_kp'])*d['H_q']
                      +(new_k*speed_p-old_k*old['speed_kp'])*d['P_wheel']*d['H_torque'])
    # For an unchanged linear plant/observation chain and u=C*y+d:
    # H_new = H_old / (1 - delta_C * H_old).
    return 1/abs(1-delta_feedback)

def main():
    records = {r['name']:r for r in json.loads((OUT/'summary.json').read_text())['records']}
    names = ['profile_009', 'profile_010']
    observations = {name:data(records[name]) for name in names}
    result = dict(definitions={
        'P': 'H(output/injected command) / H(total command/injected command)',
        'body': 'Pq(jw)=j*w*exp(-j*w*delay)/(G+J*w^2), equivalent undamped inverted-pendulum approximation',
        'wheel': 'Pwheel_abs(jw)=exp(-j*w*delay)/(J_equivalent*j*w)',
        'validation_metric': 'RMS relative complex frequency-point error; not time-domain fit or confidence interval',
        'warning': 'Weak reference-correlated command and shared closed-loop disturbances can bias ratios. Delays include observation/actuation paths. J and G depend on nominal torque calibration and model assumptions.'},
        records={}, cross_validation=[], candidate_gain_comparison=[])
    models = {}
    for name in names:
        d = observations[name]
        mask = d['f'] >= .3
        b = body_fit(d, mask)
        wheel = wheel_fit(d, d['f'] >= .45)
        models[name] = (b, wheel)
        r = dict(body=b, wheel=wheel,
                 body_fit_error=error(body_predict(b, d['w']), d['P_q'], mask),
                 wheel_fit_error=error(wheel_predict(wheel, d['w']), d['P_wheel'], d['f']>=.45),
                 body_period_fits=[body_fit(data(records[name], p), mask) for p in range(3)],
                 body_band_sensitivity={
                    '0.45_to_1.2_hz':body_fit(d, (d['f']>=.45)&(d['f']<=1.2)),
                    '0.55_to_3_hz':body_fit(d, d['f']>=.55)},
                 iq_proxy_gain_0_55_to_3=abs(d['P_iq'][d['f']>=.55]).tolist(),
                 command_phase_consistency=[v['repeat_consistency'] for v in records[name]['fourier']['torque_cmd_nm']],
                 points=[])
        for i,f in enumerate(d['f']):
            r['points'].append(dict(frequency_hz=float(f),body_gain_rad_s_per_nm=float(abs(d['P_q'][i])),
                body_phase_deg=float(np.angle(d['P_q'][i],deg=True)),
                wheel_gain_rad_s_per_nm=float(abs(d['P_wheel'][i])),
                wheel_phase_deg=float(np.angle(d['P_wheel'][i],deg=True))))
        # Deliberately check the missing link: do these component models predict
        # the actual external-injection closed loop with the known controller?
        t = records[name]['tuning']
        k = t['rate_kp']*t['roll_kp']
        r_gain = t['rate_kp']
        w_gain = k*t['speed_kp']
        pq = body_predict(b, d['w'])
        pw = wheel_predict(wheel, d['w'])
        hq = pq/(1-k*pq/(1j*d['w'])-r_gain*pq-w_gain*pw)
        r['ideal_attitude_closed_loop_error'] = error(hq, d['H_q'], mask)
        r['ideal_attitude_closed_loop_points'] = [dict(frequency_hz=float(f),
            predicted_gain_deg_s_per_nm=float(abs(h)*180/np.pi),
            observed_gain_deg_s_per_nm=float(abs(o)*180/np.pi)) for f,h,o in zip(d['f'],hq,d['H_q'])]
        # The exact recorded controller equation should close; this is an
        # algebra check only, never evidence that the component model is true.
        htheta = d['H_theta']
        h_abs_wheel = d['P_wheel']*d['H_torque']
        mismatch = d['H_torque']-(1+k*htheta+r_gain*d['H_q']+w_gain*h_abs_wheel)
        r['controller_phasor_identity_max_abs_error'] = float(max(abs(mismatch)))
        poles = np.roots([1,r_gain/b['J_kg_m2']-w_gain/wheel['J_command_equivalent_kg_m2'],
                         (k-b['G_nm_per_rad'])/b['J_kg_m2'],
                         w_gain*b['G_nm_per_rad']/(b['J_kg_m2']*wheel['J_command_equivalent_kg_m2'])])
        r['zero_delay_ideal_attitude_poles_not_validated'] = [[float(p.real),float(p.imag)] for p in poles]
        result['records'][name] = r
    for train, test in [('profile_009','profile_010'),('profile_010','profile_009')]:
        d = observations[test]; b,wheel=models[train]
        result['cross_validation'].append(dict(train=train,test=test,
            body=error(body_predict(b,d['w']),d['P_q'],d['f']>=.3),
            wheel=error(wheel_predict(wheel,d['w']),d['P_wheel'],d['f']>=.45)))
    candidates = [(9,11.5600004,4e-5),(9,11.5600004,3e-5),(9,10,5.00000679e-5),(9,10,3e-5)]
    for rate,roll,speed in candidates:
        candidate = dict(rate_p=rate,roll_p=roll,speed_p=speed,records={})
        for name in names:
            rec=records[name]
            ratios=retune(rec,rate,roll,speed)
            period_ratios=np.array([retune(rec,rate,roll,speed,p) for p in range(3)])
            candidate['records'][name]=[dict(frequency_hz=float(f),gain_ratio=float(ratios[i]),
                period_ratio_min=float(period_ratios[:,i].min()),period_ratio_max=float(period_ratios[:,i].max()))
                for i,f in enumerate(observations[name]['f'])]
        result['candidate_gain_comparison'].append(candidate)
    result['candidate_caveat'] = ('Sampled-frequency conditional predictions only: assumes local linear time invariance, unchanged equilibrium/observation dynamics and a stable resulting loop. '
        'No Nyquist certificate, no guarantee between frequencies, below 0.2 Hz or above 3 Hz, and no assessment of 23 Hz vibration. Period ranges are sensitivity checks, not confidence intervals.')
    (OUT/'model_qualification.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(12,8),sharex=True,layout='constrained')
    for name in names:
        d=observations[name];b,wheel=models[name]
        for col,key,model_y in [(0,'P_q',body_predict(b,d['w'])),(1,'P_wheel',wheel_predict(wheel,d['w']))]:
            line,=axes[0,col].loglog(d['f'],abs(d[key]),'o',label=name+' ratio')
            axes[0,col].loglog(d['f'],abs(model_y),'-',color=line.get_color(),label=name+' fit')
            axes[1,col].semilogx(d['f'],np.angle(d[key],deg=True),'o',color=line.get_color())
            axes[1,col].semilogx(d['f'],np.angle(model_y,deg=True),'-',color=line.get_color())
    for col,title in enumerate(['Body rate / total command (exploratory)','Absolute wheel rate / total command']):
        axes[0,col].set_title(title)
        axes[0,col].set_ylabel('Gain ((rad/s)/Nm)');axes[0,col].legend(fontsize=8)
        axes[1,col].set_ylabel('Phase (degrees)');axes[1,col].set_xlabel('Frequency (Hz)')
        for ax in axes[:,col]:ax.grid(alpha=.25)
    fig.suptitle('Component-model check; not a validated model for gain optimization')
    fig.savefig(OUT/'component_models.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(12,8),sharex=True,sharey=True,layout='constrained')
    for ax,candidate in zip(axes.flat,result['candidate_gain_comparison']):
        for name,rows in candidate['records'].items():
            f=[v['frequency_hz'] for v in rows]
            line,=ax.loglog(f,[v['gain_ratio'] for v in rows],'o-',label=name)
            ax.fill_between(f,[v['period_ratio_min'] for v in rows],
                            [v['period_ratio_max'] for v in rows],color=line.get_color(),alpha=.12)
        ax.axhline(1,color='black',lw=.7)
        ax.set_title(f"rate P={candidate['rate_p']}, roll P={candidate['roll_p']:.4g}, speed P={candidate['speed_p']:.1g}")
        ax.set_xlabel('Frequency (Hz)');ax.set_ylabel('Predicted response / current response')
        ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle('Conditional retuning estimates; shading is period sensitivity, not confidence intervals')
    fig.savefig(OUT/'candidate_comparison.png',dpi=150);plt.close(fig)
    print(json.dumps({name:{k:result['records'][name][k] for k in ['body','wheel','ideal_attitude_closed_loop_error','controller_phasor_identity_max_abs_error']} for name in names},indent=2))
    print(json.dumps(result['cross_validation'],indent=2))

if __name__ == '__main__':
    main()
