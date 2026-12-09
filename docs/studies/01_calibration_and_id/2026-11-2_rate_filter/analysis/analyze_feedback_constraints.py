"""Complete the available-data feedback audit; no controller changes.

Fit only a command-equivalent wheel channel and show empirical angle-chain
spread plus conditional gain-change predictions. None is a stability proof.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
OUT=BASE/'progress_20261103'


def wheel_response(p,f):
    s=2j*np.pi*np.asarray(f)
    return 1/(p[0]*s*(1+p[1]*s))


def wheel_fit(rows):
    s=2j*np.pi*np.array([r['frequency_hz'] for r in rows])
    obs=np.array([complex(*r['Pomega']) for r in rows])
    weight=abs(obs)/np.array([max(.1,r['wheel_period_scatter']) for r in rows])
    # 1/Pomega = Jwe*s + (Jwe*Tw)*s^2.
    x=np.column_stack([s,s*s])*weight[:,None];y=weight/obs
    a,b=np.linalg.lstsq(np.vstack([x.real,x.imag]),np.r_[y.real,y.imag],rcond=None)[0]
    if a<=0 or b<0:raise ValueError('Positive wheel model not supported')
    p=[float(a),float(b/a)]
    errors=abs(wheel_response(p,np.array([r['frequency_hz'] for r in rows]))/obs-1)
    return dict(parameters=p,relative_complex_errors=errors.tolist())


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    records=[]
    for folder in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        records.extend(json.loads((BASE/folder/'summary.json').read_text())['records'])
    points=[]
    for r in records:
        for i,q in enumerate(r['fourier']['rate_rad_s']):
            w=r['fourier']['wheel_rpm'][i];u=r['fourier']['torque_cmd_nm'][i];th=r['fourier']['roll_rad'][i]
            hq=complex(q['h_real'],q['h_imag'])*np.pi/180
            hw=complex(w['h_real'],w['h_imag'])*np.pi/30
            hu=complex(u['h_real'],u['h_imag'])
            ht=complex(th['h_real'],th['h_imag'])*np.pi/180
            qp=(np.array(q['period_h_real'])+1j*np.array(q['period_h_imag']))*np.pi/180
            wp=(np.array(w['period_h_real'])+1j*np.array(w['period_h_imag']))*np.pi/30
            up=np.array(u['period_h_real'])+1j*np.array(u['period_h_imag'])
            tp=(np.array(th['period_h_real'])+1j*np.array(th['period_h_imag']))*np.pi/180
            f=q['frequency_hz'];s=2j*np.pi*f;z=np.exp(-s*.002)
            filt=.04789820313*(1+z)/(1-.90420359374*z)
            po=(hw+hq)/hu
            relation=s*ht/hq
            ratio=1/abs(1-.5*filt*hq);period_ratio=1/abs(1-.5*filt*qp)
            points.append(dict(record=r['name'],frequency_hz=f,
                Pomega=[float(po.real),float(po.imag)],wheel_magnitude=float(abs(po)),wheel_phase_deg=float(np.angle(po,deg=True)),
                wheel_period_scatter=float(np.sqrt(np.mean(abs((wp+qp)/up/po-1)**2))),
                wheel_raw_H_trend_sensitivity=w['trend_sensitivity_relative'],
                angle_gyro_relation=[float(relation.real),float(relation.imag)],
                angle_gyro_magnitude=float(abs(relation)),angle_gyro_phase_deg=float(np.angle(relation,deg=True)),
                angle_gyro_period_scatter=float(np.sqrt(np.mean(abs(s*tp/qp/relation-1)**2))),
                conditional_R9_5_ratio=float(ratio),conditional_R9_5_period_ratios=period_ratio.tolist()))
    train=[p for p in points if p['frequency_hz']<=2.2]
    wheel=wheel_fit(train)
    omitted=[]
    for r in records:
        fit=wheel_fit([p for p in train if p['record']!=r['name']])
        held=[p for p in train if p['record']==r['name']]
        fit.update(held_record=r['name'],held_errors=[float(abs(wheel_response(fit['parameters'],p['frequency_hz'])/complex(*p['Pomega'])-1)) for p in held])
        omitted.append(fit)
    wheel['leave_record_out']=omitted
    wheel['3Hz_diagnostics']=[dict(record=p['record'],error=float(abs(wheel_response(wheel['parameters'],p['frequency_hz'])/complex(*p['Pomega'])-1))) for p in points if p['frequency_hz']==3]
    groups=[]
    for f in sorted(set(p['frequency_hz'] for p in points)):
        pp=[p for p in points if p['frequency_hz']==f]
        groups.append(dict(frequency_hz=f,
            angle_gyro_gain_min_max=[min(p['angle_gyro_magnitude'] for p in pp),max(p['angle_gyro_magnitude'] for p in pp)],
            angle_gyro_phase_min_max=[min(p['angle_gyro_phase_deg'] for p in pp),max(p['angle_gyro_phase_deg'] for p in pp)],
            conditional_R9_5_mean_ratio_range=[min(p['conditional_R9_5_ratio'] for p in pp),max(p['conditional_R9_5_ratio'] for p in pp)],
            conditional_R9_5_period_ratio_range=[min(min(p['conditional_R9_5_period_ratios']) for p in pp),max(max(p['conditional_R9_5_period_ratios']) for p in pp)]))
    output=dict(points=points,frequency_groups=groups,wheel_model=wheel,
        wheel_method='Indirect (H_encoder_rad/d + H_q_rad/d)/H_total_command/d; inverse-response weighted LS, 10% minimum relative scatter, train frequencies <=2.2 Hz.',
        caveats=['All parameters are nominal-command equivalents, not independent mechanical or torque calibration.',
                 'Trend-sensitive wheel data and feedback-correlated background can bias ratios. Small ratio scatter alone is not proof of identifiability.',
                 'Angle/gyro frequency ratios are empirical observations, not a confidence or robust uncertainty bound.',
                 'Conditional R=9.5: K and W held fixed; Hnew/Hold=1/(1-0.5*F*Hq_old). Assumes unchanged object, linearity and new closed-loop stability. No claim between measured points or at 22 Hz.',
                 'R9.5/roll10.95158/speed0.00005 is an offline comparison, not a newly validated operating setting.'])
    (OUT/'feedback_constraints.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    fgrid=np.linspace(.5,3.2,150);pred=wheel_response(wheel['parameters'],fgrid)
    axes[0,0].plot(fgrid,abs(pred),'k-',label='Wheel fit, observed points <=2.2 Hz')
    axes[0,1].plot(fgrid,np.angle(pred,deg=True),'k-',label='Wheel fit')
    for r in records:
        pp=[p for p in points if p['record']==r['name']];f=[p['frequency_hz'] for p in pp]
        for ax,k in zip(axes.flat,['wheel_magnitude','wheel_phase_deg','angle_gyro_magnitude','angle_gyro_phase_deg']):
            ax.plot(f,[p[k] for p in pp],'o',label=r['name'])
    for ax,title,unit in zip(axes.flat,['Absolute wheel / command','Absolute wheel / command','Angle-to-gyro relation: s*theta/q','Angle-to-gyro relation: s*theta/q'],['rad/s per nominal Nm','Phase (deg)','Magnitude','Phase (deg)']):
        ax.set_title(title);ax.set_ylabel(unit);ax.set_xlabel('Hz');ax.grid(alpha=.25);ax.legend(fontsize=7)
    axes[1,0].axhline(1,color='gray',ls='--');axes[1,1].axhline(0,color='gray',ls='--')
    fig.suptitle('Available-data feedback constraints; not a complete robust model')
    fig.savefig(OUT/'feedback_constraints.png',dpi=150);plt.close(fig)
    print('wheel model',json.dumps(wheel))
    print('frequency groups',json.dumps(groups))


if __name__=='__main__':main()
