"""Compare LP8 phase variants and fit a limited command-equivalent body channel.

No controller changes. Fits indirect H(q/d)/H(u/d), not time-domain q/u.
Period scatter and leave-record-out sensitivity are descriptive, not confidence.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
OUT=BASE/'phase_check_20261103'


def response(parameters,f):
    g,j,t=parameters;s=2j*np.pi*np.asarray(f)
    return s/((g-j*s*s)*(1+t*s))


def fit(points):
    f=np.array([v['frequency_hz'] for v in points]);s=2j*np.pi*f
    obs=np.array([complex(*v['Pq']) for v in points])
    radius=np.array([max(.10,v['relative_period_scatter']) for v in points])
    weights=abs(obs)/radius
    best=None
    # 1/Pq = G*(1/s+T) + J*(-s-T*s*s). Solve G,J for each trial T.
    for t in np.arange(0,.040001,.0001):
        x=np.column_stack([1/s+t,-s-t*s*s])*weights[:,None]
        y=weights/obs
        params=np.linalg.lstsq(np.vstack([x.real,x.imag]),np.r_[y.real,y.imag],rcond=None)[0]
        if min(params)<=0:continue
        p=[float(params[0]),float(params[1]),float(t)]
        error=abs(response(p,f)/obs-1)
        score=float(np.mean((error/radius)**2))
        if best is None or score<best['score']:
            best=dict(parameters=p,score=score,complex_relative_errors=error.tolist())
    if best is None:raise ValueError('No positive-parameter fit')
    return best


def main():
    records=[]
    for source in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        records.extend(json.loads((BASE/source/'summary.json').read_text())['records'])
    points=[]
    for r in records:
        for q,u,theta in zip(r['fourier']['rate_rad_s'],r['fourier']['torque_cmd_nm'],r['fourier']['roll_rad']):
            f=q['frequency_hz']
            hq=complex(q['h_real'],q['h_imag'])*np.pi/180
            hu=complex(u['h_real'],u['h_imag'])
            ht=complex(theta['h_real'],theta['h_imag'])*np.pi/180
            qp=(np.array(q['period_h_real'])+1j*np.array(q['period_h_imag']))*np.pi/180
            up=np.array(u['period_h_real'])+1j*np.array(u['period_h_imag'])
            p=hq/hu;periods=qp/up
            points.append(dict(record=r['name'],frequency_hz=f,Pq=[float(p.real),float(p.imag)],
                magnitude=float(abs(p)),phase_deg=float(np.angle(p,deg=True)),
                relative_period_scatter=float(np.sqrt(np.mean(abs(periods/p-1)**2))),
                closed_loop_gain=q['gain_abs'],closed_loop_phase_deg=q['phase_deg'],
                closed_loop_period_consistency=q['repeat_consistency'],
                closed_loop_relative_period_scatter=q['relative_period_scatter'],
                angle_gyro_relation_magnitude=float(abs(2j*np.pi*f*ht/hq)),
                angle_gyro_relation_phase_deg=float(np.angle(2j*np.pi*f*ht/hq,deg=True))))
    train=[p for p in points if p['frequency_hz']<=2.2]
    model=fit(train)
    leave_out=[]
    for r in records:
        fitted=fit([p for p in train if p['record']!=r['name']])
        held=[p for p in train if p['record']==r['name']]
        fitted.update(held_record=r['name'],held_errors=[float(abs(response(fitted['parameters'],p['frequency_hz'])/complex(*p['Pq'])-1)) for p in held])
        leave_out.append(fitted)
    validation=[]
    for point in points:
        predicted=response(model['parameters'],point['frequency_hz'])
        validation.append(dict(record=point['record'],frequency_hz=point['frequency_hz'],
            included_in_fit=point['frequency_hz']<=2.2,
            predicted_magnitude=float(abs(predicted)),predicted_phase_deg=float(np.angle(predicted,deg=True)),
            complex_relative_error=float(abs(predicted/complex(*point['Pq'])-1))))
    by_name={r['name']:r for r in records};comparison=[]
    for a,b in zip(by_name['A_lp8_p11']['fourier']['rate_rad_s'],by_name['A_lp8_p12']['fourier']['rate_rad_s']):
        ha=complex(a['h_real'],a['h_imag']);hb=complex(b['h_real'],b['h_imag'])
        comparison.append(dict(frequency_hz=a['frequency_hz'],gain11=a['gain_abs'],gain12=b['gain_abs'],
            phase11=a['phase_deg'],phase12=b['phase_deg'],consistency11=a['repeat_consistency'],consistency12=b['repeat_consistency'],
            scatter11=a['relative_period_scatter'],scatter12=b['relative_period_scatter'],
            tone_adj11=a['tone_to_adjacent'],tone_adj12=b['tone_to_adjacent'],
            complex_relative_difference=float(abs(hb/ha-1)),
            phase_difference_deg=float(np.angle(hb/ha,deg=True))))
    output=dict(method='H(q/d)/H(u_total/d) in rad/s per nominal Nm; inverse-response weighted LS with T grid 0..40 ms, 0.1 ms steps. Weights from period ratio scatter with 10% floor.',
        caveats=['Indirect closed-loop identification needs LTI and sufficiently independent injection/background. Here low-frequency consistency is imperfect; cancellation of common feedback components can make ratios artificially stable.',
                 'No measured shaft torque: G,J are command-equivalent, not physical COM/inertia.',
                 'Fit uses only observed 0.55,0.7,1.6,2.2 Hz. 3 Hz excluded in advance from this fit because its ratio is noisy; both 3 Hz observations retained as validation.',
                 'Record omission range is sensitivity within this batch, not a confidence interval or guaranteed uncertainty bound.',
                 'This is only Pq. Angle and wheel channels and high-frequency dynamics remain needed for full closed-loop design.'],
        points=points,phase_comparison=comparison,model=model,leave_record_out=leave_out,validation=validation,
        parameter_names=['G_equivalent','J_equivalent','Tq_seconds'])
    (OUT/'partial_model.json').write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for name,color in [('A_lp8_p11','tab:blue'),('A_lp8_p12','tab:orange')]:
        rr=by_name[name]['fourier']['rate_rad_s'];ff=[v['frequency_hz'] for v in rr]
        axes[0,0].plot(ff,[v['gain_abs'] for v in rr],'o-',label=name,color=color)
        axes[0,1].plot(ff,[v['repeat_consistency'] for v in rr],'o-',label=name,color=color)
    frequencies=np.linspace(.5,3.2,150);h=response(model['parameters'],frequencies)
    axes[1,0].plot(frequencies,abs(h),'k-',label='Partial Pq fit (0.55-2.2 Hz points)')
    axes[1,1].plot(frequencies,np.angle(h,deg=True),'k-',label='Partial Pq fit')
    for r in records:
        pp=[p for p in points if p['record']==r['name']]
        axes[1,0].plot([p['frequency_hz'] for p in pp],[p['magnitude'] for p in pp],'o',label=r['name'])
        axes[1,1].plot([p['frequency_hz'] for p in pp],[p['phase_deg'] for p in pp],'o',label=r['name'])
    for ax,title,ylabel in zip(axes.flat,['Gyro / injection: coherent mean','Gyro / injection: period consistency','Indirect gyro / total command','Indirect gyro / total command'],['deg/s/Nm','Descriptive consistency','rad/s per nominal Nm','Phase (deg)']):
        ax.set_title(title);ax.set_xlabel('Hz');ax.set_ylabel(ylabel);ax.grid(alpha=.25);ax.legend(fontsize=7)
    axes[0,0].set_yscale('log');axes[0,1].set_ylim(0,1.03)
    fig.suptitle('Phase check and limited body-channel estimate; not a full balance model')
    fig.savefig(OUT/'phase_and_partial_model.png',dpi=150);plt.close(fig)
    print('phase comparison',json.dumps(comparison))
    print('model',json.dumps(model))
    pars=np.array([v['parameters'] for v in leave_out])
    print('leave record out parameters min/max',pars.min(axis=0),pars.max(axis=0))
    print('validation',json.dumps(validation))


if __name__=='__main__':main()
