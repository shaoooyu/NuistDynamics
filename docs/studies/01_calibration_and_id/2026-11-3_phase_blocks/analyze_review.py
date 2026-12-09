"""Prospective check of frozen pre-17/18 models; preserve all raw records.

Run after tools/analyze_phase_blocks.py and tools/analyze_rate_filter.py.
No fitting to the new records, no physical calibration or controller changes.
"""
from pathlib import Path
import sys
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
from analyze_identification import fourier_fit, high_band
OUT=BASE/'analysis'/'review'
OLD=ROOT/'experiments'/'2026-11-2_rate_filter'/'analysis'


def packed(z):
    return dict(real=float(z.real),imag=float(z.imag),magnitude=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    records=json.loads((BASE/'analysis'/'phase_blocks_summary.json').read_text())
    qmodel=json.loads((OLD/'phase_check_20261103'/'partial_model.json').read_text())['model']['parameters']
    wmodel=json.loads((OLD/'progress_20261103'/'feedback_constraints.json').read_text())['wheel_model']['parameters']
    old=[]
    for folder in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        old.extend(json.loads((OLD/folder/'summary.json').read_text())['records'])
    result=dict(body_model_frozen=qmodel,wheel_model_frozen=wmodel,records=[])
    fig,axes=plt.subplots(len(records),3,figsize=(15,4*len(records)),layout='constrained',squeeze=False)
    for row,r in enumerate(records):
        f=r['schedule']['frequency_hz'];s=2j*np.pi*f
        def h(k):
            q=r['fourier'][k];return complex(q['h_real'],q['h_imag'])
        def hp(k):
            q=r['fourier'][k];return np.array(q['period_h_real'])+1j*np.array(q['period_h_imag'])
        pq=h('rate_rad_s')*np.pi/180/h('torque_cmd_nm')
        po=(h('wheel_rpm')*np.pi/30+h('rate_rad_s')*np.pi/180)/h('torque_cmd_nm')
        pp=hp('rate_rad_s')*np.pi/180/hp('torque_cmd_nm')
        wp=(hp('wheel_rpm')*np.pi/30+hp('rate_rad_s')*np.pi/180)/hp('torque_cmd_nm')
        ap=s*hp('roll_rad')/hp('rate_rad_s')
        predq=s/((qmodel[0]-qmodel[1]*s*s)*(1+qmodel[2]*s))
        predw=1/(wmodel[0]*s*(1+wmodel[1]*s))
        z=np.exp(-s*.002);F=.04789820313*(1+z)/(1-.90420359374*z)
        ratios=1/abs(1-.5*F*hp('rate_rad_s')*np.pi/180)
        rr=dict(name=r['name'],frequency_hz=f,body_proxy=packed(pq),wheel_proxy=packed(po),
                angle_gyro_relation=packed(s*h('roll_rad')/h('rate_rad_s')),
                body_period_proxies=[packed(v) for v in pp],wheel_period_proxies=[packed(v) for v in wp],
                angle_gyro_period_relations=[packed(v) for v in ap],
                body_model_prediction=packed(predq),wheel_model_prediction=packed(predw),
                body_complex_error=float(abs(predq/pq-1)),wheel_complex_error=float(abs(predw/po-1)),
                body_period_errors=abs(predq/pp-1).tolist(),wheel_period_errors=abs(predw/wp-1).tolist(),
                conditional_R9_5_period_ratios=ratios.tolist(),
                conditional_R9_5_mean_ratio=float(1/abs(1-.5*F*h('rate_rad_s')*np.pi/180)),
                old_same_frequency=[dict(name=o['name'],**q) for o in old for q in o['fourier']['rate_rad_s'] if q['frequency_hz']==f])
        _,d,_,_=load_audited(BASE/'raw'/(r['name']+'.csv'))
        active=(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
        t=d['ident_tick']*.002
        valid=active&(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
        # Stable periods and 20 s backgrounds all use identical Fourier basis.
        first,second=r['schedule']['order']
        labels=[first+'1',first+'2',second+'1',second+'2']
        windows=[('BG1',0),(labels[0],40),(labels[1],60),('BG2',82),(labels[2],122),(labels[3],142),('REC',164)]
        rr['spectral_windows']=[]
        for label,start in windows:
            m=valid&(t>=start)&(t<start+20)
            y=d['rate_rad_s'][m]*180/np.pi
            c=fourier_fit(t[m],y[:,None])[:,0]
            freqs=np.arange(1,101)/20
            band=(freqs>=.3)&(freqs<=1)
            k=np.flatnonzero(band)[np.argmax(abs(c[band]))]
            rr['spectral_windows'].append(dict(label=label,start_s=start,samples=int(m.sum()),
                peak_03_1_hz=float(freqs[k]),peak_amplitude_deg_s=float(abs(c[k])),
                target_amplitude_deg_s=float(abs(c[int(round(f*20))-1])),
                mean_wheel_rpm=float(d['wheel_rpm'][m].mean()),
                mean_roll_deg=float(d['roll_rad'][m].mean()*180/np.pi),
                raw_rms_deg_s=float(np.sqrt(np.mean(y*y))),
                frequencies_hz=freqs[band].tolist(),amplitudes_deg_s=abs(c[band]).tolist()))
            axes[row,2].plot(freqs[band],abs(c[band]),'.-' if label.startswith(('A','B')) and label not in ('BG1','BG2') else '--',lw=.9,label=label)
        highs=[]
        for start in range(0,180,5):
            m=valid&(t>=start)&(t<start+5)
            hband=high_band(d,m)
            if hband:highs.append(dict(start_s=start,**hband))
        rr['high_band_5s']=highs
        rr['active_limits']=dict(max_base_nm=float(np.max(abs(d['base_nm'][active]))),
            max_raw_rate_deg_s=float(np.max(abs(d['rate_rad_s'][active]))*180/np.pi),
            max_wheel_rpm=float(np.max(abs(d['wheel_rpm'][active]))),
            max_roll_deviation_initial_mean_deg=float(np.max(abs(d['roll_rad'][active]-d['roll_rad'][valid&(t<10)].mean()))*180/np.pi),
            mean_wheel_rpm=float(d['wheel_rpm'][active].mean()),
            max_motor_age_ms=float(d['motor_age_ms'][active].max()))
        q=r['fourier']['rate_rad_s'];x=np.arange(4)
        axes[row,0].plot(x,q['period_output_peak'],'o-')
        axes[row,1].plot(x,q['period_response_phase_deg'],'o-')
        for ax in axes[row,:2]:ax.set_xticks(x,labels)
        axes[row,0].set_ylabel('Raw gyro peak (deg/s)')
        axes[row,1].set_ylabel('Gyro / actual injection phase (deg)');axes[row,1].set_ylim(-185,185)
        axes[row,2].axvline(f,color='black',ls=':',label='Injected frequency');axes[row,2].set_xlabel('Hz')
        axes[row,2].set_ylabel('Fourier peak (deg/s)');axes[row,2].legend(fontsize=7,ncol=2)
        for ax in axes[row]:ax.set_title(f"{r['name']} | {f:g} Hz");ax.grid(alpha=.25)
        result['records'].append(rr)
        print(r['name'],'model errors body/wheel',rr['body_complex_error'],rr['wheel_complex_error'],
              'limits',rr['active_limits'])
        print('windows',[(v['label'],v['peak_03_1_hz'],round(v['peak_amplitude_deg_s'],4),round(v['target_amplitude_deg_s'],4)) for v in rr['spectral_windows']])
        print('active max high',max(highs,key=lambda x:x['rate_rms_20_200_deg_s']))
    result['caveats']=[
        'New records check previously frozen local models; no refit and no removal of failed points.',
        'Ratio of coherent means and mean of period ratios differ when response is weak; both retained.',
        'Feedback-common disturbances may cancel in plant proxies. P18 low consistency precludes narrow model constraints.',
        'Fourier bin peaks are descriptive and include nonstationarity/leakage, not proof of an autonomous oscillation or sensor noise.',
        'R9.5 conditional frequency response requires unchanged linear plant and stable new loop; not a stability guarantee or upload recommendation.',
        'All model parameters command-equivalent; do not infer physical COM or total inertia.']
    (OUT/'model_and_background_check.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig.suptitle('Phase-block review: normalize by injection; inspect background and period variation')
    fig.savefig(OUT/'phase_repeatability.png',dpi=150);plt.close(fig)


if __name__=='__main__':main()
