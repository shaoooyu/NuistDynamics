"""Prospective B/profile17 and N1 baseline validation; preserve frozen predictions.

Run with --rebuild-inputs to regenerate the standard source audits. Otherwise
requires their saved outputs. Raw files and prior model pools are never changed.
"""
from pathlib import Path
import argparse
import importlib.util
import json
import sys
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
OUT = BASE / 'analysis/validation_20261104'
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_phase_blocks import analyze as analyze_phase, load_audited
from analyze_rate_filter import analyze as analyze_filter
from analyze_identification import fourier_fit
from identification_blocks import fields


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


bm = module('baseline_validation_methods', BASE.parent / '2026-11-3_damping_baseline/analyze_comparison.py')
design = module('next_validation_model', ROOT / 'docs/research/next_controller_20261103/analyze_next.py')


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def span(x):
    x = np.asarray(x)
    return [float(np.min(x)), float(np.max(x))]


def pack(z):
    return dict(real=float(z.real), imag=float(z.imag), gain=float(abs(z)), phase_deg=float(np.angle(z, deg=True)))


def h(r, key, periods=False):
    d = r['fourier'][key]
    return (np.array(d['period_h_real']) + 1j*np.array(d['period_h_imag'])) if periods else complex(d['h_real'], d['h_imag'])


def channels(r, periods=False):
    q = h(r, 'rate_rad_s', periods)*np.pi/180
    theta = h(r, 'roll_rad', periods)*np.pi/180
    omega = h(r, 'wheel_rpm', periods)*np.pi/30 + q
    return q, theta, omega, h(r, 'torque_cmd_nm', periods)


def audit(path):
    lines, d, quality, end = load_audited(path)
    tu = {k: float(v) for k, v in fields(next(x for x in lines if x.startswith('# tuning '))).items()}
    valid = (d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
    ids = np.flatnonzero(valid)
    t = (d['tick']-d['tick'][ids[0]])*.002
    out = dict(source=str(path.resolve()), quality=quality, end=end, tuning=tu,
        csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), gains={},
        balance_duration_s=float(t[ids[-1]]), start_mcu_ms=float(d['ms'][0]),
        faults=int(np.sum(d['faults']!=0)), balance_interruptions=int(np.sum(d['mode'][ids[0]:ids[-1]+1]!=2)),
        max_abs_rpm=float(np.max(abs(d['wheel_rpm'][valid]))),
        max_abs_command_nm=float(np.max(abs(d['torque_cmd_nm'][valid]))),
        balance_limit_samples=int(np.sum(abs(d['torque_cmd_nm'][valid])>=tu['rate_limit_nm']*.999)))
    for key, x, y in [('rate_kp',d['rate_filtered_rad_s']-d['rate_ref_rad_s'],d['base_nm']),
                      ('roll_kp',d['roll_ref_rad']-d['roll_rad'],d['rate_ref_rad_s'])]:
        m=valid&(abs(x)>1e-5)
        gain=float(x[m]@y[m]/(x[m]@x[m]))
        error=float(np.max(abs(y[valid]-gain*x[valid])))
        assert error < 1e-6 and abs(gain-tu[key]) < 1e-4
        out['gains'][key]=dict(effective=gain,max_error=error)
    aligned=valid&np.r_[False,(np.diff(d['tick'])==1)&valid[:-1]]
    omega=np.r_[0,d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    x=np.column_stack([np.ones(aligned.sum()),omega[aligned]])
    b=np.linalg.lstsq(x,d['roll_ref_rad'][aligned],rcond=None)[0]
    err=float(np.max(abs(x@b-d['roll_ref_rad'][aligned])))
    assert err < 1e-7 and abs(-b[1]-tu['speed_kp']) < 1e-8
    out['gains']['speed_kp']=dict(effective=float(-b[1]),upright=float(b[0]),max_error=err,wheel_log_lag_ticks=1)
    out['wheel_trends']={}
    for finish in [140,200]:
        if t[ids[-1]] < finish: continue
        m=valid&(t>=20)&(t<finish)
        out['wheel_trends'][str(finish)]=dict(slope_rpm_s=float(np.polyfit(t[m]-20,d['wheel_rpm'][m],1)[0]),
            first20=float(np.mean(d['wheel_rpm'][valid&(t>=20)&(t<40)])),
            last20=float(np.mean(d['wheel_rpm'][valid&(t>=finish-20)&(t<finish)])),
            mean=float(np.mean(d['wheel_rpm'][m])),roll_mean_deg=float(np.mean(d['roll_rad'][m])*180/np.pi))
    return out,d,t,valid


def baseline_metrics(row, window):
    return dict(low_q=row[window+'_low']['0.15-3']['rate_rad_s'],
        roll_std=row[window+'_stats']['roll_rad']['std'],
        high_q=row[window+'_high']['bands']['20-200']['rms']['rate_rad_s'],
        high20_30_q=row[window+'_high']['bands']['20-30']['rms']['rate_rad_s'],
        floor50_200_q=row[window+'_high']['bands']['50-200']['rms']['rate_rad_s'],
        iq_rms=row[window+'_stats']['iq_ma']['rms'],
        rpm_mean=row[window+'_stats']['wheel_rpm']['mean'])


def plant_proxies(r):
    s=2j*np.pi*r['schedule']['frequency_hz']
    q,t,w,u=channels(r)
    qp,tp,wp,up=channels(r,True)
    pq=q/u;pw=w/u
    eq=s/pq;weq=1/(s*pw)
    eqp=s/(qp/up);weqp=1/(s*(wp/up))
    return dict(body=pack(pq),wheel=pack(pw),angle_gyro=pack(s*t/q),
        body_period=[pack(v) for v in qp/up],wheel_period=[pack(v) for v in wp/up],
        angle_gyro_period=[pack(v) for v in s*tp/qp],
        Ge_plus_w2_Je=float(eq.real),Tq_single_frequency_s=float(eq.imag/eq.real/s.imag),
        Jwe_single_frequency=float(weq.real),Tw_single_frequency_s=float(weq.imag/weq.real/s.imag),
        Ge_plus_w2_Je_period_span=span(eqp.real),Tq_period_s=span(eqp.imag/eqp.real/s.imag),
        Jwe_period_span=span(weqp.real),Tw_period_s=span(weqp.imag/weqp.real/s.imag))


def main(rebuild=False):
    OUT.mkdir(parents=True,exist_ok=True)
    if rebuild:
        analyze_phase(BASE/'raw/R85_V35_p17.csv', OUT/'phase')
        (OUT/'filter').mkdir(exist_ok=True)
        fa=analyze_filter(BASE/'raw/R85_V35_p17.csv',OUT/'filter')
        (OUT/'filter/filter_summary.json').write_text(json.dumps({'records':[fa]},indent=2),encoding='utf-8')
        bm.BASE=BASE;bm.OUT=OUT/'baseline';bm.NAMES=['N1_R85_V30'];bm.main()
    phase=read(OUT/'phase/R85_V35_p17_blocks.json')
    new=read(OUT/'baseline/comparison.json')['records'][0]
    prior_rows={r['name']:r for r in read(BASE/'analysis/comparison.json')['records']}
    old=prior_rows['R85_V35']
    old_phase=[r for r in read(BASE.parent/'2026-11-3_phase_blocks/analysis/phase_blocks_summary.json') if r['schedule']['frequency_hz']==.55]
    audits={};datasets={}
    for name in ['R85_V35_p17','N1_R85_V30']:
        a,d,t,v=audit(BASE/'raw'/f'{name}.csv');audits[name]=a;datasets[name]=(d,t,v)
    comparisons={}
    for name,reference in [('B_R85_V35',old),('V40',prior_rows['V40'])]:
        comparisons[name]={}
        for window in ['primary','sensitivity']:
            nm=baseline_metrics(new,window);om=baseline_metrics(reference,window)
            ratios={k:nm[k]/om[k] for k in nm if k!='rpm_mean'}
            comparisons[name][window]=dict(new=nm,reference=om,ratios=ratios,
                opposite_run_bias_to_reverse={k:abs(v-1)/(v+1) for k,v in ratios.items()},
                assumed_5pct_run_factor_range={k:[v*.95/1.05,v*1.05/.95] for k,v in ratios.items()})
    new60=[]
    d,t,valid=datasets['N1_R85_V30']
    for start in range(20,141,20):
        ws=[w for w in new['low_windows'] if start<=w['start_s']<start+60]
        mask=valid&(t>=start)&(t<start+60)
        new60.append(dict(start_s=start,
            low_q=float(np.sqrt(np.mean([w['bands']['0.15-3']['rate_rad_s']**2 for w in ws]))),
            high_q=bm.hf_metrics(d,mask)['bands']['20-200']['rms']['rate_rad_s']))
    s=2j*np.pi*.55
    lag=np.exp(-.002*s)
    q,t,w,u=channels(phase);qp,tp,wp,up=channels(phase,True)
    target=[]
    for r in old_phase:
        oq,ot,ow,ou=channels(r);oqp,otp,owp,oup=channels(r,True)
        used=lag*(ow-oq)+oq;usedp=lag*(owp-oqp)+oqp
        dR=8.5-9;dW=104.04*(35e-6-50e-6)
        den=1-dR*design.cf(dict(R=1.),s)*oq-dW*used
        denp=1-dR*design.cf(dict(R=1.),s)*oqp-dW*usedp
        pred=oq/den;predp=oqp/denp
        # Sensitivity of the *ratio* and of absolute response are separate.
        terms=np.array([dR*design.cf(dict(R=1.),s)*oqp,dW*usedp])
        rad=.2*np.sum(abs(terms),axis=0)
        target.append(dict(source=r['name'],observed_ratio=pack(q/oq),predicted_ratio=pack(1/den),
            predicted_ratio_period_span=span(1/abs(denp)),predicted_ratio_20pct_span=[float(np.min(1/(abs(denp)+rad))),float(np.max(1/(abs(denp)-rad)))],
            observed_q_gain=abs(q)*180/np.pi,old_q_gain=abs(oq)*180/np.pi,
            predicted_q_gain=abs(pred)*180/np.pi,predicted_q_gain_period_span=span(abs(predp)*180/np.pi),
            observed_over_prediction=pack(q/pred),complex_relative_prediction_error=float(abs(q/pred-1)),
            observed_period_gain_span=span(abs(qp)*180/np.pi),
            all_new_old_period_gain_ratio_span=span(abs(qp[:,None]/oqp[None,:]))))
    pool=np.load(ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    predicted=design.response(pool,[.55],design.BASE)['q'][:,0]
    errors=abs(predicted/q-1)
    px={r['name']:plant_proxies(r) for r in old_phase+[phase]}
    # Local predictions from the newly measured B response, retaining periods.
    frozen=read(ROOT/'docs/research/next_controller_20261103/results.json')
    candidates=[]
    configs=[c for c in frozen['candidates'] if c['name'].startswith(('N1_','DYN1_'))]
    for c in configs:
        terms=np.array([(c['K']-104.04)*tp,
            (design.cf(c,s)-design.cf(design.BASE,s))*qp,
            (c['K']*c['V']-104.04*35e-6)*(lag*(wp-qp)+qp)])
        den=1-np.sum(terms,axis=0)
        ranges={}
        for eta in [.2,.4]:
            rad=eta*np.sum(abs(terms),axis=0)
            ranges[str(eta)]=[float(np.min(1/(abs(den)+rad))),float(np.max(1/(abs(den)-rad))) if np.all(abs(den)>rad) else None]
        candidates.append(dict(name=c['name'],ratio_new_B_period_span=span(1/abs(den)),
            absolute_q_gain_period_span=span(abs(qp/den)*180/np.pi),
            chosen_complex_error_scenarios=ranges,prior_estimated_B=c['estimated_B_frequency_check']))
    spectral_windows=[]
    d,tt,v=datasets['R85_V35_p17'];ti=d['ident_tick']*.002
    v=v&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
    for label,start in [('BG1',0),('A1',40),('A2',60),('BG2',82),('B1',122),('B2',142),('REC',164)]:
        m=v&(ti>=start)&(ti<start+20)
        freqs=np.arange(1,101)/20
        co=fourier_fit(ti[m],d['rate_rad_s'][m,None]*180/np.pi)[:,0]
        band=(freqs>=.3)&(freqs<=1)
        spectral_windows.append(dict(label=label,start_s=start,q_peak_at_055=float(abs(co[10])),
            peak_frequency_hz=float(freqs[band][np.argmax(abs(co[band]))]),
            peak_deg_s=float(np.max(abs(co[band]))),
            low_q_rms_deg_s=float(np.sqrt(np.sum(abs(co[(freqs>=.15)&(freqs<=3)])**2)/2)),
            roll_std_deg=float(np.std(d['roll_rad'][m])*180/np.pi),
            torque_rms_nm=float(np.sqrt(np.mean(d['torque_cmd_nm'][m]**2))),
            mean_rpm=float(np.mean(d['wheel_rpm'][m])),mean_roll_deg=float(np.mean(d['roll_rad'][m])*180/np.pi),
            hf=bm.hf_metrics(d,m)['bands'],iq_rms_A=float(np.sqrt(np.mean(d['iq_ma'][m]**2))*.001)))
    filter_result=read(OUT/'filter/filter_summary.json')['records'][0]
    out=dict(operator_confirmation='User confirmed R85_V35_p17 then N1_R85_V30, with everything else unchanged.',
        predeclared_N1_promotion=dict(
            low_q_and_roll_improve_8pct_both_windows=all(comparisons['B_R85_V35'][w]['ratios'][k]<=.92 for w in ['primary','sensitivity'] for k in ['low_q','roll_std']),
            high_q_and_current_no_more_than_5pct_worse=all(comparisons['B_R85_V35'][w]['ratios'][k]<=1.05 for w in ['primary','sensitivity'] for k in ['high_q','iq_rms']),
            decision='Do not promote N1; do not advance speedP to 25e-6.'),
        audits=audits,baseline_comparisons=comparisons,N1_windows60=new60,
        N1_low60_span=span([w['low_q'] for w in new60]),B_low60_span=span([w['low_q'] for w in old['window60']]),
        N1_max_5s_hf=max(new['high_windows'],key=lambda w:w['metrics']['bands']['20-200']['rms']['rate_rad_s']),
        phase_response=phase['fourier']['rate_rad_s'],prospective_prediction_check=target,
        frozen_524_model_absolute_q_gain_span=span(abs(predicted)*180/np.pi),
        frozen_524_model_complex_error_span=span(errors),
        frozen_524_model_counts_at_error={str(tol):int(np.sum(errors<=tol)) for tol in [.1,.2,.3,.4]},
        plant_proxies=px,updated_conditional_predictions=candidates,
        spectral_windows=spectral_windows,filter_recurrence_max=filter_result['filter_recurrence_max_error_rad_s'],
        interpretation=['Old predictions are retained, not refitted to these runs.',
            'Single-frequency proxies constrain Ge+omega^2 Je within the assumed structure, not independent Ge, Je or physical COM.',
            'N1 baseline does not measure its injection-response ratio. Baseline and forced-response predictions are distinct.',
            'Four periods and overlapping 60 s windows are descriptive, not independent vehicle replications or confidence intervals.',
            'N1 high-frequency change is observed; same-day B injection data tests whether it predates the speed-gain change.'])
    (OUT/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    fig,ax=plt.subplots(2,2,figsize=(13,9),layout='constrained')
    for row,label in [(old,'B previous baseline'),(new,'N1 new baseline')]:
        ax[0,0].plot([w['start_s']+10 for w in row['low_windows']],[w['bands']['0.15-3']['rate_rad_s'] for w in row['low_windows']],'.-',label=label)
        ax[0,1].plot([w['start_s']+2.5 for w in row['high_windows']],[w['metrics']['bands']['20-200']['rms']['rate_rad_s'] for w in row['high_windows']],'.-',label=label)
    ws=filter_result['windows']
    ax[0,1].plot([w['start_s']+2.5 for w in ws if w['raw_high_band']], [w['raw_high_band']['rate_rms_20_200_deg_s'] for w in ws if w['raw_high_band']],'.-',label='B new p17 (includes injection)',alpha=.7)
    for i,r in enumerate(old_phase+[phase]):
        gains=abs(h(r,'rate_rad_s',True));mean=abs(h(r,'rate_rad_s'))
        ax[1,0].scatter(np.full(4,i),gains,alpha=.65)
        ax[1,0].plot([i-.2,i+.2],[mean,mean],color='black',lw=2)
    for i,pred in enumerate(target):
        ax[1,0].plot([2.2+i*.1]*2,pred['predicted_q_gain_period_span'],color=f'C{i}',lw=3,label='B predicted from '+pred['source'])
    ax[1,0].set_xticks([0,1,2],[r['name'] for r in old_phase]+['B new p17'])
    for row,label in [(old,'B previous baseline'),(new,'N1 new baseline')]:
        ax[1,1].plot([w['start_s']+2.5 for w in row['high_windows']],[w['stats']['wheel_rpm']['mean'] for w in row['high_windows']],'.-',label=label)
    ax[0,0].set(title='Baseline low-frequency performance',ylabel='0.15-3 Hz q RMS (deg/s)',xlabel='Seconds from first valid BALANCE')
    ax[0,1].set(title='High-frequency motion across three records',ylabel='20-200 Hz q RMS (deg/s)',xlabel='Seconds from first valid BALANCE')
    ax[1,0].set(title='0.55 Hz: frozen B prediction vs measurement',ylabel='q / injection ((deg/s)/Nm)')
    ax[1,1].set(title='Different equilibrium wheel speeds',ylabel='Mean wheel rpm',xlabel='Seconds from first valid BALANCE')
    for aa in ax.flat:aa.grid(alpha=.25);aa.legend(fontsize=8)
    fig.savefig(OUT/'validation.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(baseline_ratios={k:v['ratios'] for k,v in comparisons['B_R85_V35'].items()},
        phase_gain=phase['fourier']['rate_rad_s']['gain_abs'],
        prediction_complex_error=[t['complex_relative_prediction_error'] for t in target],
        N1_low60=out['N1_low60_span'],phase_windows=[{k:v for k,v in w.items() if k!='hf'} for w in spectral_windows]),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rebuild-inputs',action='store_true')
    main(parser.parse_args().rebuild_inputs)
