"""Joint-gain baseline audit using the frozen previous comparison methods.

20..140 s primary and 20..200 s sensitivity were specified before collection.
60 s windows quantify within-record variation; they are not independent runs.
"""
from pathlib import Path
import importlib.util
import json
import numpy as np

BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
OUT=BASE/'analysis'
spec=importlib.util.spec_from_file_location('baseline_methods',BASE.parent/'2026-11-3_damping_baseline/analyze_comparison.py')
methods=importlib.util.module_from_spec(spec)
spec.loader.exec_module(methods)
NAMES=['V40','R85_V35','V35','K96_V40','K112_V40']


def main():
    methods.BASE=BASE;methods.OUT=OUT;methods.NAMES=NAMES
    methods.main()
    path=OUT/'comparison.json'
    result=json.loads(path.read_text())
    result['operator_confirmation']='User confirmed V40 -> R85_V35 -> V35 -> K96_V40 -> K112_V40; no contact during records; unchanged mechanical and motor settings.'
    result['caveats']=['Five parameter settings, one run each, no contemporaneous A_before/A_after.',
        '60 s windows quantify within-record variation, not independent experimental replications.',
        'Cross-run confounding sensitivity is a chosen multiplicative scenario, not an estimated confidence interval.',
        'No injected input; baseline RMS is not a measured transfer-function peak.']
    history=json.loads((BASE.parent/'2026-11-3_damping_baseline/analysis/comparison.json').read_text())
    ahist=history['records'][0]
    result['historical_A_source']=ahist['source']
    result['historical_A']={k:ahist[k] for k in ['tuning','primary_low','sensitivity_low','primary_high','sensitivity_high','primary_stats','sensitivity_stats','mean_vbus_V']}
    for r in result['records']:
        r['ratios_to_V40']=r.pop('ratios_to_A')
        _,d,_,_=methods.load_audited(Path(r['source']))
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
        ids=np.flatnonzero(valid);t=(d['tick']-d['tick'][ids[0]])*.002
        # Control uses the previous tick's logged wheel speed, current gyro.
        # Check consecutive samples only; never bridge missing tick gaps.
        aligned=valid&np.r_[False,(np.diff(d['tick'])==1)&valid[:-1]]
        omega=np.r_[0,d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        x=np.column_stack([np.ones(aligned.sum()),omega[aligned]])
        b=np.linalg.lstsq(x,d['roll_ref_rad'][aligned],rcond=None)[0]
        err=float(np.max(abs(x@b-d['roll_ref_rad'][aligned])))
        if err>1e-7:raise ValueError('Nonconstant speed gain/reference: '+r['name'])
        r['gain_audit']['speed_kp']=dict(header=r['header_tuning']['speed_kp'],effective=float(-b[1]),
            inferred_upright=float(b[0]),max_equation_error=err,
            wheel_log_lag_samples=1,verified_sample_count=int(aligned.sum()),
            header_mismatch=bool(abs(-b[1]-r['header_tuning']['speed_kp'])>1e-8))
        r['tuning']['speed_kp']=float(-b[1])
        r['record_start_mcu_ms']=float(d['ms'][0])
        r['window60']=[]
        for start in range(20,141,20):
            ww=[w for w in r['low_windows'] if start<=w['start_s']<start+60]
            m=valid&(t>=start)&(t<start+60)
            slope=float(np.polyfit(t[m]-start,d['wheel_rpm'][m],1)[0])
            r['window60'].append(dict(start_s=start,low_q=float(np.sqrt(np.mean([w['bands']['0.15-3']['rate_rad_s']**2 for w in ww]))),
                low_roll=float(np.sqrt(np.mean([w['bands']['0.15-3']['roll_rad']**2 for w in ww]))),
                high_q=methods.hf_metrics(d,m)['bands']['20-200']['rms']['rate_rad_s'],
                iq_rms=rms(d['iq_ma'][m]*.001),rpm_mean=float(np.mean(d['wheel_rpm'][m])),
                rpm_slope_per_s=slope))
        r['wheel_trend']={}
        for end in [140,200]:
            m=valid&(t>=20)&(t<end)
            slope,intercept=np.polyfit(t[m]-20,d['wheel_rpm'][m],1)
            r['wheel_trend'][str(end)]=dict(slope_rpm_s=float(slope),
                residual_std_rpm=float(np.std(d['wheel_rpm'][m]-(slope*(t[m]-20)+intercept))),
                first20_mean=float(np.mean(d['wheel_rpm'][valid&(t>=20)&(t<40)])),
                last20_mean=float(np.mean(d['wheel_rpm'][valid&(t>=end-20)&(t<end)])))
        r['historical_A_ratios']={}
        for interval in ['primary','sensitivity']:
            r['historical_A_ratios'][interval]=dict(
                low_q=r[interval+'_low']['0.15-3']['rate_rad_s']/ahist[interval+'_low']['0.15-3']['rate_rad_s'],
                high_q=r[interval+'_high']['bands']['20-200']['rms']['rate_rad_s']/ahist[interval+'_high']['bands']['20-200']['rms']['rate_rad_s'],
                roll_std=r[interval+'_stats']['roll_rad']['std']/ahist[interval+'_stats']['roll_rad']['std'],
                iq_rms=r[interval+'_stats']['iq_ma']['rms']/ahist[interval+'_stats']['iq_ma']['rms'])
        # Same-slot and all-slot comparisons are descriptive, never paired runs.
        print(r['name'],'speed',-b[1],'low 60s',extent([w['low_q'] for w in r['window60']]),
              'rpm slope',r['wheel_trend']['200']['slope_rpm_s'],flush=True)
    pairwise=[]
    for i,a in enumerate(result['records']):
        for b in result['records'][i+1:]:
            ratios=[a[k+'_low']['0.15-3']['rate_rad_s']/b[k+'_low']['0.15-3']['rate_rad_s'] for k in ['primary','sensitivity']]
            aa=np.array([w['low_q'] for w in a['window60']]);bb=np.array([w['low_q'] for w in b['window60']])
            ratio=ratios[0]
            pairwise.append(dict(numerator=a['name'],denominator=b['name'],low_ratio_two_intervals=ratios,
                ratio_any_60s=extent(aa[:,None]/bb[None,:]),
                ranking_reversal_symmetric_factor_fraction=abs(ratio-1)/(ratio+1),
                chosen_confounding_sensitivity={str(e):[ratio*(1-e)/(1+e),ratio*(1+e)/(1-e)] for e in [.05,.10,.20]}))
    result['pairwise']=pairwise
    result['quantified_uncertainty']=dict(independent_runs_per_setting=1,within_record_60s_windows=7,
        nonoverlapping_60s_windows=3,contemporaneous_A_runs=0,
        between_run_variance_identifiable=False,
        error_interval_definition='Observed 60 s extrema; hypothetical +/-5/10/20% independent multiplicative run factors. No confidence level assigned.')
    path.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')


def rms(x):return float(np.sqrt(np.mean(x*x)))
def extent(x):return [float(np.min(x)),float(np.max(x))]


if __name__=='__main__':main()
