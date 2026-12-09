"""Compare A1/B1/A2/B1-2 at fixed profile 9; no changes to raw data.

--refresh replays all four BIN files with the shared multisine audit first.
High-frequency vibration is tagged, not diagnosed or used to discard a run.
"""
from pathlib import Path
import argparse
import importlib.util
import io
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
BASE=OUT.parent
RAW=BASE.parent/'raw'
NAMES=['profile_009','profile_009_B1','profile_009_A2','profile_009_B1-2']
LABELS=['A1','B1','A2','B1-2']

def load_module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

def read_raw(name):
    lines=(RAW/f'{name}.csv').read_text(encoding='utf-8-sig').splitlines()
    header=next(x for x in lines if x.startswith('tick,')).split(',')
    a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
    return dict(zip(header,a.T))

def low_band(t,y,start,length):
    # Gap-aware harmonic regression with jointly estimated trend. 0.2..3 Hz
    # contains both forced and background motion; it is not a causal response.
    f=np.arange(1,int(5*length)+1)/length
    phase=2*np.pi*(t[:,None]-start)*f
    x=np.column_stack([np.ones(len(t)),(t-t.mean())/length,np.cos(phase),np.sin(phase)])
    beta,_,rank,_=np.linalg.lstsq(x,y,rcond=None)
    assert rank==x.shape[1]
    n=len(f);c=beta[2:2+n]-1j*beta[2+n:2+2*n]
    mask=(f>=.2-1e-8)&(f<=3+1e-8)
    return np.sqrt(np.sum(abs(c[mask])**2,axis=0)/2)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--refresh',action='store_true')
    args=parser.parse_args()
    if args.refresh:
        audit=load_module('audit',BASE/'analyze_multisine.py');audit.OUT=OUT
        records=[]
        for name in NAMES:
            quality=json.loads((RAW/f'{name}.quality.json').read_text())
            assert quality['normal_end'] and quality['identification_completed']
            print('Replaying',name,flush=True)
            records.append(audit.analyze(RAW/f'{name}.csv'))
        (OUT/'summary.json').write_text(json.dumps({'records':records},indent=2,allow_nan=False),encoding='utf-8')
    records=json.loads((OUT/'summary.json').read_text())['records']
    assert [r['name'] for r in records]==NAMES
    models=load_module('models',BASE/'qualify_models.py')
    result={'primary_window_s':[30,90],
        'method':'Actual-time Fourier LS, independently detrended 20s periods; RMS includes background and injection. No interpolation; no deletion of B1.',
        'user_note':'B1 audible high-frequency vibration; user asked to defer its diagnosis and supplied B1-2.',
        'records':[],'conditional_predictions':[]}
    keys=['roll_rad','rate_rad_s','wheel_rpm','torque_cmd_nm']
    scales=np.array([180/np.pi,180/np.pi,1,1])
    for label,r in zip(LABELS,records):
        d=read_raw(r['name']);t=d['ident_tick']*.002
        valid=(d['run_id']==9003)&(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
        active=valid&np.isin(d['ident_phase'],[2,3,4])
        assert np.all(d['ident_profile']==9)
        expected_speed=4e-5 if label.startswith('B') else 5e-5
        assert abs(r['tuning']['speed_kp']-expected_speed)<1e-9
        assert r['tuning']['rate_kp']==9 and abs(r['tuning']['roll_kp']-11.56)<1e-5
        y=np.column_stack([d[k] for k in keys])*scales
        bands=[]
        for start,length in [(0,10),(30,20),(50,20),(70,20),(92,20)]:
            mask=active&(t>=start)&(t<start+length)
            rms=low_band(t[mask],y[mask],start,length)
            bands.append(dict(start_s=start,end_s=start+length,
                 low_band_rms=dict(zip(keys,map(float,rms))),samples=int(mask.sum())))
        combined={k:float(np.sqrt(np.mean([b['low_band_rms'][k]**2 for b in bands[1:4]]))) for k in keys}
        mask=active&(t>=30)&(t<90)
        active_times=t[active]
        speed_slope=float(np.polyfit(active_times-active_times.mean(),d['wheel_rpm'][active],1)[0])
        response=r['fourier']['rate_rad_s'][3]
        period_amp=np.array(response['period_output_peak'])
        ph=np.array(response['period_h_real'])+1j*np.array(response['period_h_imag'])
        item=dict(name=r['name'],label=label,speed_kp=r['tuning']['speed_kp'],bands=bands,
            low_band_rms_30_90=combined,
            raw_std_30_90={k:float(np.std(d[k][mask]*scale)) for k,scale in zip(keys,scales)},
            mean_rpm_30_90=float(d['wheel_rpm'][mask].mean()),
            active_rpm_slope_per_s=speed_slope,
            recovery_minus_baseline_rpm=r['intervals'][-1]['metrics']['wheel_rpm']['mean']-r['intervals'][0]['metrics']['wheel_rpm']['mean'],
            response_0_55=dict(coherent_peak_deg_s=response['coherent_output_peak'],
                period_peak_deg_s=period_amp.tolist(),
                rms_of_period_peaks_deg_s=float(np.sqrt(np.mean(period_amp**2))),
                phase_by_period_deg=np.angle(ph,deg=True).tolist(),
                repeat_consistency=response['repeat_consistency']),
            response_0_7_coherent_peak_deg_s=r['fourier']['rate_rad_s'][4]['coherent_output_peak'])
        result['records'].append(item)
    for rec in (records[0],records[2]):
        ratios=models.retune(rec,9,11.5600004,4.00000681e-5)
        result['conditional_predictions'].append(dict(source=rec['name'],
            ratio_0_55=float(ratios[3]),predicted_B_0_55_peak_deg_s=float(ratios[3]*rec['fourier']['rate_rad_s'][3]['coherent_output_peak']),
            ratio_0_7=float(ratios[4]),predicted_B_0_7_peak_deg_s=float(ratios[4]*rec['fourier']['rate_rad_s'][4]['coherent_output_peak'])))
    (OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    colors=['#3267a8','#bd7145','#448a8a','#9660a6']
    for r,label,color in zip(records,LABELS,colors):
        vs=r['fourier']['rate_rad_s'];f=[v['frequency_hz'] for v in vs]
        axes[0].loglog(f,[v['coherent_output_peak'] for v in vs],'o-',label=label,color=color)
        axes[1].semilogx(f,[v['repeat_consistency'] for v in vs],'o-',label=label,color=color)
    axes[0].set_ylabel('Coherent rate peak (deg/s)');axes[1].set_ylabel('Repeat consistency (three periods)')
    axes[1].set_ylim(0,1.04)
    for ax in axes:ax.set_xlabel('Frequency (Hz)');ax.grid(alpha=.25);ax.legend()
    fig.suptitle('Same injected waveform; speed P A=0.00005, B=0.00004')
    fig.savefig(OUT/'frequency_comparison.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    x=np.arange(4)
    axes[0].bar(x-.18,[r['response_0_55']['coherent_peak_deg_s'] for r in result['records']],.36,label='Coherent average')
    axes[0].bar(x+.18,[r['response_0_55']['rms_of_period_peaks_deg_s'] for r in result['records']],.36,label='RMS of period amplitudes')
    for i,r in enumerate(result['records']):
        axes[0].scatter([i+.18]*3,r['response_0_55']['period_peak_deg_s'],s=20,c='black',zorder=3)
    axes[0].set_ylabel('0.55 Hz rate peak (deg/s)');axes[0].legend(fontsize=8)
    axes[1].bar(x,[r['low_band_rms_30_90']['rate_rad_s'] for r in result['records']],color=colors)
    axes[1].set_ylabel('0.2-3 Hz rate RMS (deg/s), 30-90 s')
    for ax in axes:ax.set_xticks(x,LABELS);ax.grid(axis='y',alpha=.25)
    fig.suptitle('Phase cancellation can reduce a coherent average without reducing overall motion')
    fig.savefig(OUT/'motion_comparison.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
