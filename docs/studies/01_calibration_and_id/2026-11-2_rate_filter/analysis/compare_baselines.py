"""Reproducible baseline comparison. No interpolation or firmware changes.

Primary comparison: 10 <= t < 160 s from each first valid BALANCE sample.
Sensitivity: full received BALANCE and 10..165 s. Welch uses only contiguous
valid segments. Independent five-second windows are descriptive, not trials.
"""
from pathlib import Path
import io
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent / 'review_20261103'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_rate_filter import analyze

SCALES = {'roll_rad':180/np.pi, 'rate_rad_s':180/np.pi,
          'rate_filtered_rad_s':180/np.pi, 'torque_cmd_nm':1.,
          'iq_ma':.001, 'wheel_rpm':1.}
KEYS = list(SCALES)


def spectrum(d, mask, n):
    ids = np.flatnonzero(mask)
    segments = np.split(ids, np.flatnonzero(np.diff(d['tick'][ids]) != 1)+1)
    window = np.hanning(n)
    z = np.linspace(-1, 1, n)
    spectra = []
    for segment in segments:
        for start in range(0, len(segment)-n+1, n//2):
            ix = segment[start:start+n]
            y = np.column_stack([d[k][ix]*SCALES[k] for k in KEYS])
            y = y-y.mean(axis=0)
            y -= z[:,None]*(z@y/np.sum(z*z))[None,:]
            p = abs(np.fft.rfft(y*window[:,None], axis=0))**2/(500*np.sum(window*window))
            p[1:-1] *= 2
            spectra.append(p)
    if not spectra:
        raise ValueError('Insufficient contiguous samples for Welch')
    return np.fft.rfftfreq(n,.002), np.mean(spectra,axis=0), len(spectra)


def summary(d, mask):
    result = {'received_samples':int(mask.sum()), 'stats':{}}
    for k,s in SCALES.items():
        y = d[k][mask]*s
        result['stats'][k] = dict(mean=float(y.mean()), std=float(y.std()),
            rms=float(np.sqrt(np.mean(y*y))), peak_abs=float(max(abs(y))),
            p01=float(np.quantile(y,.01)),p99=float(np.quantile(y,.99)))
    result['bands'] = {}
    for n, bands in [(512,[(20,200),(18,30),(50,200)]),(2048,[(.2,5),(5,20)])]:
        f,p,count = spectrum(d,mask,n)
        for low,high in bands:
            m = (f>=low)&(f<high)
            result['bands'][f'{low:g}-{high:g}Hz'] = dict(welch_windows=count,
                resolution_hz=500/n,
                rms={k:float(np.sqrt(p[m,j].sum()*500/n)) for j,k in enumerate(KEYS)},
                rate_peak_hz=float(f[m][np.argmax(p[m,KEYS.index('rate_rad_s')])]))
    return result


def matched_low_band(d,t,valid):
    # Same fifteen 10 s windows for both runs. Fit actual timestamps, including
    # missing samples, instead of selecting long loss-free subsegments.
    frequencies=np.arange(1,51)/10
    rows=[]
    for start in range(10,160,10):
        mask=valid&(t>=start)&(t<start+10)
        times=t[mask]-start
        phase=2*np.pi*times[:,None]*frequencies
        x=np.column_stack([np.ones(len(times)),(times-5)/10,np.cos(phase),np.sin(phase)])
        y=np.column_stack([d[k][mask]*SCALES[k] for k in KEYS])
        beta,_,rank,_=np.linalg.lstsq(x,y,rcond=None)
        if rank!=102:raise ValueError('Rank-deficient matched low-band fit')
        c=beta[2:52]-1j*beta[52:102]
        m=(frequencies>=.2)&(frequencies<5)
        rows.append(dict(start_s=start,received_samples=int(mask.sum()),
            rms={k:float(np.sqrt(np.sum(abs(c[m,j])**2)/2)) for j,k in enumerate(KEYS)},
            rate_peak_hz=float(frequencies[m][np.argmax(abs(c[m,KEYS.index('rate_rad_s')]))])))
    return dict(method='10 s actual-time least squares, intercept+trend+0.1..5 Hz; RMS over 0.2 <= f < 5',
        rms={k:float(np.sqrt(np.mean([r['rms'][k]**2 for r in rows]))) for k in KEYS},windows=rows)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    records=[]; datasets=[]
    for name in ['A_shadow_baseline','A_lp8_baseline']:
        path=OUT.parent.parent/'raw'/f'{name}.csv'
        audited=analyze(path,OUT)
        lines=path.read_text(encoding='utf-8-sig').splitlines()
        cols=next(x for x in lines if x.startswith('tick,')).split(',')
        matrix=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
        d=dict(zip(cols,matrix.T))
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
        ids=np.flatnonzero(valid)
        t=(d['tick']-d['tick'][ids[0]])*.002
        mode=int(audited['filter']['mode'])
        selected=valid&(t>=10)&(t<160)
        actual=d['rate_filtered_rad_s'] if mode==2 else d['rate_rad_s']
        residual=d['torque_cmd_nm']-9*(actual-d['rate_ref_rad_s'])
        adjacent=valid[1:]&valid[:-1]&(np.diff(d['tick'])==1)
        jumps=abs(np.diff(d['roll_rad']))*180/np.pi
        large=np.flatnonzero(adjacent&(jumps>.05))+1
        cuts=np.flatnonzero((np.diff(d['roll_rad'][ids])!=0)|(np.diff(d['tick'][ids])!=1))+1
        holds=[seg for seg in np.split(ids,cuts) if len(seg)>=50]
        r=dict(name=name,filter_mode=mode,audit=audited,
            balance_start_s_from_record=float((d['tick'][ids[0]]-1)*.002),
            balance_duration_s=float(t[ids[-1]]+.002),
            balance_segments=int(1+np.sum(np.diff(ids)>1)),
            mode_counts={str(int(v)):int(sum(d['mode']==v)) for v in np.unique(d['mode'])},
            fault_samples=int(sum(d['faults']!=0)),
            injection_peak_nm=float(max(abs(d['applied_nm']))),
            controller_equation_max_error_nm=float(max(abs(residual[valid]))),
            motor_age_ms_max=float(max(d['motor_age_ms'][valid])),
            mean_bus_voltage_V=float(d['vbus_mv'][selected].mean()/1000),
            terminal_phase=int(d['ident_phase'][-1]),
            primary=summary(d,selected),
            matched_low_band=matched_low_band(d,t,valid),
            full_balance=summary(d,valid),
            sensitivity_10_165=summary(d,valid&(t>=10)&(t<165)),
            roll_large_jumps=[dict(time_s=float(t[i]),jump_deg=float(jumps[i-1])) for i in large],
            max_roll_hold_s=max([len(seg)*.002 for seg in holds],default=0),
            roll_hold_fraction=sum(len(seg) for seg in holds)/len(ids))
        windows=[w for w in audited['windows'] if 10<=w['start_s']<160 and w['raw_high_band']]
        r['primary_five_second']={k:dict(median=float(np.median(v)),minimum=float(min(v)),maximum=float(max(v)))
            for k in ['rate_rms_20_200_deg_s','torque_rms_20_200_nm','iq_rms_20_200_A']
            for v in [[w['raw_high_band'][k] for w in windows]]}
        records.append(r);datasets.append((d,t,valid,selected))
    comparison={}
    for band in records[0]['primary']['bands']:
        comparison[band]={k:100*(records[1]['primary']['bands'][band]['rms'][k]/records[0]['primary']['bands'][band]['rms'][k]-1) for k in KEYS}
    comparison['matched_0.2-5Hz']={k:100*(records[1]['matched_low_band']['rms'][k]/records[0]['matched_low_band']['rms'][k]-1) for k in KEYS}
    result=dict(primary_interval_s=[10,160],percent_change_on_vs_shadow=comparison,records=records,
        operator_confirmation='shadow then on; no contact after autonomous balance; no noted subjective comparison',
        limitation='One run per mode, wheel speed differs. Baseline PSD is not an externally excited plant FRF.')
    (OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    labels=['A shadow (raw feedback)','A LP8 (filtered feedback)']
    for r,(d,t,valid,selected),label in zip(records,datasets,labels):
        w=[x for x in r['audit']['windows'] if x['raw_high_band']]
        for ax,key in [(axes[0,0],'rate_rms_20_200_deg_s'),(axes[0,1],'torque_rms_20_200_nm')]:
            ax.plot([x['start_s']+2.5 for x in w],[x['raw_high_band'][key] for x in w],'.-',label=label)
        axes[1,0].plot(t[valid][::10],(d['roll_rad'][valid]-np.mean(d['roll_rad'][selected]))[::10]*180/np.pi,lw=.7,label=label)
        axes[1,1].plot(t[valid][::10],d['wheel_rpm'][valid][::10],lw=.7,label=label)
    for ax,title,ylabel in zip(axes.flat,['Raw gyro: 20-200 Hz','Commanded torque: 20-200 Hz','Roll, each run mean removed','Wheel speed'],['RMS (deg/s)','RMS (Nm)','Roll (deg)','rpm']):
        ax.set_title(title);ax.set_ylabel(ylabel);ax.set_xlabel('Seconds from first valid BALANCE');ax.grid(alpha=.25);ax.legend(fontsize=8)
        ax.axvspan(10,160,color='gray',alpha=.06)
    fig.suptitle('A gains unchanged; LP8 baseline comparison (one run per mode)')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for (d,t,valid,selected),label in zip(datasets,labels):
        f,p,count=spectrum(d,selected,2048)
        for ax,k in zip(axes,['rate_rad_s','torque_cmd_nm','iq_ma']):
            ax.loglog(f[1:],np.sqrt(p[1:,KEYS.index(k)]),label=label)
    for ax,title,unit in zip(axes,['Raw gyro','Commanded torque','Iq feedback'],['deg/s/sqrt(Hz)','Nm/sqrt(Hz)','A/sqrt(Hz)']):
        ax.set_title(title);ax.set_xlabel('Hz');ax.set_ylabel(unit);ax.set_xlim(.24,200);ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle('10-160 s, contiguous segments only; amplitude spectral density')
    fig.savefig(OUT/'spectra.png',dpi=150);plt.close(fig)
    for r in records:
        print(r['name'])
        print(json.dumps({k:r[k] for k in ['balance_start_s_from_record','balance_duration_s','controller_equation_max_error_nm','mean_bus_voltage_V','primary_five_second','max_roll_hold_s','roll_hold_fraction']},indent=2))
        print('primary stats',json.dumps(r['primary']['stats']))
        print('bands',json.dumps(r['primary']['bands']))
        print('roll jumps',len(r['roll_large_jumps']),r['roll_large_jumps'][:3])
    print('changes',json.dumps(comparison))


if __name__=='__main__':main()
