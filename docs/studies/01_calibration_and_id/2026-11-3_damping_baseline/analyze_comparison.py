"""Matched baseline performance, no injection FRF inference or interpolation.

Primary window fixed before examining results: 20..140 s after first valid
BALANCE; sensitivity 20..200 s. K_up has a stale D_one header but sample-level
proportional identities recover K_up gains. Original filename restored.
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
OUT=BASE/'analysis'
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
from analyze_identification import fourier_fit
from identification_blocks import fields
from analyze_rate_filter import analyze as filter_audit

SCALES={'roll_rad':180/np.pi,'rate_rad_s':180/np.pi,'torque_cmd_nm':1.,'iq_ma':.001,'wheel_rpm':1.}
KEYS=list(SCALES)
NAMES=['A_before','D_half','D_one','K_up','K_down']


def spectral(d,mask,n=512):
    ids=np.flatnonzero(mask)
    parts=np.split(ids,np.flatnonzero((np.diff(d['tick'][ids])!=1)|(np.diff(ids)!=1))+1)
    w=np.hanning(n);z=np.linspace(-1,1,n);ps=[];used=set()
    for part in parts:
        for off in range(0,len(part)-n+1,n//2):
            ix=part[off:off+n];y=np.column_stack([d[k][ix]*SCALES[k] for k in KEYS])
            y-=y.mean(axis=0);y-=z[:,None]*(z@y/(z@z))[None,:]
            p=abs(np.fft.rfft(y*w[:,None],axis=0))**2/(500*np.sum(w*w));p[1:-1]*=2
            ps.append(p);used.update(ix.tolist())
    if not ps:raise ValueError('Insufficient contiguous samples')
    return np.fft.rfftfreq(n,.002),np.mean(ps,axis=0),len(ps),len(used)


def hf_metrics(d,mask):
    f,p,n,used=spectral(d,mask)
    out=dict(welch_windows=n,used_unique_samples=used,available_samples=int(mask.sum()),bands={})
    for lo,hi in [(20,30),(20,200),(50,200)]:
        m=(f>=lo)&(f<=hi)
        out['bands'][f'{lo}-{hi}']=dict(rms={k:float(np.sqrt(np.sum(p[m,j])*500/512)) for j,k in enumerate(KEYS)},
            q_peak_bin_hz=float(f[m][np.argmax(p[m,KEYS.index('rate_rad_s')])]))
    return out


def window_stats(d,mask):
    return {k:dict(mean=float(np.mean(d[k][mask]*s)),std=float(np.std(d[k][mask]*s)),
        rms=float(np.sqrt(np.mean((d[k][mask]*s)**2))),peak_abs=float(np.max(abs(d[k][mask]*s)))) for k,s in SCALES.items()}


def low_windows(d,t,valid):
    rows=[];freq=np.arange(1,101)/20
    for start in range(20,200,20):
        m=valid&(t>=start)&(t<start+20)
        if m.sum()<9900:raise ValueError('Incomplete comparison window')
        y=np.column_stack([d[k][m]*s for k,s in SCALES.items()])
        c=fourier_fit(t[m],y);bands={}
        for lo,hi in [(.15,3),(.3,1)]:
            b=(freq>=lo)&(freq<=hi)
            bands[f'{lo}-{hi}']={k:float(np.sqrt(np.sum(abs(c[b,j])**2)/2)) for j,k in enumerate(KEYS)}
        b=(freq>=.15)&(freq<=3);j=KEYS.index('rate_rad_s')
        rows.append(dict(start_s=start,samples=int(m.sum()),bands=bands,
            peak_hz=float(freq[b][np.argmax(abs(c[b,j]))]),
            spectrum_peak_deg_s=abs(c[:,j]).tolist(),stats=window_stats(d,m)))
    return rows


def aggregate_low(windows,end):
    ws=[w for w in windows if w['start_s']<end]
    return {band:{k:float(np.sqrt(np.mean([w['bands'][band][k]**2 for w in ws]))) for k in KEYS}
            for band in ws[0]['bands']}


def mode_fit(d,t,valid,lo,hi,tuning):
    m=valid&(t>=lo)&(t<hi);tt=t[m];x0=tt-tt.mean()
    y=np.column_stack([d[k][m] for k in ['rate_rad_s','rate_filtered_rad_s','roll_rad','wheel_rpm','torque_cmd_nm','iq_ma']])
    y[:,3]*=np.pi/30;y[:,5]*=.001
    best=None
    for f in np.arange(18,30.001,.01):
        x=np.column_stack([np.ones(len(tt)),x0,np.cos(2*np.pi*f*x0),np.sin(2*np.pi*f*x0)])
        b=np.linalg.lstsq(x,y[:,0],rcond=None)[0];e=np.mean((y[:,0]-x@b)**2)
        if best is None or e<best[0]:best=(e,f,x)
    e,f,x=best;b=np.linalg.lstsq(x,y,rcond=None)[0];h=b[2]-1j*b[3]
    q,qf,th,w,u,iq=h;K=tuning['rate_kp']*tuning['roll_kp'];R=tuning['rate_kp'];W=K*tuning['speed_kp']
    parts=[R*qf,K*th,W*(w+q)]
    return dict(window_s=[lo,hi],frequency_hz=float(f),raw_q_peak_deg_s=float(abs(q)*180/np.pi),
        torque_peak_nm=float(abs(u)),iq_peak_A=float(abs(iq)),
        rate_explained_fraction=float(1-e/np.var(y[:,0])),
        rate_feedback_over_torque=float(abs(parts[0]/u)),angle_feedback_over_torque=float(abs(parts[1]/u)),
        wheel_feedback_over_torque=float(abs(parts[2]/u)),closure_relative_error=float(abs(sum(parts)/u-1)),
        torque_over_raw_q= float(abs(u/q)),torque_over_raw_q_phase_deg=float(np.angle(u/q,deg=True)),
        iq_over_torque_phase_deg=float(np.angle(iq/u,deg=True)),
        note='Strongest 5 s selected only for mode characterization, not unbiased performance comparison.')


def main():
    OUT.mkdir(parents=True,exist_ok=True);(OUT/'filter').mkdir(exist_ok=True)
    records=[];datasets=[];filter_records=[]
    fig,axes=plt.subplots(3,2,figsize=(14,11),layout='constrained')
    for name in NAMES:
        path=BASE/'raw'/(name+'.csv')
        lines,d,quality,end=load_audited(path)
        fa=filter_audit(path,OUT/'filter')
        filter_records.append(fa)
        tu={k:float(v) for k,v in fields(next(x for x in lines if x.startswith('# tuning '))).items()}
        if np.any(d['run_id']!=0) or np.any(d['applied_nm']!=0) or np.any(d['requested_nm']!=0):
            raise ValueError('Not a no-injection baseline')
        if fa['filter']['mode']!='2':raise ValueError('Requires LP8 on')
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
        # Metadata is frozen when capture starts, before STOP->BALANCE. Recover
        # constant proportional gains from internal reference/output signals and
        # require exact residuals; do not silently trust a stale startup header.
        header_tuning=dict(tu);gain_audit={}
        for key,x,y in [('rate_kp',d['rate_filtered_rad_s']-d['rate_ref_rad_s'],d['base_nm']),
                        ('roll_kp',d['roll_ref_rad']-d['roll_rad'],d['rate_ref_rad_s'])]:
            m=valid&(abs(x)>1e-5)
            gain=float(x[m]@y[m]/(x[m]@x[m]))
            error=float(np.max(abs(y[valid]-gain*x[valid])))
            if error>1e-6:raise ValueError(f'{name}: changing/nonproportional {key}; cannot classify with one gain')
            gain_audit[key]=dict(header=tu[key],effective=gain,max_equation_error=error,
                                 header_mismatch=abs(gain-tu[key])>1e-4)
            tu[key]=gain
        ids=np.flatnonzero(valid);t=(d['tick']-d['tick'][ids[0]])*.002
        if t[ids[-1]]<200:raise ValueError('Needs 200 s balanced capture')
        if np.any(d['mode'][ids[0]:ids[-1]+1]!=2):raise ValueError('Balance mode interrupted')
        primary=valid&(t>=20)&(t<140);sens=valid&(t>=20)&(t<200)
        windows=low_windows(d,t,valid);hf=[]
        for start in range(0,int(t[ids[-1]])-4,5):
            m=valid&(t>=start)&(t<start+5)
            hf.append(dict(start_s=start,metrics=hf_metrics(d,m),stats=window_stats(d,m)))
        worst=max(hf,key=lambda w:w['metrics']['bands']['20-200']['rms']['rate_rad_s'])
        mode=mode_fit(d,t,valid,worst['start_s'],worst['start_s']+5,tu)
        closure=d['base_nm']-tu['rate_kp']*(d['rate_filtered_rad_s']-d['rate_ref_rad_s'])
        row=dict(name=name,actual_label='K_up (stale header)' if name=='K_up' else name,
            source=str(path.resolve()),quality=quality,end=end,tuning=tu,header_tuning=header_tuning,gain_audit=gain_audit,K=tu['rate_kp']*tu['roll_kp'],
            filter_recurrence_max_error=fa['filter_recurrence_max_error_rad_s'],
            balance_duration_s=float(t[ids[-1]]),balance_start_from_record_s=float((d['tick'][ids[0]]-1)*.002),
            injection_peak_nm=float(max(abs(d['applied_nm']))),fault_samples=int(sum(d['faults']!=0)),
            controller_equation_max_error_nm=float(max(abs(closure[valid]))),
            primary_stats=window_stats(d,primary),primary_low=aggregate_low(windows,140),primary_high=hf_metrics(d,primary),
            sensitivity_stats=window_stats(d,sens),sensitivity_low=aggregate_low(windows,200),sensitivity_high=hf_metrics(d,sens),
            low_windows=windows,high_windows=hf,strong_mode=mode,
            mean_vbus_V=float(np.mean(d['vbus_mv'][primary])*.001),
            primary_max_base_nm=float(max(abs(d['base_nm'][primary]))),full_max_base_nm=float(max(abs(d['base_nm'][valid]))),
            full_max_q_deg_s=float(max(abs(d['rate_rad_s'][valid]))*180/np.pi),full_max_rpm=float(max(abs(d['wheel_rpm'][valid]))),
            primary_command_limit_samples=int(sum(abs(d['torque_cmd_nm'][primary])>=tu['rate_limit_nm']*.999)),
            max_motor_age_ms=float(max(d['motor_age_ms'][valid])))
        records.append(row);datasets.append((d,t,valid))
        axes[0,0].plot([w['start_s']+10 for w in windows],[w['bands']['0.15-3']['rate_rad_s'] for w in windows],'.-',label=row['actual_label'])
        axes[0,1].plot([w['start_s']+2.5 for w in hf],[w['metrics']['bands']['20-200']['rms']['rate_rad_s'] for w in hf],'.-',label=row['actual_label'])
        axes[1,0].plot(t[valid][::10],d['wheel_rpm'][valid][::10],lw=.7,label=row['actual_label'])
        axes[1,1].plot([w['start_s']+2.5 for w in hf],[w['stats']['iq_ma']['rms'] for w in hf],'.-',label=row['actual_label'])
        fs=np.arange(1,101)/20;ps=np.mean([np.array(w['spectrum_peak_deg_s'])**2 for w in windows if w['start_s']<140],axis=0)
        axes[2,0].plot(fs,np.sqrt(ps),label=row['actual_label']);axes[2,0].set_xlim(.15,1.5)
        f,p,_,_=spectral(d,primary,2048);m=(f>=18)&(f<=30)
        axes[2,1].plot(f[m],np.sqrt(p[m,KEYS.index('rate_rad_s')]),label=row['actual_label'])
        print(name,'LOW',row['primary_low']['0.15-3']['rate_rad_s'],'HF',row['primary_high']['bands']['20-200']['rms']['rate_rad_s'],
              'Qstd',row['primary_stats']['rate_rad_s']['std'],'Iq',row['primary_stats']['iq_ma']['rms'],
              'rpm',row['primary_stats']['wheel_rpm']['mean'],'mode',mode['frequency_hz'],flush=True)
    for ax,title,ylabel in zip(axes.flat,['Low band, 20 s windows','High band, 5 s windows','Wheel operating point','Measured current RMS','Matched 20-140 s low-frequency spectrum','Matched 20-140 s high-frequency spectrum'],
        ['0.15-3 Hz gyro RMS (deg/s)','20-200 Hz gyro RMS (deg/s)','rpm','A','Fourier gyro peak (deg/s)','Gyro ASD (deg/s)/sqrt(Hz)']):
        ax.set_title(title);ax.set_ylabel(ylabel);ax.grid(alpha=.25);ax.legend(fontsize=7)
    for ax in axes[:2].flat:ax.set_xlabel('Seconds from first valid BALANCE');ax.axvspan(20,140,color='gray',alpha=.06)
    for ax in axes[2]:ax.set_xlabel('Hz')
    axes[0,1].set_yscale('log');axes[2,1].set_yscale('log')
    fig.suptitle('No-injection baseline comparison; labels use actual recorded gains')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    baseline=records[0]
    for r in records:
        r['ratios_to_A']=dict(low_q=r['primary_low']['0.15-3']['rate_rad_s']/baseline['primary_low']['0.15-3']['rate_rad_s'],
            high_q=r['primary_high']['bands']['20-200']['rms']['rate_rad_s']/baseline['primary_high']['bands']['20-200']['rms']['rate_rad_s'],
            demeaned_roll=r['primary_stats']['roll_rad']['std']/baseline['primary_stats']['roll_rad']['std'],
            total_iq=r['primary_stats']['iq_ma']['rms']/baseline['primary_stats']['iq_ma']['rms'])
    result=dict(primary_interval_s=[20,140],sensitivity_interval_s=[20,200],records=records,
        operator_confirmation='Order A, D_half, D_one, K_up, K_down. User acknowledged possible parameter change after starting capture and requested restoration of K_up filename. Sample-level algebra confirms K_up gains. Contact/mechanical invariance not separately confirmed for these five.',
        methods=['Actual-time Fourier LS, intercept+trend+0.05..5 Hz; equal 20s windows, no interpolation.',
                 'High-band Welch on contiguous valid received samples; 512 points for bands, 2048 for detailed spectrum; counts retained.',
                 'Strongest 5s single-mode fit is diagnostic only, not a performance window.'],
        caveats=['No A_after; running points differ. One run per effective gain; not causal or optimality proof.',
                 'K_up startup metadata stale; effective proportional gains recovered and checked across all valid balance samples. Raw metadata remains unchanged.',
                 'No injection in baseline: identification_completed=false is expected; identification excitation guards were never armed.',
                 'Baseline PSD is not an input/output FRF; compare model direction, not nominal transfer-peak percentage to RMS percentage as the same quantity.'])
    (OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    (OUT/'filter'/'filter_summary.json').write_text(json.dumps({'records':filter_records},indent=2,allow_nan=False),encoding='utf-8')


if __name__=='__main__':main()
