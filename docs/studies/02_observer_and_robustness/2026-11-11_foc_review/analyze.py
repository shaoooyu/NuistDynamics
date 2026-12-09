"""Offline FOC telemetry review. Never opens hardware or changes source records."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
FILES = [
    ROOT / 'experiments/2026-11-9_slow_opt/20261109_214750_229149_gyro_fixed_warm_180s_c7fa6b.csv',
    ROOT / 'experiments/2026-11-9_slow_opt/20261109_210724_312507_K106_RL15_slow_Ki110_2dce80.csv',
    ROOT / 'experiments/2026-11-9_robustness_RL15/20261109_203431_003836_K106_RL15_graded_impact_75737d.csv',
    ROOT / 'experiments/2026-11-1_balance_baseline/raw/run_003.csv',
    ROOT / 'experiments/balance_legacy/raw/run_003.csv',
]
KEYS = 'tick ms mode faults flags iq_cmd_ma iq_ma foc_status ilimit_ma tx_seq ack_seq vq_mv vbus_mv motor_age_ms wheel_rpm'.split()

def stats(x):
    x = np.asarray(x); x = x[np.isfinite(x)]
    if not len(x): return {'n': 0}
    return dict(n=len(x), mean=float(np.mean(x)), std=float(np.std(x)), rms=float(np.sqrt(np.mean(x*x))),
                minimum=float(np.min(x)), maximum=float(np.max(x)),
                abs_p50_p95_p99=np.quantile(abs(x), [.5, .95, .99]).tolist())

def counts(x):
    k, n = np.unique(x, return_counts=True)
    return {str(int(a)): int(b) for a, b in zip(k, n)}

def analyze(path, index):
    with path.open(encoding='utf-8-sig') as f:
        rows = csv.DictReader(line for line in f if line.strip() and not line.startswith('#'))
        data = np.array([[float(row[k]) if k in row else np.nan for k in KEYS] for row in rows])
    d = dict(zip(KEYS, data.T)); t = (d['ms'] - d['ms'][0]) / 1000
    tx, ack = d['tx_seq'].astype(int), d['ack_seq'].astype(int)
    cmd, iq = d['iq_cmd_ma']/1000, d['iq_ma']/1000
    # A sequence match identifies the command acknowledged by the feedback.
    # It does NOT make ADC samples and command application synchronous.
    # Restrict matches to recent prior commands to avoid 16-bit wrap ambiguity.
    aligned = np.full(len(t), np.nan); matched_age = np.full(len(t), np.nan)
    recent = {}
    for i in range(len(t)):
        recent[tx[i]] = i
        j = recent.get(ack[i])
        if j is not None and 0 <= t[i]-t[j] <= .050:
            aligned[i] = cmd[j]; matched_age[i] = t[i]-t[j]
    active = (d['mode']==2) & (d['faults']==0) & ((d['foc_status'].astype(int)&192)==192) & (d['motor_age_ms']<=10)
    newack = np.r_[True, ack[1:]!=ack[:-1]]
    valid = active & np.isfinite(aligned) & newack
    err = iq-aligned
    def window(mask):
        m = active & mask; v = valid & mask
        return dict(samples=int(m.sum()), sequence_matched_new_feedback=int(v.sum()),
            command_a=stats(cmd[m]), iq_a=stats(iq[m]), raw_row_difference_a=stats((iq-cmd)[m]),
            sequence_matched_difference_a=stats(err[v]), rpm=stats(d['wheel_rpm'][m]),
            vbus_v=stats(d['vbus_mv'][m]/1000), vq_v=stats(d['vq_mv'][m]/1000),
            error_over_2a_fraction=float(np.mean(abs(err[v])>2)) if np.any(v) else None,
            error_over_5a_fraction=float(np.mean(abs(err[v])>5)) if np.any(v) else None)
    summary = dict(source=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        rows=len(t), duration_s=float(t[-1]), sample_interval_ms=counts(np.diff(d['ms'])),
        faults=counts(d['faults']), foc_status_active=counts(d['foc_status'][active]),
        command_limit_a=stats(d['ilimit_ma'][active]/1000), motor_age_ms=counts(d['motor_age_ms'][active]),
        sequence_lag=counts((tx[active]-ack[active])%65536),
        matched_age_ms=stats(matched_age[valid]*1000),
        overall=window(np.ones(len(t),dtype=bool)),
        speed_bins={f'{lo}_{hi}_rpm':window((abs(d['wheel_rpm'])>=lo)&(abs(d['wheel_rpm'])<hi))
                    for lo,hi in [(0,100),(100,300),(300,600),(600,1000),(1000,2001)]},
        windows={f'{lo}_{hi}_s':window((t>=lo)&(t<hi)) for lo,hi in ([(10,60),(100,150),(263,272),(272,276),(400,450),(525,534),(534,538),(550,600)] if index==0 else [(10,30),(30,35),(35,40)])})
    # Exclude the first second of each newly entered powered BALANCE segment.
    starts = np.flatnonzero(active & ~np.r_[False,active[:-1]])
    settled = active.copy()
    for i in starts: settled &= ~((t>=t[i]) & (t<t[i]+1))
    summary['after_startup_1s'] = window(settled)
    # Distribution by 100 ms blocks. Sampling summaries, not 20 kHz FOC means.
    blocks=[]
    for block in np.unique(np.floor(t[valid]*10).astype(int)):
        m = valid & (t>=block*.1) & (t<(block+1)*.1)
        if m.sum()>=20:
            blocks.append([block*.1, float(np.mean(aligned[m])), float(np.mean(iq[m])), float(np.mean(err[m])), float(np.std(err[m]))])
    b = np.asarray(blocks).reshape(-1,5)
    summary['sampled_100ms_block_mean_difference_a'] = stats(b[:,3])
    peaks = np.flatnonzero(valid)
    peaks = peaks[np.argsort(abs(err[peaks]))[-5:][::-1]]
    summary['largest_sequence_matched_differences'] = [dict(t_s=float(t[i]), iq_a=float(iq[i]), acknowledged_command_a=float(aligned[i]), current_command_a=float(cmd[i]), rpm=float(d['wheel_rpm'][i]), vq_v=float(d['vq_mv'][i]/1000), vbus_v=float(d['vbus_mv'][i]/1000), ack=int(ack[i]), tx=int(tx[i])) for i in peaks]
    np.savez_compressed(OUT/f'review_{index}.npz', t=t, cmd=cmd, iq=iq, aligned=aligned, valid=valid, active=active, err=err, rpm=d['wheel_rpm'], vq=d['vq_mv']/1000, vbus=d['vbus_mv']/1000, blocks=b)
    return summary

def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d=np.load(OUT/'review_0.npz'); t=d['t']; v=d['valid']; b=d['blocks']
    fig, ax=plt.subplots(4,1,figsize=(13,10),layout='constrained',sharex=True)
    ax[0].plot(t[::10],d['rpm'][::10],lw=.8); ax[0].set_ylabel('Wheel speed (rpm)')
    ax[1].plot(b[:,0],b[:,1],label='Acknowledged command',lw=1)
    ax[1].plot(b[:,0],b[:,2],label='Iq feedback',lw=1);ax[1].set_ylabel('100 ms sampled mean (A)');ax[1].legend()
    ax[2].scatter(t[v][::5],d['err'][v][::5],s=.3,alpha=.25,label='Sequence-matched snapshots (1 in 5 shown)')
    ax[2].plot(b[:,0],b[:,3],color='black',lw=.8,label='100 ms sampled mean');ax[2].set_ylabel('Iq - command (A)');ax[2].legend(loc='upper left')
    ax[3].plot(t[::10],d['vbus'][::10],label='Bus voltage');ax[3].plot(t[::10],d['vq'][::10],label='Vq command');ax[3].set_ylabel('Voltage (V)');ax[3].legend();ax[3].set_xlabel('Seconds from capture start')
    for a in ax: a.grid(alpha=.2)
    fig.suptitle('Flywheel FOC: 2026-11-09, 600 s balance capture\n500 Hz telemetry; sequence alignment does not recover 20 kHz ADC timing')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(2,2,figsize=(13,6),layout='constrained')
    for col,(lo,hi) in enumerate([(30,30.4),(530,530.4)]):
        m=(t>=lo)&(t<=hi)&v
        axs[0,col].plot(t[m],d['aligned'][m],'.-',label='Acknowledged command');axs[0,col].plot(t[m],d['iq'][m],'.-',label='Iq feedback');axs[0,col].set_title(f'{lo} s: '+('low speed' if col==0 else 'higher speed'));axs[0,col].set_ylabel('Current (A)');axs[0,col].legend()
        axs[1,col].plot(t[m],d['vq'][m]);axs[1,col].set_ylabel('Vq command (V)');axs[1,col].set_xlabel('Seconds from capture start')
    for a in axs.flat:a.grid(alpha=.2)
    fig.savefig(OUT/'detail.png',dpi=150);plt.close(fig)

def history(plot_only=False):
    if plot_only:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        d=np.load(OUT/'legacy_waveforms.npz');t=d['t']
        fig,ax=plt.subplots(2,2,figsize=(12,6),layout='constrained')
        for j,(lo,hi) in enumerate([(34,34.5),(37.55,38.05)]):
            m=(t>=lo)&(t<=hi)
            ax[0,j].plot(t[m],d['cmd'][m],'.-',label='Latest command')
            ax[0,j].plot(t[m],d['iq'][m],'.-',label='Received Iq')
            ax[1,j].plot(t[m],d['rate_torque'][m],'.-',label='Gyro contribution')
            ax[1,j].plot(t[m],d['reference_torque'][m],'.-',label='Angle/reference contribution')
            ax[0,j].set_ylim(-55,40);ax[1,j].set_ylim(-1.4,1.4)
            ax[0,j].set_title(f'{lo:.2f} - {hi:.2f} s after BALANCE')
            ax[0,j].set_ylabel('Current (A)');ax[1,j].set_ylabel('Command contribution (Nm)')
            ax[1,j].set_xlabel('Seconds from first BALANCE sample')
        for a in ax.flat:a.grid(alpha=.2);a.legend(fontsize=8)
        fig.suptitle('Early run_003: rapid alternating commands emerge before filtering\n100 Hz unfiltered snapshots; command and received Iq have different timestamps')
        fig.savefig(OUT/'early_oscillation.png',dpi=160);plt.close(fig)
        return
    def read(path):
        with path.open(encoding='utf-8-sig') as f:
            rows=list(csv.DictReader(x for x in f if x.strip() and not x.startswith('#')))
        return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    d=read(FILES[4]);m=(d['mode']==2)&((d['flags'].astype(int)&128)!=0)
    d={k:v[m] for k,v in d.items()};t=(d['ms']-d['ms'][0])/1000
    cmd=d['iq_cmd_ma']/1000;iq=d['iq_ma']/1000;rt=10*d['rate_rad_s'];at=-10*d['rate_ref_rad_s']
    legacy=dict(source=str(FILES[4]),time_origin='first BALANCE sample',sample_interval_s=.01,
                torque_equation_max_error_nm=float(np.max(abs(d['torque_cmd_nm']-np.clip(rt+at,-1.6,1.6)))),windows=[])
    for lo,hi in [(5,10),(30,35),(35,38.06),(37,38.06)]:
        m=(t>=lo)&(t<hi);f=np.fft.rfftfreq(m.sum(),.01);band=(f>=10)&(f<=45)
        row=dict(start_s=lo,end_s=hi,command_a=stats(cmd[m]),iq_a=stats(iq[m]),
                 unaligned_difference_a=stats((iq-cmd)[m]),rate_torque_step_rms_nm=float(np.sqrt(np.mean(np.diff(rt[m])**2))),
                 reference_torque_step_rms_nm=float(np.sqrt(np.mean(np.diff(at[m])**2))))
        for name,x in [('command',cmd),('iq',iq),('gyro_contribution',rt),('reference_contribution',at)]:
            p=abs(np.fft.rfft((x[m]-np.mean(x[m]))*np.hanning(m.sum())))**2
            row[name+'_apparent_peak_hz']=float(f[band][np.argmax(p[band])])
        legacy['windows'].append(row)
    np.savez_compressed(OUT/'legacy_waveforms.npz',t=t,cmd=cmd,iq=iq,rate_torque=rt,reference_torque=at)
    baselines=[]
    for name in ['A_shadow_baseline','A_lp8_baseline']:
        p=ROOT/'experiments/2026-11-2_rate_filter/raw'/(name+'.csv');d=read(p)
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
        t=(d['ms']-d['ms'][np.flatnonzero(valid)[0]])/1000
        mask=valid&(t>=10)&(t<160)
        # Welch: only exactly contiguous 2 ms samples. No interpolation.
        cuts=np.r_[0,np.flatnonzero((np.diff(d['tick'])!=1)|(np.diff(mask.astype(int))!=0))+1,len(t)]
        n=512;win=np.hanning(n);f=np.fft.rfftfreq(n,.002)
        signals=np.array([d['rate_rad_s']*180/np.pi,d['torque_cmd_nm'],d['iq_ma']/1000])
        spectra=[];times=np.arange(n);X=np.column_stack([np.ones(n),times])
        for a,z in zip(cuts[:-1],cuts[1:]):
            if not mask[a]:continue
            for start in range(a,z-n+1,n//2):
                y=signals[:,start:start+n].T;y=y-X@np.linalg.lstsq(X,y,rcond=None)[0]
                power=abs(np.fft.rfft(y*win[:,None],axis=0))**2/(500*np.sum(win**2));power[1:-1]*=2
                spectra.append(power)
        psd=np.mean(spectra,axis=0);row=dict(source=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),welch_windows=len(spectra),rpm_mean=float(np.mean(d['wheel_rpm'][mask])),bands={})
        for lo,hi in [(18,30),(20,200),(50,200)]:
            b=(f>=lo)&(f<=hi);rms=np.sqrt(np.sum(psd[b],axis=0)*(f[1]-f[0]))
            row['bands'][f'{lo}_{hi}_hz']=dict(zip(['raw_gyro_deg_s_rms','torque_nm_rms','iq_a_rms'],rms.tolist()))
        baselines.append(row)
    result=dict(legacy=legacy,baselines=baselines,limitations='Snapshots cannot establish the acoustic whine frequency or isolate inner FOC stability. Baselines are one run per mode at different operating points.')
    (OUT/'history.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(result,ensure_ascii=False))

def mechanics():
    results=[]
    for k in range(3):
        with np.load(OUT/f'review_{k}.npz') as z:d={key:z[key] for key in z.files}
        t=d['t'];rows=[]
        for start in np.arange(10,t[-1]-.2,.2):
            a,z=np.searchsorted(t,[start,start+.2]);m=d['active'][a:z]
            if len(m)<95 or not np.all(m):continue
            tt=t[a:z];w=d['rpm'][a:z]*np.pi/30
            if np.min(abs(w))<2 or np.min(w)*np.max(w)<0:continue
            alpha=np.polyfit(tt-tt[0],w,1)[0]
            rows.append([d['iq'][a:z].mean(),w.mean(),np.sign(w.mean()),alpha,d['vq'][a:z].mean()])
        r=np.array(rows);mask=abs(r[:,0])>1;X=r[mask,:3];y=r[mask,3]
        coef=np.linalg.lstsq(X,y,rcond=None)[0];ec=np.linalg.lstsq(r[:,:3],r[:,4],rcond=None)[0]
        results.append(dict(record_index=k,windows=len(r),excited_windows=int(sum(mask)),acceleration_coefficients=coef.tolist(),voltage_coefficients=ec.tolist(),acceleration_residual_rms=float(np.sqrt(np.mean((X@coef-y)**2)))))
    result=dict(results=results,method='Nonoverlapping 200 ms windows, rpm slope by least squares; abs(mean Iq)>1 A and no speed zero crossing; alpha fit to mean Iq, omega, sign omega. No body-rate correction. Exploratory closed-loop association, not torque calibration or causal identification.')
    (OUT/'mechanical_crosscheck.json').write_text(json.dumps(result,indent=2),encoding='utf8')

if __name__=='__main__':
    if '--history-plot' in sys.argv: history(True)
    elif '--history' in sys.argv: history()
    elif '--mechanics' in sys.argv: mechanics()
    elif '--plot' in sys.argv: plot()
    else:
        summaries=[analyze(p,i) for i,p in enumerate(FILES)]
        (OUT/'summary.json').write_text(json.dumps(summaries,ensure_ascii=False,indent=2),encoding='utf8')
        for s in summaries:
            print(json.dumps({k:s[k] for k in ['source','rows','duration_s','overall','sequence_lag','matched_age_ms','sampled_100ms_block_mean_difference_a','largest_sequence_matched_differences']},ensure_ascii=False))
