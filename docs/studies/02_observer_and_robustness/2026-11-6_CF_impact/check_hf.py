"""Check whether elevated HF RMS survives window, time and speed conditioning."""
import json
import numpy as np
import matplotlib.pyplot as plt
from analyze_cf import BASE,OUT,engine
from summarize_cf import NAMES

def main():
    s=json.loads((OUT/'summary.json').read_text());d=json.loads((OUT/'results.json').read_text())
    intervals=s['hf_common_intervals'];rows=[];psds={};n=1024;w=np.hanning(n);f=np.fft.rfftfreq(n,.002)
    for name in NAMES:
        _,a,_,_,_=engine.prev.load(BASE/d[name]['source']);t=(a['ms']-a['ms'][0])*.001
        spectra=[]
        for block,(lo,hi) in enumerate(intervals):
            ids=np.flatnonzero((t>=lo)&(t<hi)&(a['mode']==2)&(a['faults']==0)&(a['filter_valid']==1))
            pieces=np.split(ids,np.flatnonzero(np.diff(a['tick'][ids])!=1)+1)
            for piece in pieces:
                for start in range(0,len(piece)-n+1,n):
                    ix=piece[start:start+n]
                    y=np.column_stack([a['rate_rad_s'][ix]*engine.DEG,a['torque_cmd_nm'][ix],a['iq_ma'][ix]*.001])
                    p=abs(np.fft.rfft((y-y.mean(axis=0))*w[:,None],axis=0))**2/(500*np.sum(w*w));p[1:-1]*=2
                    band=(f>=20)&(f<=30);power=p[band].sum(axis=0)*500/n
                    row=dict(source=name,block=block,time_s=float(t[ix].mean()),rpm=float(a['wheel_rpm'][ix].mean()),
                        lp_rate_rms=float(np.sqrt(np.mean((a['rate_filtered_rad_s'][ix]*engine.DEG)**2))),
                        q_power=float(power[0]),u_power=float(power[1]),iq_power=float(power[2]))
                    rows.append(row);spectra.append(p)
        psds[name]=np.mean(spectra,axis=0)
    def compare(predicate):
        groups={name:[r for r in rows if r['source']==name and predicate(r)] for name in NAMES}
        if any(len(g)==0 for g in groups.values()):return dict(counts={n:len(g) for n,g in groups.items()},ratios=None)
        rms={name:{k:float(np.sqrt(np.mean([r[k] for r in group]))) for k in ['q_power','u_power','iq_power']} for name,group in groups.items()}
        return dict(counts={n:len(g) for n,g in groups.items()},rms=rms,
            ratios={k:rms[NAMES[1]][k]/np.sqrt((rms[NAMES[0]][k]**2+rms[NAMES[2]][k]**2)/2) for k in ['q_power','u_power','iq_power']})
    selections={'all':compare(lambda r:True),'quiet_lp_rms_01':compare(lambda r:r['lp_rate_rms']<=.1)}
    for lo,hi in [(150,200),(200,250),(250,350),(150,250)]:
        selections[f'rpm_{lo}_{hi}']=compare(lambda r:lo<=r['rpm']<hi)
        selections[f'quiet_rpm_{lo}_{hi}']=compare(lambda r:lo<=r['rpm']<hi and r['lp_rate_rms']<=.1)
    leave_one=[compare(lambda r:r['block']!=b) for b in range(len(intervals))]
    out=dict(window_samples=n,overlap=0,windows=rows,selections=selections,leave_one_interval_out=leave_one,
        note='State-conditioned observational windows, not randomized repeated runs. RPM and LP8 gates are sensitivity checks; none replace the primary common-interval calculation.')
    (OUT/'hf_check.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for name in NAMES:
        for i,ax in enumerate(axes):ax.semilogy(f,psds[name][:,i],label=name)
    for ax,label in zip(axes,['Rate PSD (deg/s)^2/Hz','Command PSD (nominal Nm)^2/Hz','Iq PSD A^2/Hz']):
        ax.set(xlim=(10,60),xlabel='Frequency (Hz)',ylabel=label);ax.axvspan(20,30,color='gray',alpha=.12);ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.suptitle('No-push common intervals; contiguous 1024-sample windows; no overlap')
    fig.savefig(OUT/'hf_spectrum.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(selections=selections,leave_one_ratios=[r['ratios'] for r in leave_one]),indent=2))

if __name__=='__main__':main()
