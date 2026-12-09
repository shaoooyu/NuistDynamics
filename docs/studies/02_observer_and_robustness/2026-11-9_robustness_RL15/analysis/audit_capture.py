"""Audit immutable BIN/CSV and locate push/assistance episodes.

User reports prolonged force and manual recovery near 210 s. No automatic
assignment of hand-release or assistance timing from sensor peaks.
"""
from pathlib import Path
import sys,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];EXP=OUT.parent
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def intervals(t,mask):
    ix=np.flatnonzero(mask)
    if not len(ix):return []
    runs=np.split(ix,np.flatnonzero((np.diff(ix)!=1)|(np.diff(t[ix])>.01))+1)
    return [dict(start=float(t[r[0]]),end=float(t[r[-1]]),received_s=float(len(r)*.002)) for r in runs]


def main():
    paths=sorted(EXP.glob('*.csv'));assert len(paths)==1
    p=paths[0];lines,d,quality,end=load_audited(p)
    cfg=ConfigMetadata()
    for line in lines:cfg.feed(line)
    assert cfg.complete()
    saved=json.loads(p.with_suffix('.config.json').read_text())
    assert all(s in lines for s in saved['metadata'])
    previous=json.loads((ROOT/'experiments/2026-11-9_damping_next/analysis/results.json').read_text())['records'][1]['config']
    assert cfg.values==previous
    savedq=json.loads(p.with_suffix('.quality.json').read_text())
    for k in ['received_samples','mcu_dropped','crc_errors','unavailable_transmitted']:assert quality[k]==savedq[k]
    t=(d['ms']-d['ms'][0])*.001;valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
    q=d['rate_filtered_rad_s']*180/np.pi;angle=d['observer_estimate_rad']*180/np.pi
    peaks,_=find_peaks(np.where(valid,abs(q),0),height=.6,distance=5000,prominence=.4)
    peaks=peaks[t[peaks]>15]
    audits={}
    for lo,hi in [(20,200),(200,220),(220,float(t[-1]))]:
        m=valid&(t>=lo)&(t<=hi)
        audits[str(lo)]=dict(time_range=[lo,hi],valid_samples=int(m.sum()),
            angle_range=np.quantile(angle[m],[0,.5,1]).tolist(),q_range=np.quantile(q[m],[0,.5,1]).tolist(),
            rpm_range=np.quantile(d['wheel_rpm'][m],[0,.5,1]).tolist(),
            command_range=np.quantile(d['torque_cmd_nm'][m],[0,.5,1]).tolist(),
            saturated_received_s=float(np.sum(m&(abs(d['torque_cmd_nm'])>=1.599))*.002),
            dynamic_flags=np.unique(d['dynamic_flags'][m],return_counts=True)[0].tolist())
    gap=np.flatnonzero(np.diff(t)>.02)
    result=dict(file=p.name,config=cfg.values,quality=quality,end=end,duration_s=float(t[-1]),
        missing_pct=100*quality['unavailable_transmitted']/end['samples'],max_gap_ms=float(max(np.diff(t))*1000),
        large_gaps=[dict(start=float(t[k]),end=float(t[k+1])) for k in gap],
        detected_peaks=[dict(time_s=float(t[k]),signed_q_deg_s=float(q[k])) for k in peaks],
        intervals=audits,
        saturation_intervals=intervals(t,valid&(abs(d['torque_cmd_nm'])>=1.599)),
        mode_changes=[dict(time_s=float(t[k]),mode=int(d['mode'][k])) for k in np.r_[0,np.flatnonzero(np.diff(d['mode'])!=0)+1]],
        fault_changes=[dict(time_s=float(t[k]),fault=int(d['faults'][k])) for k in np.r_[0,np.flatnonzero(np.diff(d['faults'])!=0)+1]],
        hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
    np.savez_compressed(OUT/'audited_arrays.npz',**dict(d,t=t,valid=valid))
    (OUT/'audit.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    fig,axes=plt.subplots(5,2,figsize=(15,12),layout='constrained')
    for col,(lo,hi) in enumerate([(20,float(t[-1])),(205,220)]):
        m=(t>=lo)&(t<=hi);ix=np.flatnonzero(m)[::(4 if col==0 else 1)]
        for ax,y,label in zip(axes[:,col],[angle,q,d['wheel_rpm'],d['torque_cmd_nm'],d['iq_ma']*.001],
                             ['Observer angle (deg)','LP8 rate (deg/s)','Wheel (rpm)','Command (nominal Nm)','Measured motor Iq (A)']):
            ax.plot(t[ix],y[ix],lw=.8);ax.set_ylabel(label);ax.grid(alpha=.2)
            if col==0:ax.axvspan(205,220,color='orange',alpha=.12)
        axes[-1,col].set_xlabel('Seconds from first sample')
    axes[0,0].set_title('Full capture; final episode contains manual assistance')
    axes[0,1].set_title('Final episode: release/assistance times not measured')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2),flush=True)


if __name__=='__main__':main()
