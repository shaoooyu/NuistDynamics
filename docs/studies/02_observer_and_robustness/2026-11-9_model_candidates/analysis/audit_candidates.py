"""Audit new M1/M2 captures. M1 event 5 is explicitly human assisted."""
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

def read(p):return json.loads(p.read_text(encoding='utf8'))
def main():
    rows=[];arrays={};paths=sorted(EXP.glob('*.csv'));assert len(paths)==2
    old=read(ROOT/'experiments/2026-11-9_robustness_RL15/analysis/results.json')['config']
    fig,axes=plt.subplots(4,2,figsize=(14,10),layout='constrained')
    for i,p in enumerate(paths):
        print('Auditing',p.name,flush=True)
        lines,d,quality,end=load_audited(p);meta=ConfigMetadata()
        for line in lines:meta.feed(line)
        assert meta.complete()
        assert all(s in lines for s in read(p.with_suffix('.config.json'))['metadata'])
        for k in ['received_samples','mcu_dropped','crc_errors','unavailable_transmitted']:
            assert quality[k]==read(p.with_suffix('.quality.json'))[k]
        c=meta.values;t=(d['ms']-d['ms'][0])*.001
        valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        q=d['rate_filtered_rad_s']*180/np.pi
        peaks,_=find_peaks(np.where(valid,abs(q),0),height=.6,distance=5000,prominence=.4)
        peaks=peaks[t[peaks]>30]
        row=dict(name=f'M{i+1}',file=p.name,config=c,config_diff={k:[old.get(k),v] for k,v in c.items() if old.get(k)!=v},
                 quality=quality,end=end,duration_s=float(t[-1]),missing_pct=100*quality['unavailable_transmitted']/end['samples'],
                 max_gap_ms=float(max(np.diff(t))*1000),
                 detected_peaks=[dict(number=j+1,anchor_s=float(t[k]),q_deg_s=float(q[k])) for j,k in enumerate(peaks)],
                 mode_changes=[dict(t=float(t[k]),mode=int(d['mode'][k])) for k in np.r_[0,np.flatnonzero(np.diff(d['mode'])!=0)+1]],
                 fault_values=np.unique(d['faults']).tolist(),
                 hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
        rows.append(row);arrays.update({f'{i}_{k}':v for k,v in dict(d,t=t,valid=valid).items()})
        ix=np.flatnonzero(t>20)[::4]
        for ax,y,label in zip(axes[:,i],[d['observer_estimate_rad']*180/np.pi,q,d['wheel_rpm'],d['torque_cmd_nm']],['Observer angle (deg)','LP8 rate (deg/s)','Wheel (rpm)','Nominal torque (Nm)']):
            ax.plot(t[ix],y[ix],lw=.6);ax.set_ylabel(label);ax.grid(alpha=.2)
            for j,k in enumerate(peaks):ax.axvline(t[k],color='gray',lw=.5)
            if i==0 and len(peaks)>=5:ax.axvspan(t[peaks[4]]-5,t[peaks[4]]+12,color='orange',alpha=.2)
        axes[0,i].set_title(row['name']+(' event 5: human assisted, excluded' if i==0 else ''))
        axes[-1,i].set_xlabel('Seconds from first sample')
        print(json.dumps({k:v for k,v in row.items() if k not in ['config','quality','hashes']},indent=2),flush=True)
    np.savez_compressed(OUT/'audited_arrays.npz',**arrays)
    (OUT/'audit.json').write_text(json.dumps(dict(records=rows,user_exclusions=[dict(group='M1',event=5,reason='Excessive prolonged push and manual assistance; all other events user confirms normal.')]),indent=2),encoding='utf8')
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)

if __name__=='__main__':main()
