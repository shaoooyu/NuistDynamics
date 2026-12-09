"""Audit the nominal 'fixed' capture as actual autonomous balance with two touches."""
from pathlib import Path
import sys, json, hashlib
import numpy as np
OUT=Path(__file__).resolve().parent; ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'));sys.path.append(str(ROOT/'build/research_deps'))
from config_contract import ConfigMetadata
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi

def runs(mask,t):
    edges=np.diff(np.r_[False,mask,False].astype(int)); starts=np.flatnonzero(edges==1);ends=np.flatnonzero(edges==-1)
    return [[float(t[a]),float(t[z-1]),float(t[z-1]-t[a]+.002)] for a,z in zip(starts,ends)]

def main():
    p=next(OUT.parent.glob('*214750*_gyro_fixed_warm_180s_*.csv'))
    # --reaudit regenerates the cache from independently replayed BIN/CSV.
    if '--reaudit' in sys.argv or not (OUT/'gyro_fixed_arrays.npz').exists():
        from analyze_phase_blocks import load_audited
        _, arrays, quality, end=load_audited(p)
        np.savez_compressed(OUT/'gyro_fixed_arrays.npz',**arrays)
        (OUT/'gyro_fixed_audit.json').write_text(json.dumps(dict(quality=quality,end=end,
            duration_s=float((arrays['ms'][-1]-arrays['ms'][0])*.001)),indent=2),encoding='utf8')
    d=np.load(OUT/'gyro_fixed_arrays.npz'); audit=json.loads((OUT/'gyro_fixed_audit.json').read_text())
    c=ConfigMetadata()
    with p.open(encoding='utf8') as h:
        for line in h:
            if line.startswith('tick,'):break
            c.feed(line.strip())
    assert c.complete();c=c.values
    side=json.loads(p.with_suffix('.quality.json').read_text())
    for k in audit['quality']: assert audit['quality'][k]==side[k]
    t=(d['ms']-d['ms'][0])*.001
    valid=(d['mode']==2)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)&((d['dynamic_flags'].astype(int)&1)!=0)&(d['faults']==0)
    adj=np.r_[False,np.diff(d['tick'])==1];good=valid&adj&((d['dynamic_flags'].astype(int)&6)==0)
    raw=d['roll_rad']*DEG;obs=d['observer_estimate_rad']*DEG;q=d['rate_filtered_rad_s']*DEG
    omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    b=(d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])+c['dynamic.w']/c['dynamic.k']*omega)*DEG
    b[~good]=np.nan
    assert np.nanmax(abs(b))<c['slow.limit_deg']+1e-5
    peaks,_=find_peaks(np.where(valid,abs(q),0),height=.5,prominence=.4,distance=2500)
    peaks=peaks[t[peaks]>20];assert len(peaks)==2
    def stats(lo,hi):
        ids=np.flatnonzero(valid&(t>=lo)&(t<hi));a,z=ids[0],ids[-1];duration=t[z]-t[a]
        f=d['observer_flags'][ids].astype(int)
        return dict(window_s=[float(t[a]),float(t[z])],samples=len(ids),
            rpm_min_median_max=np.quantile(d['wheel_rpm'][ids],[0,.5,1]).tolist(),
            rpm_abs_mean=float(np.mean(abs(d['wheel_rpm'][ids]))),
            slow_min_median_max=np.nanquantile(b[ids],[0,.5,1]).tolist(),
            slow_limit_fraction=float(np.mean(abs(b[ids][np.isfinite(b[ids])])>=.09999)),
            raw_range_deg=float(np.ptp(raw[ids])),raw_net_deg=float(raw[z]-raw[a]),
            observer_net_deg=float(obs[z]-obs[a]),observer_raw_min_median_max=np.quantile(obs[ids]-raw[ids],[0,.5,1]).tolist(),
            gyro_mean_deg_s=float(np.mean(d['rate_rad_s'][ids])*DEG),
            gyro_integral_deg=float(np.trapezoid(d['rate_rad_s'][ids]*DEG,t[ids])),
            correction_received_sum_deg=float(np.sum(d['observer_correction_rad'][ids[1:]])*DEG),
            angle_updates=int(np.sum((f&1024)!=0)),
            missing_ticks=int(d['tick'][z]-d['tick'][a]-(len(ids)-1)))
    events=[]
    for k in peaks:
        at=t[k];events.append(dict(anchor_s=float(at),signed_q_peak=float(q[k]),
            pre=stats(at-10,at-2),near=stats(at-2,at+10),post=stats(at+10,at+20)))
    # Hold intervals reflect exact angle equality, not physical stationarity.
    cuts=np.r_[0,np.flatnonzero((np.diff(raw)!=0)|(np.diff(valid.astype(int))!=0))+1,len(t)]
    holds=[stats(float(t[a]),float(t[z-1]+.001)) for a,z in zip(cuts[:-1],cuts[1:]) if valid[a] and t[z-1]-t[a]>15]
    old=json.loads((OUT/'results.json').read_text())['config']
    limit=good&(abs(b)>=.09999)
    # Small telemetry gaps can fragment runs; merge only <=20 ms and explicitly report this.
    rr=runs(limit,t);merged=[]
    for a,z,dur in rr:
        if merged and a-merged[-1][1]<=.02:merged[-1][1]=z;merged[-1][2]+=dur
        else:merged.append([a,z,dur])
    result=dict(file=p.name,user_context='User confirms autonomous balance and two touches on the body; exact times not provided. Not a fixed-body calibration.',
        config=c,config_diff_vs_Ki110={k:[old[k],v] for k,v in c.items() if old[k]!=v},
        audit=audit,first_valid_s=float(t[valid][0]),slow_range_deg=np.nanquantile(b,[0,.5,1]).tolist(),
        at_limit_observed_seconds=float(np.sum(limit)*.002),limit_runs_gap_tolerance_20ms=[s for s in merged if s[2]>.1],
        events=events,held_angle_intervals=holds,
        blocks30=[stats(s,min(s+30,t[-1]+.001)) for s in range(30,600,30)],
        hashes={ext:hashlib.sha256(p.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
    (OUT/'warm_balance_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    fig,axes=plt.subplots(5,1,figsize=(13,12),sharex=True,layout='constrained');ids=np.flatnonzero(valid&(t>10))[::5]
    axes[0].plot(t[ids],d['wheel_rpm'][ids],lw=.7);axes[0].axhline(0,color='gray',lw=.5)
    axes[1].plot(t[ids],b[ids]);axes[1].axhline(-.1,color='tab:red',ls='--');axes[1].axhline(.1,color='tab:red',ls='--')
    axes[2].plot(t[ids],raw[ids],label='CH040 angle');axes[2].plot(t[ids],obs[ids],label='Observer');axes[2].legend()
    axes[3].plot(t[ids],obs[ids]-raw[ids],lw=.8)
    axes[4].plot(t[ids],q[ids],lw=.7)
    for ax,label in zip(axes,['Wheel (rpm)','Slow reference (deg)','Angle (deg)','Observer - CH040 (deg)','LP8 rate (deg/s)']):
        ax.set_ylabel(label);ax.grid(alpha=.2)
        for at in t[peaks]:ax.axvline(at,color='tab:red',ls=':',alpha=.7)
    axes[0].set_title('600 s autonomous balance: two body touches; K112 / Rlow18 / Ki110')
    axes[-1].set_xlabel('Time from first recorded sample (s)');fig.savefig(OUT/'warm_balance_overview.png',dpi=150);plt.close(fig)
    print(json.dumps({k:result[k] for k in ['config_diff_vs_Ki110','slow_range_deg','at_limit_observed_seconds','limit_runs_gap_tolerance_20ms','events','held_angle_intervals']},indent=2))

if __name__=='__main__':main()
