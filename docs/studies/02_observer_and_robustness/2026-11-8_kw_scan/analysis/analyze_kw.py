"""Audited observer-ON K/W push comparison. Raw captures are immutable."""
from pathlib import Path
import sys, json, hashlib, importlib.util
import numpy as np
ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
EXP = OUT.parent
sys.path.insert(0, str(ROOT/'tools'))
sys.path.append(str(ROOT/'build/research_deps'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
spec=importlib.util.spec_from_file_location('kw_hf',ROOT/'experiments/2026-11-6_CB_p21/analyze_cb.py')
hfmod=importlib.util.module_from_spec(spec);spec.loader.exec_module(hfmod)
DEG=180/np.pi

def main():
    results=[]; cache=[]
    fig,ax=plt.subplots(4,3,figsize=(16,11),sharex='col',layout='constrained')
    for col,path in enumerate(sorted(EXP.glob('*.csv'))):
        lines,d,quality,end=load_audited(path)
        cfg=ConfigMetadata()
        for line in lines:cfg.feed(line)
        assert cfg.complete()
        assert all(s in lines for s in json.loads(path.with_suffix('.config.json').read_text())['metadata'])
        t=(d['ms']-d['ms'][0])*.001
        valid=(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        angle=d['observer_estimate_rad']*DEG; raw=d['roll_rad']*DEG; q=d['rate_filtered_rad_s']*DEG
        peaks,_=find_peaks(np.where(valid,abs(q),0),height=.6,distance=5000,prominence=.4)
        peaks=peaks[t[peaks]>15]
        print(path.name,'duration',t[-1],'valid',t[valid][[0,-1]],'peaks',[(round(t[i],3),round(q[i],3)) for i in peaks],flush=True)
        ev=[]
        for n,pk in enumerate(peaks,1):
            # Signed rate maximum is an event alignment point, not measured hand release.
            anchor=t[pk]; direction=float(np.sign(q[pk])); pre=valid&(t>=anchor-3)&(t<anchor-1)
            baseline=float(np.median(angle[pre])); rpm0=float(np.median(d['wheel_rpm'][pre]))
            m=valid&(t>=anchor-.5)&(t<anchor+1.0)
            first=float(np.max(direction*(angle[m]-baseline)))
            rev=valid&(t>=anchor+.15)&(t<anchor+4)
            reverse=float(max(0,np.max(-direction*(angle[rev]-baseline))))
            span=valid&(t>=anchor-.5)&(t<anchor+8)
            rec=[]
            variants=[]
            for offset in [-.02,0,.02]:
                b=baseline+offset
                good=valid&(abs(angle-b)<=.05)&(abs(q)<=.3)
                bad=~good
                counts=np.r_[0,np.cumsum(bad)]
                ids=np.flatnonzero(good&(t>=anchor)&(t<anchor+8))
                jj=np.searchsorted(t,t[ids]+2)
                ok=jj<len(t);ids=ids[ok];jj=jj[ok]
                # Require no missing interval > 34 ms in a declared settled window.
                gaps=np.r_[False,np.diff(t)>.034];gc=np.r_[0,np.cumsum(gaps)]
                passing=(counts[jj+1]-counts[ids]==0)&(gc[jj+1]-gc[ids+1]==0)
                rec.append(float(t[ids[passing][0]]-anchor) if passing.any() else None)
                f=float(np.max(direction*(angle[m]-b)));r=float(max(0,np.max(-direction*(angle[rev]-b))))
                variants.append(r/f if f>0 else None)
            rpm_exc=float(np.max(abs(d['wheel_rpm'][span]-rpm0)))
            e=dict(number=n,anchor_s=float(anchor),direction=direction,pre_roll_deg=baseline,pre_rpm=rpm0,
                   first_deg=first,reverse_deg=reverse,reverse_ratio=reverse/first,
                   reverse_ratio_offset_sensitivity=variants,recovery_s=rec[1],recovery_offset_sensitivity=rec,
                   q_initial_deg_s=float(abs(q[pk])),q_full_deg_s=float(max(abs(q[span]))),
                   wheel_excursion_rpm=rpm_exc,wheel_per_initial_q=rpm_exc/abs(q[pk]),
                   peak_abs_rpm=float(max(abs(d['wheel_rpm'][span]))),
                   peak_torque_nm=float(max(abs(d['torque_cmd_nm'][span]))),
                   saturation_received_s=float(np.sum(abs(d['torque_cmd_nm'][span])>=1.599)*.002),
                   roll_raw_first_deg=float(max(direction*(raw[m]-np.median(raw[pre])))),
                   iae_per_first_s=float(np.trapezoid(abs(angle[span]-baseline),t[span])/first))
            ev.append(e)
        bg=valid&(t>20)
        for e in ev:bg&=~((t>=e['anchor_s']-4)&(t<e['anchor_s']+10))
        raw_u=cfg.values['dynamic.k']*(d['observer_estimate_rad']-np.deg2rad(cfg.values['reference.trim_deg']))+8*d['rate_filtered_rad_s']+6*d['rate_slow_rad_s']
        # Wheel feedback is one control tick old in the recorded packet.
        prior_w=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        raw_u+=cfg.values['dynamic.w']*prior_w
        continuous=np.r_[False,np.diff(d['tick'])==1]
        check=valid&continuous&(d['dynamic_flags']==1)
        residual=float(max(abs(raw_u[check]-d['base_nm'][check])))
        of=d['observer_flags'].astype(int)
        r=dict(name=['A_K100_W36414','B_K106_W36414','C_K106_W4200'][col],file=path.name,config=cfg.values,
               duration_s=float(t[-1]),quality=quality,end=end,
               missing_pct=100*quality['unavailable_transmitted']/(quality['received_samples']+quality['unavailable_transmitted']),
               max_gap_ms=float(np.diff(d['ms']).max()),active_samples=int(valid.sum()),
               controller_residual_max_nm=residual,events=ev,
               background=dict(seconds_received=float(bg.sum()*.002),rpm_mean=float(np.mean(d['wheel_rpm'][bg])),
                 rpm_range=np.quantile(d['wheel_rpm'][bg],[0,.5,1]).tolist(),qf_rms_deg_s=float(np.sqrt(np.mean(q[bg]**2))),
                 torque_rms_nm=float(np.sqrt(np.mean(d['torque_cmd_nm'][bg]**2))),
                 hf={str(n):hfmod.hf(d,bg,n) for n in [512,1024]}),
               observer=dict(max_disagreement_deg=float(max(abs(angle[valid]-raw[valid]))),
                 flag_received_fractions={str(bit):float(np.mean((of[valid]&bit)!=0)) for bit in [8,64,128,256,512,1024,2048,4096]}),
               hashes={ext:hashlib.sha256(path.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
        for metric in ['first_deg','reverse_ratio','recovery_s','q_initial_deg_s','wheel_excursion_rpm','wheel_per_initial_q','peak_torque_nm','iae_per_first_s']:
            x=[(8.0 if e[metric] is None else e[metric]) for e in ev] if metric=='recovery_s' else [e[metric] for e in ev if e[metric] is not None]
            r.setdefault('event_medians',{})[metric]=float(np.median(x)) if x else None
        r['recovery_censored_count']=sum(e['recovery_s'] is None for e in ev)
        r['recovery_median_convention']='Censored events retained as >=8 s; finite reported median unchanged by any larger substitution.'
        for row,y in enumerate([angle,q,d['wheel_rpm'],d['torque_cmd_nm']]):
            ix=np.flatnonzero(valid&(t>20))[::5]
            ax[row,col].plot(t[ix],y[ix],lw=.6)
            if row==0:ax[row,col].plot(t[ix],raw[ix],lw=.5,alpha=.45,label='raw roll')
            for e in ev:ax[row,col].axvline(e['anchor_s'],color='gray',alpha=.3)
            ax[row,col].grid(alpha=.2)
        ax[0,col].set_title(r['name']);ax[-1,col].set_xlabel('Seconds from first sample')
        results.append(r);cache.append((t,d,valid,bg))
    for a,label in zip(ax[:,0],['Observer angle (deg)','LP8 rate (deg/s)','Wheel (rpm)','Command (nominal Nm)']):a.set_ylabel(label)
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    (OUT/'results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
    np.savez_compressed(OUT/'audited_arrays.npz',**{f'{i}_{k}':v for i,(t,d,valid,bg) in enumerate(cache) for k,v in dict(d,t=t,valid=valid,bg=bg).items()})
    print(json.dumps([{k:r[k] for k in ['name','missing_pct','controller_residual_max_nm','event_medians','background','observer']} for r in results],indent=2))

if __name__=='__main__':main()
