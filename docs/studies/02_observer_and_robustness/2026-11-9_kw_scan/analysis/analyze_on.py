"""Reuse frozen Nov 8 metrics; add slow-ON audit and inter-day comparisons.

User: A/B/C, ~90 s quiet then six alternating pushes ~20 s apart, no other
touches or mechanical/observer changes. Filenames corrected from slow_shadow to
slow_on; original run argv retained. See rename_manifest.json for the mapping.
"""
from pathlib import Path
import importlib.util,json,contextlib
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
PREV=ROOT/'experiments/2026-11-8_kw_scan/analysis'
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def span(v):return np.quantile(v,[0,.5,1]).tolist()
def main():
    m=module('on_base',PREV/'analyze_kw.py');m.OUT=OUT;m.EXP=OUT.parent
    # The base routine's zero-slow residual is replaced below: its equation
    # omits the applied reference and is intentionally not used for ON audit.
    with (OUT/'base_audit.log').open('w',encoding='utf8') as log,contextlib.redirect_stdout(log):m.main()
    records=json.loads((OUT/'results.json').read_text());a=np.load(OUT/'audited_arrays.npz')
    extra=[];slow_arrays={}
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,3,figsize=(14,9),sharex='col',layout='constrained')
    for i,r in enumerate(records):
        d={key[len(str(i))+1:]:a[key] for key in a.files if key.startswith(f'{i}_')}
        c=r['config'];t=d['t'];v=d['valid'];tick=d['tick'];flags=d['dynamic_flags'].astype(int)
        assert c['slow.mode']==2 and c['observer.mode']==2 and len(r['events'])==6
        assert all(t>70 for t in [e['anchor_s'] for e in r['events']])
        # No configuration difference other than K/W/slow is permitted.
        old=json.loads((PREV/'results.json').read_text())[i]['config']
        assert all(old[k]==value for k,value in c.items() if k!='slow.mode')
        cont=np.r_[False,np.diff(tick)==1];unclipped=v&cont&((flags&6)==0)
        omega=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        b=d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])+c['dynamic.w']/c['dynamic.k']*omega
        b[~unclipped]=np.nan;bdeg=b*180/np.pi
        actual=c['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s']
        torque_error=float(max(abs(np.clip(actual[v],-c['limit.torque_nm'],c['limit.torque_nm'])-d['base_nm'][v])))
        rate_expected=np.clip(c['dynamic.k']/c['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad']),-c['limit.rate_ref_rad_s'],c['limit.rate_ref_rad_s'])
        rate_error=float(max(abs(rate_expected[v]-d['dynamic_rate_ref_rad_s'][v])))
        r['controller_residual_max_nm']=torque_error;r['rate_reference_residual_max_rad_s']=rate_error
        assert torque_error<1e-6 and rate_error<1e-6
        maskstep=unclipped&np.r_[False,unclipped[:-1]]
        change=np.r_[np.nan,np.diff(bdeg)]
        assert np.max(abs(change[maskstep]))<c['slow.slew_deg_s']*.002+2e-7
        assert np.nanmax(abs(bdeg))<c['slow.limit_deg']+1e-6
        gate=(abs(d['rate_filtered_rad_s'])*180/np.pi>c['slow.rate_gate_deg_s'])|(abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*180/np.pi>c['slow.angle_gate_deg'])|((flags&62)!=0)
        # b[n+1] is state after gating at n, no inference across missing ticks.
        frozen=np.r_[False,gate[:-1]]&maskstep
        freeze_error=float(max(abs(change[frozen]),default=0))
        assert freeze_error<2e-7
        qf=d['rate_filtered_rad_s']*180/np.pi
        of=d['observer_flags'].astype(int);timeout=np.flatnonzero(v&((of&4096)!=0))
        eventextra=[]
        for e in r['events']:
            at=e['anchor_s'];pre=v&(t>=at-3)&(t<at-1);push=(t>=at-.2)&(t<at+2)&unclipped
            eventextra.append(dict(number=e['number'],pre_rpm=e['pre_rpm'],pre_slow_deg=float(np.nanmedian(bdeg[pre])),
                slow_range_during_early_recovery_deg=float(np.nanmax(bdeg[push])-np.nanmin(bdeg[push]))))
        segments={}
        first=r['events'][0]['anchor_s']
        for label,lo,hi in [('quiet_early',20,40),('before_first',first-22,first-2),('final',t[-1]-20,t[-1])]:
            mask=v&(t>=lo)&(t<hi)
            segments[label]=dict(time_s=[float(lo),float(hi)],rpm=span(d['wheel_rpm'][mask]),mean_abs_rpm=float(np.mean(abs(d['wheel_rpm'][mask]))),
                slow_deg=span(bdeg[mask&unclipped]),qf_rms_deg_s=float(np.sqrt(np.mean(qf[mask]**2))))
        r['slow']=dict(reconstructed_applied_deg=span(bdeg[unclipped]),max_step_deg=float(max(abs(change[maskstep]))),
            motion_gate_freeze_step_max_deg=freeze_error,events=eventextra,segments=segments,
            fraction_at_limit=float(np.mean(abs(bdeg[unclipped])>=c['slow.limit_deg']-1e-5)))
        slow_arrays[f'{i}_slow_applied_rad']=b
        extra.append(dict(name=r['name'],first_push_s=first,events_s=[e['anchor_s'] for e in r['events']],
            total_seconds=r['duration_s'],missing_pct=r['missing_pct'],controller_error=torque_error,
            pre_rpm_median=float(np.median([e['pre_rpm'] for e in r['events']])),event_medians=r['event_medians'],slow=r['slow'],
            first_timeout_s=float(t[timeout[0]]) if len(timeout) else None))
        bg=d['bg']
        for n in [512,1024]:
            r['background'].setdefault('hf_pre_push',{})[str(n)]=m.hfmod.hf(d,v&(t>=first-25)&(t<first-3),n)
        for ax,y in zip(axes[:,i],[d['wheel_rpm'],bdeg,qf]):
            ix=np.flatnonzero(v)[::5];ax.plot(t[ix],y[ix],lw=.6)
            for e in r['events']:ax.axvline(e['anchor_s'],color='gray',alpha=.3)
            ax.grid(alpha=.2)
        axes[0,i].set_title(r['name']);axes[2,i].set_xlabel('Seconds from first sample')
        print(json.dumps(extra[-1],indent=2),flush=True)
    for ax,label in zip(axes[:,0],['Wheel (rpm)','Reconstructed slow reference (deg)','LP8 rate (deg/s)']):ax.set_ylabel(label)
    fig.savefig(OUT/'slow_reference.png',dpi=150);plt.close(fig)
    (OUT/'results.json').write_text(json.dumps(records,indent=2,allow_nan=False),encoding='utf8')
    (OUT/'slow_audit.json').write_text(json.dumps(extra,indent=2,allow_nan=False),encoding='utf8')
    np.savez_compressed(OUT/'slow_reconstruction.npz',**slow_arrays)
    for file in ['compare_kw.py','analyze_ringdown.py']:
        m=module('on_'+file[:-3],PREV/file);m.OUT=OUT
        with (OUT/(file[:-3]+'.log')).open('w',encoding='utf8') as log,contextlib.redirect_stdout(log):m.main()
    print('COMPLETED: input audit, slow reference reconstruction, metrics and ringdown sensitivity')
if __name__=='__main__':main()
