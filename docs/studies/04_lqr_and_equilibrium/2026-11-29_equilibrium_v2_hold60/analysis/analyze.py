"""60-second hold analysis using the existing audited decoder and event metrics."""
from pathlib import Path
import importlib.util, json, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('hold20_audit',ROOT/'experiments/2026-11-29_equilibrium_v2_hold20/analysis/analyze.py')
audit_module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit_module)
audit_module.OUT=OUT
audit_module.DATA=OUT.parent
audit_module.STEM='20261129_225124_973035_EQ2_W15_hold60_693f9c'
DEG=180/np.pi
EVENTS=[(59.48,122.52),(161.14,228.92)]

def window(d,q,lo,hi):
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002
    s=(t>=lo)&(t<hi);sq=(te>=lo)&(te<hi);w=d['wheel_rpm'][s]
    grid=np.arange(lo,hi,.02);wg=np.interp(grid,t,d['wheel_rpm'])
    return dict(window_s=[lo,hi],mean_rpm=float(np.mean(w)),std_rpm=float(np.std(w)),
        abs_rpm_p95=float(np.quantile(abs(w),.95)),peak_abs_rpm=float(max(abs(w))),
        slope_rpm_s=float(np.polyfit(t[s]-lo,w,1)[0]),
        slope_grid_rpm_s=float(np.polyfit(grid-lo,wg,1)[0]),
        track_rms_deg=float(np.sqrt(np.mean((d['observer_estimate_rad'][s]-d['lqr_reference_rad'][s])**2))*DEG),
        beta_mean_deg=float(np.mean(q['beta_rad'][sq])*DEG),
        beta_slope_deg_s=float(np.polyfit(te[sq]-lo,q['beta_rad'][sq]*DEG,1)[0]),
        residual_mean_deg=float(np.mean(q['residual_rad'][sq])*DEG),
        residual_max_abs_deg=float(max(abs(q['residual_rad'][sq]))*DEG),
        residual_held_fraction=float(np.mean((q['flags'][sq].astype(int)&16384)>0)))

def calculate(d,q,r):
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002
    good=(abs(d['wheel_rpm'])<=100)&(abs(d['rate_filtered_rad_s'])*DEG<=.3)&(abs(d['observer_estimate_rad']-d['lqr_reference_rad'])*DEG<=.05)
    results=[]
    for j,(start,end) in enumerate(EVENTS):
        stop=EVENTS[j+1][0]-1 if j==0 else t[-1]-1
        e=audit_module.event(d,q,r,start,end,stop)
        e['terminal20']=window(d,q,end-20.5,end-.5)
        e['terminal10']=window(d,q,end-10.5,end-.5)
        e['middle20']=window(d,q,start+20,start+40)
        sens=[window(d,q,end+de-20.5,end+de-.5) for de in [-.3,0,.3]]
        e['terminal_sensitivity']={k:[min(v[k] for v in sens),max(v[k] for v in sens)] for k in ['mean_rpm','abs_rpm_p95','slope_rpm_s']}
        e['recovery_sensitivity_s']=[audit_module.recover(t,good,end+de,stop) for de in [-.3,0,.3]]
        s=(t>=start)&(t<end+15);sq=(te>=start)&(te<end+15)
        sf=q['flags'][sq].astype(int);clip=s&((d['lqr_flags'].astype(int)&8)>0)
        e['clipped_samples']=int(sum(clip))
        e['clip_first_last_s']=[float(t[clip][0]),float(t[clip][-1])] if np.any(clip) else None
        e['raw_torque_peak_nm']=float(max(abs(d['lqr_raw_nm'][s])))
        e['eq_guard_fraction_whole_event']=float(np.mean((sf&32768)>0))
        e['eq_range_fraction_whole_event']=float(np.mean((sf&512)>0))
        e['eq_slew_fraction_whole_event']=float(np.mean((sf&1024)>0))
        e['eq_reserve_fraction_whole_event']=float(np.mean((sf&65536)>0))
        e['reference_offset_peak_deg']=float(max(abs(d['slow_applied_rad'][s]))*DEG)
        e['sustained_after10_peak_rpm']=float(max(abs(d['wheel_rpm'][(t>=start+10)&(t<end-.5)])))
        z=e['terminal20'];rec=e['recovery_5s_absolute']
        e['prespecified_pass']=bool(z['abs_rpm_p95']<=150 and abs(z['slope_rpm_s'])<=5 and rec is not None and rec<=8)
        results.append(e)
    # Exact recorded controller coefficients, not a newly identified plant model.
    csv=OUT.parent/(audit_module.STEM+'.csv')
    with csv.open(encoding='utf8') as f:
        head=next(line.strip() for line in f if line.startswith('# lqr '))
    coeff={k:float(v) for item in head.split() if '=' in item for k,v in [item.split('=',1)] if k in ['memory','angle','rate','wheel']}
    ix=np.flatnonzero((t>=EVENTS[1][0])&(t<EVENTS[1][1]))
    i=ix[np.argmax(abs(d['lqr_raw_nm'][ix]))]
    terms=dict(memory=coeff['memory']*d['lqr_previous_nm'][i],
        angle=coeff['angle']*(d['observer_estimate_rad'][i]-d['lqr_reference_rad'][i]),
        rate=coeff['rate']*d['rate_filtered_rad_s'][i],wheel=coeff['wheel']*d['lqr_wheel_rad_s'][i])
    diag=dict(time_s=float(t[i]),coefficients=coeff,terms_nm={k:float(v) for k,v in terms.items()},
        reconstructed_raw_nm=float(sum(terms.values())),recorded_raw_nm=float(d['lqr_raw_nm'][i]),
        same_state_extra_nm_if_wheel_scale2=float(terms['wheel']/3))
    assert abs(diag['reconstructed_raw_nm']-diag['recorded_raw_nm'])<2e-6
    output=dict(events=results,baseline=window(d,q,35,55),boundary_sensitivity_s=.3,saturation_diagnostic=diag)
    (OUT/'metrics.json').write_text(json.dumps(output,indent=2),encoding='utf8')
    fig,ax=plt.subplots(3,2,figsize=(13,9),layout='constrained')
    for j,((start,end),e) in enumerate(zip(EVENTS,results)):
        s=np.flatnonzero((t>=start-3)&(t<end+25))[::10];rel=t[s]-start
        for k,y in enumerate([d['wheel_rpm'][s],d['observer_estimate_rad'][s]*DEG,d['torque_cmd_nm'][s]]):
            ax[k,j].plot(rel,y,lw=1);ax[k,j].axvline(end-start,color='gray',ls=':');ax[k,j].grid(alpha=.2)
            ax[k,j].axvspan(end-start-20.5,end-start-.5,color='green',alpha=.12)
        ax[1,j].plot(rel,d['lqr_reference_rad'][s]*DEG,label='reference');ax[1,j].legend()
        for level in [-150,150]:ax[0,j].axhline(level,color='gray',ls=':',lw=.8)
        ax[0,j].set_title(f'Placement {j+1}; green = final 20 seconds')
        ax[2,j].set_xlabel('Time from first contact (s)')
    for row,label in enumerate(['Wheel rpm','Angle / reference deg','Command torque Nm']):
        for j in range(2):ax[row,j].set_ylabel(label)
    fig.savefig(OUT/'events.png',dpi=150);plt.close(fig)
    print(json.dumps(output,indent=2))

def main():
    d,q,r=audit_module.load()
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002
    fig,ax=plt.subplots(5,1,figsize=(13,11),sharex=True,layout='constrained')
    s=np.flatnonzero(d['mode']==2)[::10];sq=(q['flags'].astype(int)&1)>0
    ax[0].plot(t[s],d['wheel_rpm'][s]);ax[0].axhline(150,ls=':',color='gray');ax[0].axhline(-150,ls=':',color='gray')
    ax[1].plot(t[s],d['observer_estimate_rad'][s]*DEG,label='angle');ax[1].plot(t[s],d['lqr_reference_rad'][s]*DEG,label='reference');ax[1].legend()
    ax[2].plot(te[sq],q['beta_rad'][sq]*DEG,label='beta');ax[2].plot(te[sq],q['residual_rad'][sq]*DEG,label='residual');ax[2].legend()
    ax[3].plot(t[s],d['rate_filtered_rad_s'][s]*DEG);ax[4].plot(t[s],d['torque_cmd_nm'][s])
    for a,label in zip(ax,['Wheel rpm','Angle / reference deg','Beta / residual deg','Body rate deg/s','Command torque Nm']):
        a.set_ylabel(label);a.grid(alpha=.2)
    ax[-1].set_xlabel('Record time (s)');fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    print({k:r[k] for k in ['duration_s','balance_start_s','missing_fraction','faults','clipping_fraction','config_changes']})
    calculate(d,q,r)

if __name__=='__main__':main()
