"""V3 measured-data analysis. Original captures are read-only.

Time = (capture tick - 1)*0.002 seconds. Windows are explicit; no guessed
vehicle COM or inferred contact force is used. Reuses the previous BIN audit.
"""
from pathlib import Path
import importlib.util
import json
import sys
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
DATA = HERE.parent
ROOT = HERE.parents[2]
spec = importlib.util.spec_from_file_location('previous_analysis', ROOT/'experiments/2026-11-19_moving_reference_on/analysis/analyze_moving_on.py')
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)
old.DATA = DATA
DEG = 180/np.pi
RPM = 30/np.pi
FLAGS = dict(valid=4, update=8, rear_off=16, rear_invalid=32, speed_range=64,
             settling=128, warmup=256, guarded=512, gate_closed=1024,
             slew=2048, limit=4096, bad_time=8192, overflow=16384,
             selected=131072, on=262144, tracking=524288, rear_fault=1048576,
             output_off=2097152, tracking_hold=4194304, window_old=8388608)


def load():
    p = next(p for p in DATA.glob('*V3_20_30_20*.csv') if '.' not in p.stem)
    return dict(path=p, main=old.read(p), **{k: old.read(p.with_suffix('.'+k+'.csv')) for k in ('motion','slow','bias','events')})


def sliced(df, lo, hi):
    return df[(df.t >= lo) & (df.t < hi)]


def describe(x, lo, hi):
    out = old.stats(x, lo, hi)
    b = sliced(x['bias'], lo, hi)
    f = b['flags'].to_numpy(np.int64)
    out['bias_flags_pct'] = {name: float(np.mean((f & bit) != 0)*100) for name, bit in FLAGS.items()}
    out['bias_snapshot_update_s'] = float(np.sum((f & 8) != 0)*0.1)
    good = b[(f & 4) != 0]
    out['mean_valid_window_s_range'] = [float(good.window_s.min()), float(good.window_s.max())] if len(good) else None
    out['mean_valid_rpm_range'] = [float(good.mean_rad_s.min()*RPM), float(good.mean_rad_s.max()*RPM)] if len(good) else None
    out['mean_valid_rpm_average'] = float(good.mean_rad_s.mean()*RPM) if len(good) else None
    m = sliced(x['main'], lo, hi)
    out['torque_abs_max_nm'] = float(m.torque_cmd_nm.abs().max())
    out['flywheel_abs_max_rpm'] = float(m.wheel_rpm.abs().max())
    out['main_fault_count'] = int((m.faults != 0).sum())
    # All endpoints and 10 Hz fractions describe telemetry snapshots, not
    # sub-sample gate timing. Per-window sample loss is quantified separately.
    n_expected = (m.tick.iloc[-1]-m.tick.iloc[0])+1
    out['main_missing_pct'] = float((1-len(m)/n_expected)*100)
    return out


def segments(x):
    out = {}
    for name, col, key, bit in [('balance','mode','main',None), ('rear_enabled','flags','motion',8),
                              ('selected','flags','bias',131072), ('valid','flags','bias',4),
                              ('rear_fault','flags','bias',1048576), ('output_off','flags','bias',2097152)]:
        df=x[key]; v=df[col].to_numpy()
        if bit: v=(v.astype(np.int64)&bit)!=0
        out[name]=old.runs(df.t,v)
    return out


def periodic_holdout(x):
    """Four blocked held-out predictions, fixed 0.5/1 shaft-order basis.

    Trend and harmonic coefficients are estimated using the OTHER three
    blocks. This assesses waveform repeatability, not causal plant dynamics.
    """
    d=sliced(x['main'],72.9,96.9).iloc[::5]
    m=sliced(x['motion'],72.8,97)
    mt=m.t.to_numpy();rpm=m.rear_actual_rpm.to_numpy()
    phase=np.r_[0,np.cumsum(.5*(rpm[1:]+rpm[:-1])*np.diff(mt)/60)]
    t=d.t.to_numpy();turn=np.interp(t,mt,phase)
    X=np.column_stack([np.ones(len(t)),t-t.mean()]+[a for order in (.5,1) for a in (np.sin(2*np.pi*order*turn),np.cos(2*np.pi*order*turn))])
    y=d.observer_estimate_rad.to_numpy()*DEG
    pred=np.full_like(y,np.nan);blocks=[]
    for lo in [72.9,78.9,84.9,90.9]:
        mask=(t>=lo)&(t<lo+6)
        coef=np.linalg.lstsq(X[~mask],y[~mask],rcond=None)[0]
        pred[mask]=X[mask]@coef
        blocks.append(dict(start=lo,rmse_deg=float(np.sqrt(np.mean((y[mask]-pred[mask])**2)))))
    assert np.all(np.isfinite(pred))
    return dict(orders=[.5,1],blocks=blocks,overall_rmse_deg=float(np.sqrt(np.mean((pred-y)**2))))


def plot(x):
    sys.path.insert(0, str(ROOT/'build/scientific_analysis_deps312'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d,m,s,b=[x[k] for k in ('main','motion','slow','bias')]
    d=d[d['mode']==2].iloc[::5]
    f=b['flags'].to_numpy(np.int64); good=(f&4)!=0
    fig,axs=plt.subplots(6,1,figsize=(13,13),sharex=True,layout='constrained')
    axs[0].plot(m.t,m.rear_actual_rpm,lw=.9,label='Actual shaft rpm')
    target=m.rear_target_rpm.copy();target[(m['flags'].to_numpy(int)&8)==0]=0
    axs[0].step(m.t,target,where='post',label='Command (0 plotted when disabled)',lw=1)
    axs[1].plot(d.t,d.wheel_rpm,lw=.8,label='Flywheel rpm')
    axs[1].plot(b.t,np.where(good,b.mean_rad_s*RPM,np.nan),lw=1.8,label='Valid two-turn mean')
    axs[2].plot(s.t,s.slow_applied_rad*DEG,label='Applied slow reference')
    axs[2].axhline(.2,color='grey',ls='--');axs[2].axhline(-.2,color='grey',ls='--')
    axs[3].plot(d.t,d.observer_estimate_rad*DEG,lw=.8,label='Observer roll')
    axs[4].plot(d.t,d.rate_filtered_rad_s*DEG,lw=.8,label='Filtered roll rate')
    axs[5].step(b.t,good,where='post',label='Mean valid (1.0)')
    axs[5].step(b.t,((f&8)!=0)*.75,where='post',label='Moving update (0.75)')
    axs[5].step(b.t,((f&131072)!=0)*.5,where='post',label='Moving selected (0.5)')
    axs[5].step(s.t,((s.slow_flags.to_numpy(int)&4)!=0)*.25,where='post',label='Any slow update (0.25)',alpha=.6)
    for ax,label in zip(axs,['Rear rpm','Flywheel rpm','Slow ref (deg)','Roll (deg)','Rate (deg/s)','State']):
        ax.set_ylabel(label);ax.grid(alpha=.25);ax.legend(fontsize=8,loc='upper right',ncol=2)
        for edge in [63.694,96.934,107.834]: ax.axvline(edge,color='black',lw=.7,ls=':')
        ax.axvspan(63.694,96.934,color='blue',alpha=.04);ax.axvspan(96.934,107.834,color='orange',alpha=.1)
    axs[0].set_title('V3 measured: stationary -> 20 rpm -> 30 rpm -> rear OFF (no return-to-20 segment)')
    axs[-1].set_xlabel('Seconds from capture start')
    fig.savefig(HERE/'v3_measured_overview.png',dpi=150);plt.close(fig)


def main():
    x=load();d,m,s,b,e=[x[k] for k in ('main','motion','slow','bias','events')]
    checked=old.audit(x)
    windows=dict(initial_static=[35,60], full20=[63.694,96.934], valid20=[72.9,96.9],
                 early20=[74,80], late20=[90.9,96.9], full30=[96.934,107.834],
                 valid30=[101.9,107.8], stop_transient=[107.834,120],
                 recovery_static=[120,170], final_static=[162,192])
    results=dict(source=x['path'].name, audit=checked, segments=segments(x),
                 windows={name:describe(x,*w) for name,w in windows.items()},
                 order_fits={name:old.order_fit(x,*windows[name]) for name in ['valid20','valid30']})
    results['periodic_holdout']=periodic_holdout(x)
    previous=json.loads((ROOT/'experiments/2026-11-19_moving_reference_on/analysis/moving_on_results.json').read_text(encoding='utf-8'))
    results['previous_v2_descriptive_comparison']={name:{key:run['windows'][key] for key in run['windows'] if key.startswith('moving')} for name,run in previous.items()}
    # Changing window width shows sensitivity to the cyclic wave and endpoint
    # selection. These ranges are not confidence intervals or paired trials.
    sensitivity=[]
    for width in [4,6,8]:
        a=describe(x,74,74+width);z=describe(x,96.9-width,96.9)
        sensitivity.append(dict(width_s=width, early_rpm=a['wheel_rpm']['mean'],late_rpm=z['wheel_rpm']['mean'],
                                bias_reduction_pct=100*(1-abs(z['wheel_rpm']['mean'])/abs(a['wheel_rpm']['mean'])),
                                two_turn_mean_reduction_pct=100*(1-abs(z['mean_valid_rpm_average'])/abs(a['mean_valid_rpm_average'])),
                                early_valid_mean_rpm=a['mean_valid_rpm_average'], late_valid_mean_rpm=z['mean_valid_rpm_average']))
    results['endpoint_sensitivity_not_CI']=sensitivity
    # Non-overlapping six-second blocks ~= one half-order period at20 rpm.
    results['blocks20']=[dict(start=lo,**describe(x,lo,lo+6)) for lo in [72.9,78.9,84.9,90.9]]
    results['static_blocks']=[dict(start=lo,**describe(x,lo,lo+10)) for lo in [112,122,132,142,152,162,172,182]]
    f=b['flags'].to_numpy(int)
    results['all_bias_flag_counts']={k:int(np.sum((f&bit)!=0)) for k,bit in FLAGS.items()}
    slow=s.slow_applied_rad.to_numpy()*DEG
    results['slow_reference']=dict(min_deg=float(slow.min()), max_deg=float(slow.max()),
                                  final_deg=float(slow[-1]), limit_samples=int(np.sum((s.slow_flags.to_numpy(int)&128)!=0)),
                                  largest_observed_slope_deg_s=float(np.max(np.abs(np.diff(slow)/np.diff(s.t)))))
    # Approximate cross-check only: the capture reads motor feedback separately
    # from the controller's input snapshot, so algebraic reconstruction does
    # not recover exact per-tick integration permission or continuity.
    active=d[(d['mode']==2)&((d.dynamic_flags.to_numpy(int)&30)==0)].copy()
    active['slow_reconstructed_deg']=(active.dynamic_roll_ref_rad+0.550000012/DEG+(0.00364140002/112)*(active.wheel_rpm/RPM+active.rate_rad_s))*DEG
    # User/app_balance.c uses absolute wheel speed = relative + body gyro.
    shared=s.merge(active[['tick','slow_reconstructed_deg']],on='tick')
    results['slow_reconstruction_max_error_deg']=float(np.max(np.abs(shared.slow_applied_rad*DEG-shared.slow_reconstructed_deg)))
    results['post_stop_events']=e[(e.t>=107.8)&(e.t<=120)].to_dict('records')
    results['stop_speed_snapshots']=m[(m.t>=107.8)&(m.t<=109.2)].to_dict('records')
    results['stop_bias_snapshots']=b[(b.t>=107.8)&(b.t<=111.4)].to_dict('records')
    # Frozen vs applied relation: derivative should match the admitted
    # -Ki*two-turn mean; moving integrator never reaches slew/position limit.
    v=sliced(b,72.9,96.9);ff=v['flags'].to_numpy(int);v=v[(ff&8)!=0]
    results['moving_integrator_law_max_error_rad_s']=float(np.max(np.abs(v.proposal_rate_rad_s+2.19999993e-6*v.mean_rad_s)))
    # Fixed-reference instantaneous torque counterfactual, not trajectory replay.
    a=results['windows']['valid20']['slow_deg_first_last']
    results['20rpm_slow_delta_deg']=float(a[1]-a[0])
    results['20rpm_equivalent_torque_change_mNm']=float(-112*(a[1]-a[0])/DEG*1000)
    results['quasistatic_reference_model']=dict(assumption='Fixed effective equilibrium angle, settled fast loop, no gating/slew/saturation; not fitted plant dynamics',
        tau_s=0.00364140002/(112*2.19999993e-6), extra_delay_20rpm_s=3,
        ki_rpm_to_deg_per_s=2.19999993e-6/RPM*DEG)
    def finite(v):
        if isinstance(v,dict):return {k:finite(z) for k,z in v.items()}
        if isinstance(v,list):return [finite(z) for z in v]
        if isinstance(v,float) and not np.isfinite(v):return None
        return v
    (HERE/'v3_results.json').write_text(json.dumps(finite(results),ensure_ascii=False,indent=2),encoding='utf-8')
    if '--no-plot' not in sys.argv:plot(x)
    for name,a in results['windows'].items():
        print(name, json.dumps(dict(rpm=a['wheel_rpm'],angle=a['angle_deg']['detrended_rms'],rate=a['rate_deg_s']['rms'],
            slow=a['slow_deg_first_last'],update=a['bias_flags_pct']['update'],valid=a['bias_flags_pct']['valid'],
            resets=a['bias_resets_change'],mean_range=a['mean_valid_rpm_range'],window=a['mean_valid_window_s_range'],
            torque_peak=a['torque_abs_max_nm']),ensure_ascii=False))
    print('SENSITIVITY',sensitivity)
    print('SLOW',results['slow_reference'])
    print('SEGMENTS',results['segments'])
    print('ORDER',results['order_fits'])
    print('AUDIT',checked['csv_binary_equal'],checked['end'])


if __name__=='__main__':main()
