"""Drift accounting and amplitude/state matched sensitivity; raw files unchanged."""
from pathlib import Path
import json, importlib.util
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
DEG = 180 / np.pi
def read(p): return json.loads(p.read_text(encoding='utf8'))
def module(path):
    s = importlib.util.spec_from_file_location('matching', path)
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m

def main():
    d = np.load(OUT/'audited_arrays.npz'); r = read(OUT/'results.json')
    t = d['t']; valid = d['valid']; flags = d['observer_flags'].astype(int)
    obs = d['observer_estimate_rad'] * DEG; raw = d['roll_rad'] * DEG
    q = (d['rate_rad_s']-d['observer_bias_rad_s']) * DEG
    corr = d['observer_correction_rad'] * DEG; b = d['slow_applied_deg']
    adjacent = np.r_[False, np.diff(d['tick']) == 1]
    windows = {}
    for name, lo, hi in [('last60', t[-1]-60, t[-1]), ('inner_tail',240,280),
                         ('after_last_recovery',r['events'][-1]['anchor_s']+10,t[-1]),
                         ('first_event',88,101)]:
        ids = np.flatnonzero(valid & (t>=lo) & (t<=hi)); a,z = ids[0],ids[-1]
        steps = ids[1:]; exact = steps[adjacent[steps]]; duration = t[z]-t[a]
        net = obs[z]-obs[a]; gy = np.trapezoid(q[ids],t[ids])
        # All endpoints known; integration bridges missing ticks explicitly.
        error = obs[exact]-obs[exact-1]-q[exact]*.002-corr[exact]
        pred_rpm = -net/duration/(6*r['config']['slow.ki'])
        mean_rpm = float(np.trapezoid(d['wheel_rpm'][ids],t[ids])/duration)
        windows[name] = dict(time_s=[float(t[a]),float(t[z])],duration_s=float(duration),
            raw_range_deg=float(np.ptp(raw[ids])),raw_net_deg=float(raw[z]-raw[a]),
            angle_updates=int(np.sum((flags[ids]&1024)!=0)),
            observer_net_deg=float(net),observer_net_rate_deg_s=float(net/duration),
            gyro_integral_deg=float(gy),correction_sum_received_deg=float(np.sum(corr[steps])),
            net_minus_gyro_minus_received_correction_deg=float(net-gy-np.sum(corr[steps])),
            adjacent_step_residual_max_deg=float(np.max(abs(error))),
            missing_ticks=int(d['tick'][z]-d['tick'][a]-(len(ids)-1)),
            slow_start_end_deg=[float(b[a]),float(b[z])],slow_net_deg=float(b[z]-b[a]),
            slow_net_rate_deg_s=float((b[z]-b[a])/duration),
            mean_rpm=mean_rpm,drift_equivalent_rpm=float(pred_rpm),
            equivalent_minus_measured_rpm=float(pred_rpm-mean_rpm),
            relative_equivalent_error=float(abs(pred_rpm/mean_rpm-1)),
            observer_raw_start_end_deg=[float(obs[a]-raw[a]),float(obs[z]-raw[z])])
    # Longest consecutive held raw-angle interval during valid balance.
    cut=np.r_[0,np.flatnonzero((np.diff(raw)!=0)|(np.diff(valid.astype(int))!=0))+1,len(t)]
    runs=[(t[e-1]-t[s],s,e-1) for s,e in zip(cut[:-1],cut[1:]) if valid[s]]
    length,a,z=max(runs)
    helper=module(ROOT/'experiments/2026-11-9_kw_scan/analysis/analyze_followup.py')
    old=read(ROOT/'experiments/2026-11-9_robustness_RL15/analysis/results.json')['events']
    ordinary=read(ROOT/'experiments/2026-11-9_damping_next/analysis/results.json')['records'][1]['events']
    matches={name:[helper.matched(events,r['events'],limit) for limit in [50,100,200,2000]]
             for name,events in [('graded_RL15',old),('ordinary_RL15',ordinary)]}
    result=dict(windows=windows,first_latched_timeout_s=float(t[valid&((flags&4096)!=0)][0]),
        longest_raw_hold=dict(start_s=float(t[a]),end_s=float(t[z]),duration_s=float(length)),
        matches=matches,
        interpretation='Equivalent rpm is a conditional quasi-static drift balance, not an independent physical plant prediction or a gyro bias estimate. Matching envelopes are sensitivity ranges, not confidence intervals. Missing ticks are bridged only for time integration; exact state identity uses adjacent ticks only.')
    (OUT/'drift_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True,layout='constrained')
    ids=np.flatnonzero(valid&(t>=220.992)); ids=ids[::5]; first=ids[0]
    axes[0].plot(t[ids],d['wheel_rpm'][ids],label='Wheel rpm')
    axes[0].axhline(windows['last60']['drift_equivalent_rpm'],ls='--',color='tab:red',label='Last 60 s drift-equivalent rpm (conditional)')
    axes[0].set_ylabel('rpm'); axes[0].legend()
    axes[1].plot(t[ids],obs[ids],label='Observer angle')
    axes[1].plot(t[ids],raw[ids],label='Raw roll (held)');axes[1].set_ylabel('deg');axes[1].legend()
    axes[2].plot(t[ids],obs[ids]-obs[first],label='Observer change')
    axes[2].plot(t[ids],b[ids]-b[first],label='Slow-reference change');axes[2].set_ylabel('deg');axes[2].legend()
    for ax in axes: ax.grid(alpha=.25)
    axes[0].set_title('Ki110 quiet tail: no raw-angle updates or observer corrections')
    axes[-1].set_xlabel('Time from first sample (s)');fig.savefig(OUT/'tail_drift.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__=='__main__': main()
