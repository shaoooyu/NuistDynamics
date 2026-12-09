"""Six hand pushes: source audit, local recovery metrics and ringdown sensitivity.

No measured force/contact signal is available. All event times are kinematic
threshold crossings, not measured contact or release. Raw files are immutable.
"""
from pathlib import Path
import hashlib
import importlib.util
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_phase_blocks import load_audited
from analyze_dynamic_feedback import audit_arrays
from analyze_identification import high_band

OUT = BASE / 'analysis'
DEG = 180 / np.pi


def span(x):
    return [float(np.min(x)), float(np.median(x)), float(np.max(x))]


def binned(t, values, width=.02):
    ids = np.floor(t / width + 1e-7).astype(int)
    count = np.bincount(ids)
    good = count > 0
    return (np.bincount(ids, weights=t)[good] / count[good],
            {k: np.bincount(ids, weights=v)[good] / count[good]
             for k, v in values.items()}, count[good])


def crossing(t, q, low, high, threshold):
    ids = np.flatnonzero((t >= low) & (t < high) & (abs(q) >= threshold))
    if not len(ids):
        raise ValueError('Missing threshold crossing')
    return float(t[ids[0]])


def recovery(t, theta, q, origin, peak_time, baseline, band, rate_band, hold):
    good = (abs(theta - baseline) <= band) & (abs(q) <= rate_band)
    n = int(round(hold / .02))
    count = np.convolve(good.astype(int), np.ones(n, dtype=int), mode='valid')
    ids = np.flatnonzero((t[:len(count)] >= peak_time) &
                        (t[:len(count)] < origin + 8) & (count == n))
    return float(t[ids[0]] - origin) if len(ids) else None


def ringdown_fit(t, y, offset, end=6.):
    mask = (t >= offset) & (t < end)
    x, y = t[mask] - offset, y[mask]
    # The constant/linear terms accommodate local reference drift; they do not
    # estimate external force or imply a unique physical second-order plant.
    best = None
    for decay in np.arange(.25, 2.401, .025):
        env = np.exp(-decay * x)
        for frequency in np.arange(.35, .901, .005):
            a = np.column_stack([np.ones(len(x)), x,
                                 env * np.cos(2*np.pi*frequency*x),
                                 env * np.sin(2*np.pi*frequency*x)])
            beta = np.linalg.lstsq(a, y, rcond=None)[0]
            err = float(np.mean((y - a @ beta)**2))
            if best is None or err < best['mse_deg2']:
                best = dict(offset_s=offset, end_s=end, decay_per_s=float(decay),
                            frequency_hz=float(frequency), mse_deg2=err,
                            rmse_deg=float(np.sqrt(err)),
                            r_squared=float(1 - err/np.var(y)), beta=beta.tolist())
    best['equivalent_zeta'] = best['decay_per_s'] / np.hypot(
        best['decay_per_s'], 2*np.pi*best['frequency_hz'])
    return best


def main():
    OUT.mkdir(exist_ok=True)
    source = BASE / 'DYN100_manual_01.csv'
    sources = [source, source.with_suffix('.bin'), source.with_suffix('.quality.json')]
    hashes = {str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    lines, d, quality, end = load_audited(source)
    dynamic = audit_arrays(lines, d)
    t = (d['ms'] - d['ms'][0]) * .001
    valid = ((d['mode'] == 2) & (d['faults'] == 0) &
             ((d['flags'].astype(int) & 159) == 159) & (d['filter_valid'] == 1))
    assert not np.any(d['applied_nm']) and not np.any(d['run_id'])
    assert not np.any(d['faults']) and np.all(np.diff(d['tick']) > 0)
    first_balance = float(t[valid][0])
    assert valid[t > first_balance].all()
    bt, b, counts = binned(t[valid], dict(theta=d['roll_rad'][valid]*DEG,
        q=d['rate_filtered_rad_s'][valid]*DEG, wheel=d['wheel_rpm'][valid],
        command=d['torque_cmd_nm'][valid]))
    assert np.max(np.diff(bt)) < .04
    qf = d['rate_filtered_rad_s'] * DEG
    angle = d['roll_rad'] * DEG
    windows = [(27, 32), (49, 54), (69, 74), (89, 94), (109, 114), (130, 135)]
    # These disjoint brackets follow the stated six-push schedule and the whole
    # trace. Sub-threshold autonomous events remain in the background analysis.
    events = []
    for i, (lo, hi) in enumerate(windows):
        onset = crossing(t, qf, lo, hi, .6)
        onset_span = [crossing(t, qf, lo, hi, v) for v in [.3, .6, 1.]]
        pre = valid & (t >= onset - 2) & (t < onset - .5)
        baseline = float(np.median(angle[pre]))
        m = valid & (t >= onset - .1) & (t < onset + 8)
        bm = (bt >= onset - .1) & (bt < onset + 8)
        recovery_mask = (bt >= onset - .1) & (bt < onset + 11)
        sign = int(np.sign(qf[np.flatnonzero(t >= onset)[0]]))
        first_ids = np.flatnonzero((bt >= onset) & (bt < onset + .8))
        i1 = first_ids[np.argmax(sign*(b['theta'][first_ids]-baseline))]
        second_ids = np.flatnonzero((bt >= bt[i1]+.1) & (bt < onset + 2.8))
        i2 = second_ids[np.argmax(-sign*(b['theta'][second_ids]-baseline))]
        p1, p2 = abs(b['theta'][i1]-baseline), abs(b['theta'][i2]-baseline)
        peak_time = max(bt[i1], bt[i2])
        rec = {}
        for band, rb, hold in [(.05, .3, 1), (.05, .3, 2), (.05, .3, 3),
                               (.1, .3, 2), (.03, .3, 2), (.05, .2, 2)]:
            name = f'angle{band:g}_rate{rb:g}_hold{hold}'
            rec[name] = recovery(bt[recovery_mask], b['theta'][recovery_mask], b['q'][recovery_mask], onset,
                                 peak_time, baseline, band, rb, hold)
        peak_raw = float(np.max(abs(angle[m]-baseline)))
        local_loss = int(np.sum(np.diff(d['tick'][m])-1))
        flags = d['dynamic_flags'].astype(int)
        sat = m & ((flags & 16) != 0)
        sat_ids = np.flatnonzero(sat)
        sat_segments = []
        if len(sat_ids):
            for seg in np.split(sat_ids, np.flatnonzero(np.diff(d['tick'][sat_ids]) != 1)+1):
                sat_segments.append([float(t[seg[0]]), float(t[seg[-1]]+.002)])
        fits = [ringdown_fit(bt[bm]-onset, b['theta'][bm], start) for start in [.8, 1.2, 1.6]]
        event = dict(number=i+1, operator_direction='left' if i%2 == 0 else 'right',
            initial_roll_sign=sign, time_s=onset, threshold_onset_span_s=onset_span,
            time_since_balance_s=onset-first_balance, baseline_roll_deg=baseline,
            baseline_roll_std_deg=float(np.std(angle[pre])),
            baseline_rpm=float(np.median(d['wheel_rpm'][pre])),
            post_6_to_8s_roll_median_deg=float(np.median(b['theta'][(bt>=onset+6)&(bt<onset+8)])),
            first_peak_deg=float(p1), first_peak_time_s=float(bt[i1]-onset),
            reverse_peak_deg=float(p2), reverse_peak_time_s=float(bt[i2]-onset),
            reverse_over_first=float(p2/p1), peak_relative_roll_deg=peak_raw,
            raw_rate_peak_deg_s=float(max(abs(d['rate_rad_s'][m]))*DEG),
            filtered_rate_peak_deg_s=float(max(abs(qf[m]))),
            command_peak_nm=float(max(abs(d['torque_cmd_nm'][m]))),
            iq_peak_A=float(max(abs(d['iq_ma'][m]))*.001),
            wheel_span_rpm=span(d['wheel_rpm'][m]),
            wheel_excursion_rpm=float(max(abs(d['wheel_rpm'][m]-np.median(d['wheel_rpm'][pre])))),
            speed_trip_headroom_rpm=float(2000-max(abs(d['wheel_rpm'][m]))),
            observed_torque_saturation_s=float(sat.sum()*.002), saturation_intervals_s=sat_segments,
            command_above_90pct_limit_s=float(np.count_nonzero(m & (abs(d['torque_cmd_nm']) >= 1.44))*.002),
            nominal_raw_peak_nm=float(max(abs((8*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s']) +
                                              2.5*d['rate_slow_rad_s'])[m]))),
            recovery=rec, missing_samples_8s=local_loss,
            max_sample_spacing_ms=float(max(np.diff(t[m]))*1000),
            ringdown_fits=fits,
            iae_6s_deg_s=float(np.sum(abs(b['theta'][(bt>=onset)&(bt<onset+6)]-baseline))*.02))
        events.append(event)
    # Compare descriptive free-decay frequencies with the frozen earlier pool.
    # Do not screen out models using these fitted modes: unknown release times,
    # multiple poles and the fitted linear trend affect the single-mode fit.
    model_path = ROOT/'docs/research/model_ensemble_20261102/model_members.npz'
    screen_path = BASE.parent/'2026-11-4_amplitude/analysis/validation_20261104/conditional_model_errors.npz'
    for path in [model_path, screen_path]:
        hashes[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
    spec = importlib.util.spec_from_file_location('manual_model_design',
        ROOT/'docs/research/next_controller_20261103/analyze_next.py')
    design = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(design)
    pool = np.load(model_path)['relaxed']
    screen = np.load(screen_path)['joint_max_error'] <= .1
    controller = dict(K=100.,R=8.,Rlow=10.5,shelf_hz=1.5,V=.0036414/100)
    modes = []
    for p in pool:
        roots = design.poles(p,controller)[0]
        oscillatory = [z for z in roots if .2 < z.imag/(2*np.pi) < 1.2]
        assert oscillatory
        z = max(oscillatory,key=lambda value:value.real)
        modes.append([z.imag/(2*np.pi),-z.real,-z.real/abs(z)])
    modes = np.array(modes)
    empirical = np.array([[f['frequency_hz'],f['decay_per_s'],f['equivalent_zeta']]
                          for e in events for f in e['ringdown_fits']])
    mode_comparison = dict(columns=['frequency_hz','decay_per_s','equivalent_zeta'],
        empirical_18_fits_min_median_max=np.quantile(empirical,[0,.5,1],axis=0).tolist(),
        frozen524_min_median_max=np.quantile(modes,[0,.5,1],axis=0).tolist(),
        p21_10pct_screen_count=int(screen.sum()),
        p21_screen_min_median_max=np.quantile(modes[screen],[0,.5,1],axis=0).tolist(),
        empirical_rmse_deg_span=span([f['rmse_deg'] for e in events for f in e['ringdown_fits']]),
        empirical_r_squared_span=span([f['r_squared'] for e in events for f in e['ringdown_fits']]),
        interpretation='Descriptive fit-window sensitivity, not confidence limits. Prior continuous-filter/Pade pole approximation. No model removed or physical inertia/COM inferred.')
    background = []
    for lo, hi in [(17., 28.), (140., 209.)]:
        m = valid & (t >= lo) & (t < hi)
        baseline = float(np.median(angle[m]))
        background.append(dict(start_s=lo, end_s=hi, samples=int(m.sum()),
            roll_median_deg=baseline, roll_std_deg=float(np.std(angle[m])),
            roll_abs_deviation_peak_deg=float(max(abs(angle[m]-baseline))),
            filtered_rate_rms_deg_s=float(np.sqrt(np.mean(qf[m]**2))),
            filtered_rate_peak_deg_s=float(max(abs(qf[m]))),
            raw_rate_peak_deg_s=float(max(abs(d['rate_rad_s'][m]))*DEG),
            command_peak_nm=float(max(abs(d['torque_cmd_nm'][m]))),
            wheel_span_rpm=span(d['wheel_rpm'][m]), high_band=high_band(d,m)))
    # Number the larger autonomous excursions after the six known pushes,
    # without classifying them as external events or assuming a root cause.
    late_ids = np.flatnonzero((bt >= 140) & (abs(b['q']) >= .3))
    late = []
    if len(late_ids):
        for group in np.split(late_ids, np.flatnonzero(np.diff(bt[late_ids]) > 2)+1):
            peak = group[np.argmax(abs(b['q'][group]))]
            late.append(dict(time_s=float(bt[peak]), q_peak_deg_s=float(b['q'][peak])))
    result = dict(source_sha256=hashes,
        operator_confirmation='Six brief pushes at the same upper-frame location, released immediately; no other supporting contact. Claimed directions L/R/L/R/L/R; force and release times unmeasured.',
        method=dict(event_time='First |LP8 rate| >= 0.6 deg/s in each declared event bracket; sensitivity 0.3/0.6/1.0 deg/s.',
            baseline='Median of raw roll on [onset-2, onset-0.5] seconds.',
            recovery='20 ms actual-time means; after first and reverse peaks, first band entry maintained for stated dwell. Entry search limited to onset+8 s; dwell checked through onset+11 s. This is observed return, not a contact-release settling time.',
            peaks='Raw roll excursion over onset-0.1 to onset+8; first/reverse lobes use 20 ms means.',
            ringdown='Single damped sine plus constant and linear drift, fitted 0.8/1.2/1.6 to 6 s after onset. Descriptive mode sensitivity; not physical parameter identification.',
            missing='No raw interpolation. Mean bins use received samples only; spectra use contiguous raw segments.'),
        quality=quality, end=end, dynamic_audit=dynamic, duration_s=float(t[-1]),
        first_valid_balance_s=first_balance, loss_fraction=quality['unavailable_transmitted']/end['samples'],
        work_max_us=end['work_max_cycles']/170, events=events, background=background,
        late_autonomous_excursions=late,
        mode_comparison=mode_comparison,
        initial_direction_pattern=[e['initial_roll_sign'] for e in events],
        all_balance_after_start=True, no_motor_injection=True,
        sources_unchanged=all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items()))
    assert result['sources_unchanged']
    (OUT/'manual_results_20261105.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')

    fig, axes = plt.subplots(4,1,figsize=(14,10),sharex=True,layout='constrained')
    for ax, key, scale, label in zip(axes,
        ['roll_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm'],
        [DEG,DEG,1,1],['Reported roll (deg)','LP8 rate (deg/s)','Flywheel speed (rpm)','Command (nominal Nm)']):
        ax.plot(t[valid],d[key][valid]*scale,lw=.6)
        for e in events: ax.axvline(e['time_s'],color='tab:orange',alpha=.35,lw=.8)
        ax.axvspan(140,209,color='tab:green',alpha=.06)
        ax.set_ylabel(label);ax.grid(alpha=.2)
    for e in events:
        axes[0].annotate(str(e['number']),(e['time_s'],.99),ha='center')
    axes[0].set_ylim(-.85,1.1)
    for value in [-1.6,1.6]: axes[-1].axhline(value,color='tab:red',ls='--',lw=.9)
    axes[0].set_title('DYN100 manual test: six pushes; green region has no operator contact')
    axes[-1].set_xlabel('Time from capture start (s)')
    fig.savefig(OUT/'manual_overview_20261105.png',dpi=150);plt.close(fig)

    fig, axes = plt.subplots(3,2,figsize=(14,10),sharex=True,sharey=True,layout='constrained')
    for ax,e in zip(axes.flat,events):
        onset=e['time_s'];bm=(bt>=onset-.6)&(bt<onset+7)
        ax.plot(bt[bm]-onset,b['theta'][bm]-e['baseline_roll_deg'],label='Roll from local baseline')
        ax.axhspan(-.05,.05,color='tab:green',alpha=.15,label='+/-0.05 deg band')
        for key in ['first_peak_time_s','reverse_peak_time_s']:
            x=e[key];ii=np.argmin(abs(bt-onset-x));ax.plot(x,b['theta'][ii]-e['baseline_roll_deg'],'o',color='tab:orange',ms=4)
        rec=e['recovery']['angle0.05_rate0.3_hold2']
        if rec is not None: ax.axvline(rec,color='tab:green',ls='--',label='First 2 s recovery band')
        ax.set_title(f"Push {e['number']} at {onset:.2f} s | peak {e['peak_relative_roll_deg']:.3f} deg | reverse/first {e['reverse_over_first']:.2f}")
        ax.grid(alpha=.2);ax.set_ylabel('Relative roll (deg)')
    axes[0,0].legend(fontsize=8,loc='upper right');axes[-1,0].set_xlabel('Time from rate threshold (s)');axes[-1,1].set_xlabel('Time from rate threshold (s)')
    fig.savefig(OUT/'manual_recovery_20261105.png',dpi=150);plt.close(fig)
    for e in events:
        print(json.dumps({k:e[k] for k in ['number','time_s','peak_relative_roll_deg','first_peak_deg','reverse_peak_deg','reverse_over_first','command_peak_nm','iq_peak_A','wheel_span_rpm','observed_torque_saturation_s','recovery','missing_samples_8s','max_sample_spacing_ms']},ensure_ascii=False))
        print('ringdown',[(round(f['frequency_hz'],3),round(f['decay_per_s'],3),round(f['r_squared'],3)) for f in e['ringdown_fits']])
    print('background',background)
    print('late autonomous excursions',late)


if __name__ == '__main__':
    main()
