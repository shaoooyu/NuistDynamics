"""State-matched sensitivity, frozen cross-day modal prediction and next candidate.

No independence or equal-force assumption for hand pushes. Window/matching/model
ranges are sensitivity envelopes, NOT confidence intervals. Raw files untouched.
Run after analyze_on.py. Uses the frozen Nov 8 fit without fitting new poles.
"""
from pathlib import Path
import hashlib
import importlib.util
import json
import sys
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
PREV = ROOT / 'experiments/2026-11-8_kw_scan/analysis'
sys.path.append(str(ROOT / 'build/research_deps'))


def read(p):
    return json.loads(p.read_text(encoding='utf8'))


def span(v):
    return np.quantile(v, [0, .5, 1]).tolist() if len(v) else None


def design(t, sigma, freq):
    d = np.exp(-sigma*t)
    return np.column_stack([d*np.cos(2*np.pi*freq*t),
                            d*np.sin(2*np.pi*freq*t), np.ones_like(t)])


def matched(a, b, rpm_limit):
    edges = {}
    for j, ea in enumerate(a):
        for k, eb in enumerate(b):
            dq = abs(eb['q_initial_deg_s']/ea['q_initial_deg_s']-1)
            dw = abs(eb['pre_rpm']-ea['pre_rpm'])
            if ea['direction'] == eb['direction'] and dq <= .1 and dw <= rpm_limit:
                edges[j, k] = dict(a=j+1, b=k+1, rpm_difference=eb['pre_rpm']-ea['pre_rpm'],
                    q_ratio=eb['q_initial_deg_s']/ea['q_initial_deg_s'],
                    reverse_ratio_ratio=eb['reverse_ratio']/ea['reverse_ratio'],
                    first_per_q_ratio=(eb['first_deg']/eb['q_initial_deg_s'])/(ea['first_deg']/ea['q_initial_deg_s']),
                    wheel_per_q_ratio=eb['wheel_per_initial_q']/ea['wheel_per_initial_q'])
    solutions = []

    def visit(j, used, pairs):
        if j == len(a):
            solutions.append(pairs)
            return
        visit(j+1, used, pairs)
        for k in range(len(b)):
            if k not in used and (j, k) in edges:
                visit(j+1, used | {k}, pairs+[(j, k)])
    visit(0, set(), [])
    size = max(map(len, solutions))
    best = [s for s in solutions if len(s) == size]
    keys = ['reverse_ratio_ratio', 'first_per_q_ratio', 'wheel_per_q_ratio']
    return dict(rpm_limit=rpm_limit, eligible_pairs=list(edges.values()), max_unique_pairs=size,
        matching_count=len(best), unique_matching_median_ranges={
            k: span([np.median([edges[p][k] for p in s]) for s in best]) if size else None for k in keys})


def main():
    rows = read(OUT/'results.json')
    old = read(PREV/'results.json')
    ring = read(OUT/'ringdown_results.json')
    oldring = read(PREV/'ringdown_results.json')
    frozen = read(PREV/'ringdown_validation.json')['records']
    comp = read(OUT/'comparison.json')
    for row in rows:
        for ext, digest in row['hashes'].items():
            assert hashlib.sha256((OUT.parent/row['file']).with_suffix(ext).read_bytes()).hexdigest() == digest
    manifest = read(OUT/'rename_manifest.json')
    for entry in manifest['files']:
        assert not (OUT.parent/entry['old_name']).exists()
        assert hashlib.sha256((OUT.parent/entry['new_name']).read_bytes()).hexdigest() == entry['sha256']
    # Only path labels changed in results.json. Rebind derived provenance after
    # checking every raw input against its original digest; no numerical edit.
    ring['source_hashes']['results.json'] = hashlib.sha256((OUT/'results.json').read_bytes()).hexdigest()
    (OUT/'ringdown_results.json').write_text(json.dumps(ring, indent=2, allow_nan=False), encoding='utf8')
    matches = [dict(a=i, b=j, checks=[matched(rows[i]['events'], rows[j]['events'], limit)
        for limit in [50, 100, 200, 2000]]) for i, j in [(0, 1), (0, 2), (1, 2)]]
    hf = []
    windows = [w for w in comp['hf_windows'] if w['qf_rms'] < .1]
    for i, j in [(0, 1), (0, 2), (1, 2)]:
        variants = []
        for width in [25, 50, 100]:
            for min_n in [2, 3]:
                bins = []
                for lo in np.arange(-600, 600, width):
                    samples = [[w for w in windows if w['group'] == g and lo <= w['rpm'] < lo+width] for g in [i, j]]
                    if min(map(len, samples)) < min_n:
                        continue
                    energy = [np.mean(np.array([w['rms'] for w in s])**2, axis=0) for s in samples]
                    bins.append(dict(lo=float(lo), hi=float(lo+width), counts=list(map(len, samples)),
                                     energy=np.array(energy).tolist()))
                if bins:
                    rms = np.sqrt(np.mean([b['energy'] for b in bins], axis=0))
                    variants.append(dict(width=width, min_windows=min_n, bins=bins,
                        equal_bin_rms=rms.tolist(), ratio=(rms[1]/rms[0]).tolist()))
        hf.append(dict(a=i, b=j, variants=variants,
            q_ratio_range=span([v['ratio'][0] for v in variants]),
            note='Equal weights per shared signed-rpm bin; successive windows are not independent.'))
    z = np.load(OUT/'audited_arrays.npz')
    predictions = []
    summary = []
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 3, figsize=(14, 8), layout='constrained')
    for i, row in enumerate(rows):
        t = z[f'{i}_t']; valid = z[f'{i}_valid']
        q = z[f'{i}_rate_filtered_rad_s']*180/np.pi
        sigma = frozen[i]['shared_sigma']; freq = frozen[i]['shared_frequency_hz']
        errors = []
        for ev in row['events']:
            tt = t-ev['anchor_s']; ids = np.flatnonzero(valid & (tt >= .5) & (tt < 2.5))
            ids = ids[:len(ids)//5*5].reshape(-1, 5)
            x = tt[ids].mean(axis=1)-.5
            y = q[ids].mean(axis=1)*ev['direction']
            X = design(x, sigma, freq); train = x < 1; test = x >= 1
            coef = np.linalg.lstsq(X[train], y[train], rcond=None)[0]
            pred = X@coef
            rmse = float(np.sqrt(np.mean((pred[test]-y[test])**2)))
            errors.append(dict(number=ev['number'], rmse_deg_s=rmse,
                rmse_over_initial_q=rmse/ev['q_initial_deg_s']))
            axes[0, i].plot(x[test]+.5, (pred[test]-y[test])/ev['q_initial_deg_s'], lw=.8, label=str(ev['number']))
        predictions.append(dict(name=row['name'], frozen_sigma=sigma, frozen_frequency=freq,
            error_fraction=span([e['rmse_over_initial_q'] for e in errors]), events=errors))
        ws = [w for w in windows if w['group'] == i]
        axes[1, i].scatter([w['rpm'] for w in ws], [w['rms'][0] for w in ws], s=12, alpha=.6)
        axes[0, i].set_title(row['name']); axes[0, i].legend(ncol=3, fontsize=8)
        axes[0, i].set_xlabel('Seconds after initial rate peak')
        axes[1, i].set_xlabel('Window mean wheel speed (rpm)')
        axes[1, i].set_ylim(0, .16); axes[1, i].set_xlim(-550, 400)
        for ax in axes[:, i]: ax.grid(alpha=.2)
        primary = ring['records'][i]['summary']['mode_primary']
        previous = oldring['records'][i]['summary']['mode_primary']
        summary.append(dict(name=row['name'],
            event_metric_day_ratio={k: row['event_medians'][k]/old[i]['event_medians'][k] for k in row['event_medians']},
            mode_day_ratio={k: primary[k][1]/previous[k][1] for k in ['frequency_hz', 'sigma', 'zeta']},
            peak_torque_nm=max(e['peak_torque_nm'] for e in row['events']),
            peak_abs_rpm=float(max(abs(z[f'{i}_wheel_rpm'][valid]))),
            saturated_event_samples_s=sum(e['saturation_received_s'] for e in row['events']),
            quiet_hf_windows=len(ws), near_zero_hf_window_fraction=sum(abs(w['rpm']) < 100 for w in ws)/len(ws)))
    axes[0, 0].set_ylabel('Frozen previous-day prediction error / initial rate')
    axes[1, 0].set_ylabel('20–30 Hz raw rate RMS (deg/s)')
    fig.savefig(OUT/'cross_day_and_speed.png', dpi=150); plt.close(fig)

    # A low-frequency design hypothesis. Old models predate the observer: use
    # the paired change in poles, not their absolute poles as a calibrated plant.
    spec = importlib.util.spec_from_file_location('kw_design', ROOT/'docs/research/next_controller_20261103/analyze_next.py')
    model = importlib.util.module_from_spec(spec); spec.loader.exec_module(model)
    pool = np.load(ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz')['members']
    base = dict(K=106., V=.0036414/106, R=8., Rlow=14., shelf_hz=2.5)
    candidates = []
    for rlow in [14.5, 15.0]:
        cfg = dict(base, Rlow=rlow); changes = []; stable = 0
        for p in pool:
            roots = [model.poles(p, c)[0] for c in [base, cfg]]
            stable += bool(max(roots[1].real) < 0)
            selected = [max([v for v in rr if .2 < v.imag/(2*np.pi) < 1.5], key=lambda x: x.real) for rr in roots]
            metrics = np.array([[-v.real, v.imag/(2*np.pi), -v.real/abs(v)] for v in selected])
            changes.append(metrics[1]-metrics[0])
        changes = np.array(changes)
        hf_s = 2j*np.pi*np.linspace(20, 30, 401)
        gain = abs((model.cf(cfg, hf_s)+.0036414)/(model.cf(base, hf_s)+.0036414))
        anchor = ring['records'][1]['summary']['mode_primary']
        anchored_sigma = changes[:, 0] + anchor['sigma'][1]
        anchored_freq = changes[:, 1] + anchor['frequency_hz'][1]
        anchored_zeta = anchored_sigma / np.hypot(anchored_sigma, 2*np.pi*anchored_freq)
        fixed_trace = []
        for day in [PREV, OUT]:
            trace = np.load(day/'audited_arrays.npz')
            mask = trace['1_valid']
            replay = trace['1_base_nm'] + (rlow-14)*trace['1_rate_slow_rad_s']
            fixed_trace.append(dict(experiment=day.parent.name,
                peak_unclipped_command_nm=float(np.max(abs(replay[mask])))))
        candidates.append(dict(config=cfg, model_count=len(pool), stable_count=stable,
            pole_deltas={k: span(changes[:, n]) for n, k in enumerate(['sigma', 'frequency_hz', 'zeta'])},
            direct_gyro_feedback_gain_ratio_20_30hz=span(gain),
            empirical_B_plus_model_delta=dict(sigma=span(anchored_sigma), frequency_hz=span(anchored_freq), zeta=span(anchored_zeta)),
            fixed_B_trace_command_replay=fixed_trace,
            replay_limit='Original signals held fixed, NOT a new closed-loop trajectory or torque-margin guarantee.'))
    result = dict(method=__doc__, matches=matches, hf_conditioned=hf,
        cross_day_prediction=predictions, summaries=summary, candidates=candidates,
        prediction_method='Nov 8 shared poles frozen; Nov 9 amplitude/phase/offset from .5–1.5 s; predict 1.5–2.5 s; no new pole fit.',
        candidate_limit='Paired old-model sensitivity only. Stability of these low-frequency models is not certified full-system robustness.',
        sources={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in
            [OUT/'results.json', OUT/'comparison.json', PREV/'ringdown_validation.json']})
    (OUT/'followup_results.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf8')
    print(json.dumps(dict(summary=summary, prediction=predictions, candidates=candidates,
        matches=[dict(a=m['a'], b=m['b'], checks=[{k:v for k,v in c.items() if k!='eligible_pairs'} for c in m['checks']]) for m in matches],
        hf=[dict(a=h['a'], b=h['b'], q_ratio_range=h['q_ratio_range']) for h in hf]), indent=2))


if __name__ == '__main__':
    main()
