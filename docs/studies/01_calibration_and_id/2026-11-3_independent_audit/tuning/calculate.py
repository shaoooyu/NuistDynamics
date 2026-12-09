"""Next-gain guidance from audited measurements and explicitly conditional models.

No historical parameter ensembles or assumed uncertainty bounds are imported.
Candidate gains are design choices derived from recorded gains and their steps.
"""
from pathlib import Path
import sys
HERE = Path(__file__).resolve().parent
PARENT = HERE.parent
sys.path.insert(0, str(PARENT/'followup'))
from analyze import np, stats, optimize, plt, ROOT, pack, get_points, read_records, feedback, transport
from audit import fit_model, linalg
import json
import hashlib

RNG = np.random.default_rng(2026110309)
DT = .002


def save(name, value):
    (HERE/name).write_text(json.dumps(pack(value), indent=2, ensure_ascii=False,
                                    allow_nan=False), encoding='utf-8')


def candidates():
    return [dict(name=n, rate_p=r, roll_p=p, speed_p=v, K=r*p, R=r, W=r*p*v)
        for n, r, p, v in [
            ('A', 9., 11.56, .000050),
            ('V45', 9., 11.56, .000045),
            ('V40', 9., 11.56, .000040),
            ('V35', 9., 11.56, .000035),
            ('R85_V40', 8.5, 12.24, .000040),
            ('R85_V35', 8.5, 12.24, .000035),
            ('K100', 9., 11.111, .000050),
            ('K110', 9., 12.222, .000050),
            ('R95', 9.5, 10.952, .000050),
            ('R10', 10., 10.404, .000050)]]


def controller(c, fm, f):
    s = 2j*np.pi*f
    z = np.exp(-DT*s)
    F = float(fm['b'])*(1+z)/(1-float(fm['a'])*z)
    return np.array([c['R']*F+c['W']*(1-z), c['K'], c['W']*z])


def distance_extrema(mean, L, target=1+0j):
    """Distances from a complex target to a filled ellipse mean+L*unit_disk."""
    def boundary(t):
        point = L@np.array([np.cos(t), np.sin(t)])
        return abs(mean+point[0]+1j*point[1]-target)
    grid = np.arange(4096)*2*np.pi/4096
    values = np.array([boundary(a) for a in grid])
    step = 2*np.pi/4096
    extrema = []
    for sign in [1., -1.]:
        v = sign*values
        indices = np.flatnonzero((v <= np.roll(v, 1)) & (v <= np.roll(v, -1)))
        solutions = [optimize.minimize_scalar(lambda t: sign*boundary(t),
            bounds=(grid[i]-step, grid[i]+step), method='bounded',
            options={'xatol': 1e-12}).fun*sign for i in indices]
        extrema.append(min(solutions) if sign == 1. else max(solutions))
    delta = np.array([(target-mean).real, (target-mean).imag])
    inside = float(np.sum(np.linalg.solve(L, delta)**2)) <= 1.
    return (0. if inside else extrema[0]), extrema[1]


def ratio_region(v):
    """95% region for |1/(1-E[v])|; no closure/model uncertainty included."""
    v = np.asarray(v)
    n, mean = len(v), complex(v.mean())
    x = np.column_stack([v.real, v.imag])
    if np.max(abs(v-mean)) < 1e-14:
        ratio = float(1/abs(1-mean))
        return dict(n=n, method='zero sample variation', ratio95=[ratio, ratio], upper_unbounded=False)
    cov = np.cov(x, rowvar=False)/n
    if n >= 3 and np.linalg.det(cov) > 0:
        cut = 2*(n-1)/(n-2)*stats.f.ppf(.95, 2, n-2)
        L = np.linalg.cholesky(cov*cut)
        minimum, maximum = distance_extrema(mean, L)
        method = 'Gaussian Hotelling 95% ellipse, projected without linearization'
    else:
        # Two 97.5% marginal t intervals; >=95% joint coverage by Bonferroni.
        delta = stats.t.ppf(.9875, n-1)*np.sqrt(np.diag(cov))
        lower, upper = x.mean(0)-delta, x.mean(0)+delta
        target = np.array([1., 0.])
        nearest = np.maximum(np.maximum(lower-target, target-upper), 0.)
        minimum = float(np.linalg.norm(nearest))
        maximum = max(np.linalg.norm(np.array([a, b])-target)
                      for a in [lower[0], upper[0]] for b in [lower[1], upper[1]])
        method = 'Gaussian Bonferroni marginal t rectangle, >=95% joint coverage'
    return dict(n=n, method=method, ratio95=[float(1/maximum), float(1/minimum) if minimum else None],
        upper_unbounded=not bool(minimum))


def ideal_poles(par, c):
    g, j, tq, jw, tw = par
    alpha = c['W']/jw
    return np.roots([j, c['R']-j*alpha, c['K']-g, g*alpha])


def sampled_system(par, c, fm):
    """Conditional continuous channel model + exact ZOH and digital feedback.

    States: physical theta, q, filtered theta, absolute wheel speed, filtered
    absolute speed; then previous q, LP8 output, previous absolute speed.
    The theta channel is explicitly assumed to be q/s (no observed holds).
    """
    g, j, tq, jw, tw = par
    Ac = np.zeros((5, 5)); Bc = np.zeros(5)
    Ac[0, 1] = 1.; Ac[1, 0] = g/j; Bc[1] = -1/j
    Ac[2, 0] = 1/tq; Ac[2, 2] = -1/tq
    Bc[3] = 1/jw; Ac[4, 3] = 1/tw; Ac[4, 4] = -1/tw
    block = np.zeros((6, 6)); block[:5, :5] = Ac; block[:5, 5] = Bc
    E = linalg.expm(block*DT); A, B = E[:5, :5], E[:5, 5]
    theta = np.array([0, 0, 1, 0, 0]); q = np.array([1, 0, -1, 0, 0])/tq
    omega = np.array([0, 0, 0, 0, 1])
    a, b = float(fm['a']), float(fm['b'])
    cu = np.r_[c['K']*theta+(c['R']*b+c['W'])*q,
               c['R']*b-c['W'], c['R']*a, c['W']]
    closed = np.zeros((8, 8)); closed[:5, :5] = A
    closed[:5] += B[:, None]*cu
    closed[5, :5] = q
    closed[6, :5] = b*q; closed[6, 5] = b; closed[6, 6] = a
    closed[7, :5] = omega
    return closed, A, B, np.vstack([q, theta, omega])


def mode_metrics(par, c, fm):
    z = np.linalg.eigvals(sampled_system(par, c, fm)[0])
    roots = np.log(z.astype(complex)+1e-300)/DT
    pair = [p for p in roots if .1 < p.imag/(2*np.pi) < 3.]
    assert pair, (par, c, roots)
    mode = max(pair, key=lambda p: p.real)
    real = [p for p in roots if abs(p.imag) < 1e-7]
    slow = max(real, key=lambda p: p.real)
    return dict(spectral_radius=float(abs(z).max()),
        swing_decay=float(-mode.real), swing_frequency=float(mode.imag/(2*np.pi)),
        slow_real_decay=float(-slow.real), slow_real_time_constant=float(-1/slow.real))


def main():
    records = read_records(); points = get_points(records)
    audit = json.loads((PARENT/'raw_audit.json').read_text())
    sources = []
    for row in audit:
        path = ROOT/row['source']
        for p, key in [(path, 'csv_sha256'), (path.with_suffix('.bin'), 'bin_sha256')]:
            digest = hashlib.sha256(p.read_bytes()).hexdigest()
            assert digest == row[key], p
            sources.append(dict(path=str(p.relative_to(ROOT)), sha256=digest))
    models = json.loads((PARENT/'model_checks.json').read_text())
    par = np.r_[models['channel_models']['body_lag']['parameters'],
                models['channel_models']['wheel_lag']['parameters']]
    cs = candidates(); base = cs[0]
    ref = records['2026-11-2_rate_filter/A_lp8_p11']; fm = ref['rate_filter']
    predictions = []
    for group in ['multisine_runs', 'phase_blocks', 'phase_runs']:
        selected = [p for p in points if ('2026-11-2_rate_filter/' in p['record']
                    if group == 'multisine_runs' else 'phase_blocks/' in p['record'])]
        for f in sorted({p['f'] for p in selected}):
            pp = [p for p in selected if p['f'] == f]
            h = []
            for p in pp:
                values = (p['period_H'].reshape(2, 2, 7).mean(1)[:, [1, 2, 3]]
                          if group == 'phase_blocks' else p['H'][[1, 2, 3]][None, :])
                h.extend(transport(values, feedback(records[p['record']], f), controller(base, fm, f)))
            h = np.array(h)
            for c in cs:
                dc = controller(c, fm, f)-controller(base, fm, f)
                v = h@dc; mean = v.mean(); D = 1-mean
                weighted = np.sum(abs(dc*h.mean(0)))
                ratio = float(1/abs(D))
                predictions.append(dict(group=group, frequency=float(f), candidate=c['name'],
                    source_records=[p['record'] for p in pp],
                    predicted_gain_ratio=ratio, phase_change_deg=float(-np.angle(D, deg=True)),
                    per_unit_gain_ratios=1/abs(1-v), confidence=ratio_region(v),
                    relative_channel_error_radius_for_attenuation=(float((abs(D)-1)/weighted)
                        if weighted > 0 and abs(D) > 1 else None)))
    save('predictions.json', dict(candidates=cs, results=predictions,
        method='Hnew/Hold=1/(1-DeltaC*H); measured output channels q, theta, Omega. Correct encoder tick delay included.',
        caveats=['Intervals are pointwise conditional mean-response intervals, not selection-adjusted performance guarantees.',
            'Gaussian independent units assumed. Four phase blocks come from two runs; phase_runs supplies a conservative two-run sensitivity check.',
            'Object and measurement behavior, operating state and disturbance injection moments must remain unchanged. The observed hold states can violate this assumption.',
            'Ratios concern the same independent injection at one measured frequency, not uncontrolled broadband RMS or a stability margin.']))
    print('DATA PREDICTIONS COMPLETE', flush=True)

    # Historical speed-feedback intervention, independently recomputed from audited coefficients.
    history = []
    for target in ['profile_009_B1', 'profile_009_B1-2']:
        for f in [.2, .3, .45, .55, .7, .9, 1.2, 1.6, 2.2, 3.]:
            new = next(p for p in points if p['record'] == '2026-11-1_multisine/'+target and p['f'] == f)
            for source in ['profile_009', 'profile_009_A2']:
                old = next(p for p in points if p['record'] == '2026-11-1_multisine/'+source and p['f'] == f)
                pred = transport(old['H'][[1, 2, 3]], feedback(records[old['record']], f), feedback(records[new['record']], f))[0]
                history.append(dict(source=source, target=target, f=f,
                    predicted_gain_ratio=float(abs(pred/old['H'][1])),
                    observed_gain_ratio=float(abs(new['H'][1]/old['H'][1])),
                    observed_over_predicted=float(abs(new['H'][1]/pred)),
                    relative_complex_prediction_error=float(abs(new['H'][1]/pred-1))))
    motion = []
    for name in ['profile_009', 'profile_009_A2', 'profile_009_B1', 'profile_009_B1-2']:
        record = records['2026-11-1_multisine/'+name]
        coef = np.array([w['q_low_spectrum'] for w in record['windows'] if w['label'] != 'background'])
        freq = np.arange(1, 101)/20
        rms = np.sqrt(np.mean(np.sum(abs(coef[:, (freq >= .2) & (freq <= 3)])**2, axis=1)/2))*180/np.pi
        motion.append(dict(record=name, low_q_rms_deg_s=float(rms),
            uart_error_record=name == 'profile_009_B1'))
    save('historical_validation.json', dict(response=history, motion=motion,
        caveat='No LP8 in these multisine interventions. B1 has four UART errors and is retained as a flagged observation, not pooled as clean validation. Few unrandomized runs cannot estimate a between-run causal confidence interval.'))

    # Joint whole-record bootstrap, preserving body/wheel estimation dependence.
    train = [p for p in points if p['record'] in models['training_records'] and p['f'] <= 2.2]
    names = models['training_records']; boot = []
    for i in range(800):
        chosen = RNG.choice(names, len(names), replace=True)
        pp = [p for n in chosen for p in train if p['record'] == n]
        body = fit_model(pp, 'body', 'lag', par[:3])
        wheel = fit_model(pp, 'wheel', 'lag', par[3:])
        assert body['success'] and wheel['success']
        boot.append(np.r_[body['parameters'], wheel['parameters']])
        if (i+1) % 200 == 0: print('JOINT BOOTSTRAP', i+1, flush=True)
    boot = np.array(boot)
    base_metrics = [mode_metrics(p, base, fm) for p in boot]
    theoretical = []
    for c in cs:
        metrics = mode_metrics(par, c, fm)
        bm = [mode_metrics(p, c, fm) for p in boot]
        result = dict(candidate=c['name'], ideal_no_lag_roots=ideal_poles(par, c),
            sampled_local_linear_model=metrics, conditional_bootstrap95={key: np.quantile([v[key] for v in bm], [.025, .975])
                for key in ['swing_decay', 'swing_frequency', 'slow_real_time_constant']},
            paired_bootstrap95_swing_decay_ratio=np.quantile([a['swing_decay']/b['swing_decay'] for a, b in zip(bm, base_metrics)], [.025, .975]),
            paired_bootstrap95_slow_time_ratio=np.quantile([a['slow_real_time_constant']/b['slow_real_time_constant'] for a, b in zip(bm, base_metrics)], [.025, .975]),
            same_angle_offset_equilibrium_wheel_ratio=base['speed_p']/c['speed_p'],
            same_angle_release_command_ratio=c['K']/base['K'],
            direct_gyro_coefficient_ratio_at_22Hz=float(abs(controller(c, fm, 22.)[0]/controller(base, fm, 22.)[0])))
        theoretical.append(result)
    # Match V40 at .55 Hz while reducing R by half the previously tested R step.
    compensation = []
    for group, needle in [('multisine_runs', 'rate_filter/'), ('phase_runs', 'phase_blocks/')]:
        selected = [p for p in points if needle in p['record'] and p['f'] == .55]
        h = np.array([p['H'][[1, 2, 3]] for p in selected]).mean(0)
        cb = controller(base, fm, .55)
        v40 = next(c for c in cs if c['name'] == 'V40')
        target_D = abs(1-(controller(v40, fm, .55)-cb)@h)
        def mismatch(sp):
            c = dict(R=8.5, K=base['K'], W=base['K']*sp)
            return abs(1-(controller(c, fm, .55)-cb)@h)-target_D
        root = optimize.brentq(mismatch, .000020, .000050, xtol=1e-15)
        compensation.append(dict(group=group, equivalent_speed_p_at_R85=float(root)))
    save('theory.json', dict(parameters=par, joint_bootstrap_parameters=boot, candidates=theoretical,
        R85_compensation=compensation,
        assumptions=['The ideal polynomial ignores all lags and holds; it is used only to explain coupled gain directions.',
            'The sampled model includes identified channel lags, the exact implemented LP8, 2 ms ZOH and previous encoder timing, but assumes theta=q/s.',
            'Parameter intervals use 800 joint whole-record resamples of six LP8 training runs. They omit between-regime model bias and unobserved high-frequency modes.',
            'All poles and time constants are conditional model quantities, not observed closed-loop decay measurements or full-system stability certificates.',
            'Equilibrium wheel ratio assumes unchanged angle/reference offset, zero rate and net command. It is not a forecast of the maximum wheel rpm.']))

    # Preserve provenance of raw and computed inputs separately from old narratives.
    files = ['harmonics.json', 'raw_audit.json', 'model_checks.json', 'followup/hold_statistics.json']
    save('provenance.json', dict(raw=sources, computed_inputs=[dict(path=f,
        sha256=hashlib.sha256((PARENT/f).read_bytes()).hexdigest()) for f in files],
        historical_parameter_ensemble_used=False, random_seed=2026110309))
    selected = ['V45', 'V40', 'V35', 'R85_V40', 'R85_V35', 'K100', 'R95']
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), layout='constrained')
    for offset, group, label in [(-.12, 'multisine_runs', 'Six LP8 multisine runs'),
                                 (.12, 'phase_blocks', 'Four blocks in two LP8 phase runs')]:
        for i, name in enumerate(selected):
            row = next(r for r in predictions if r['group'] == group and r['frequency'] == .55 and r['candidate'] == name)
            val = row['predicted_gain_ratio']; lo, hi = row['confidence']['ratio95']
            axes[0].errorbar(i+offset, val, yerr=[[val-lo], [hi-val]], fmt='o', capsize=3,
                            color='tab:blue' if offset < 0 else 'tab:orange', label=label if i == 0 else None)
    axes[0].axhline(1, color='gray', ls='--'); axes[0].set_xticks(range(len(selected)), selected, rotation=30)
    axes[0].set(ylabel='Predicted injected-response gain / A', title='0.55 Hz; conditional pointwise 95% regions')
    axes[0].legend(fontsize=8); axes[0].grid(alpha=.2)
    for name in selected:
        r = next(r for r in theoretical if r['candidate'] == name)
        axes[1].plot(r['same_angle_offset_equilibrium_wheel_ratio'], r['direct_gyro_coefficient_ratio_at_22Hz'], 'o')
        axes[1].annotate(name, (r['same_angle_offset_equilibrium_wheel_ratio'], r['direct_gyro_coefficient_ratio_at_22Hz']),
                         xytext=(4, 5 if name not in ['V45','K100'] else -12), textcoords='offset points', fontsize=8)
    axes[1].set(xlabel='Equilibrium wheel speed / A, same angle offset',
                ylabel='Direct gyro feedback coefficient / A at 22 Hz', title='Controller tradeoffs, not motion predictions')
    axes[1].grid(alpha=.2); fig.savefig(HERE/'tradeoffs.png', dpi=180); plt.close(fig)
    print('SELECTED', json.dumps(pack([r for r in predictions if r['candidate'] in ['V40', 'R85_V35']
        and r['frequency'] in [.55, .7]])), flush=True)
    print('THEORY', json.dumps(pack([{k: v for k, v in r.items() if k != 'ideal_no_lag_roots'}
        for r in theoretical if r['candidate'] in ['A', 'V40', 'R85_V35']])), flush=True)


if __name__ == '__main__':
    main()
