"""Numerical checks for tuning calculations; no additional physical assumptions."""
from calculate import *
import re


def main():
    provenance = json.loads((HERE/'provenance.json').read_text())
    for item in provenance['raw']:
        assert hashlib.sha256((ROOT/item['path']).read_bytes()).hexdigest() == item['sha256']
    for item in provenance['computed_inputs']:
        assert hashlib.sha256((PARENT/item['path']).read_bytes()).hexdigest() == item['sha256']
    theory = json.loads((HERE/'theory.json').read_text())
    par = np.array(theory['parameters'])
    records = read_records()
    fm = records['2026-11-2_rate_filter/A_lp8_p11']['rate_filter']
    errors = []
    ideal_errors = []
    for c in candidates():
        closed, A, B, C = sampled_system(par, c, fm)
        # Frequency response of augmented closed loop vs closing an independently
        # evaluated open measured plant at the exact digital feedback C(z).
        inp = np.r_[B, np.zeros(3)]
        out = np.column_stack([C, np.zeros((3, 3))])
        for f in np.geomspace(.05, 100, 80):
            z = np.exp(2j*np.pi*f*DT)
            P = C@np.linalg.solve(z*np.eye(len(A))-A, B)
            direct = P/(1-controller(c, fm, f)@P)
            augmented = out@np.linalg.solve(z*np.eye(len(closed))-closed, inp)
            errors.append(float(np.max(abs(direct-augmented))/max(np.max(abs(direct)), 1e-12)))
        g, j, tq, jw, tw = par
        M = np.array([[0., 1., 0.], [(g-c['K'])/j, -c['R']/j, -c['W']/j],
                      [c['K']/jw, c['R']/jw, c['W']/jw]])
        expected = np.array([1., c['R']/j-c['W']/jw, (c['K']-g)/j, g*c['W']/(j*jw)])
        ideal_errors.append(float(np.max(abs(np.poly(M)-expected))))
    assert max(errors) < 1e-8
    assert max(ideal_errors) < 1e-10

    # Confidence mapping checked on actual input ellipses with an independent
    # dense boundary calculation, including an interior target case.
    cases = [(0.2+0.3j, np.array([[.3, 0.], [.2, .1]])),
             (1+0j, np.array([[.2, 0.], [.03, .1]]))]
    predictions = json.loads((HERE/'predictions.json').read_text())
    pp = [p for p in get_points(records) if '2026-11-2_rate_filter/' in p['record'] and p['f'] == .55]
    cs = candidates(); dc = controller(cs[2], fm, .55)-controller(cs[0], fm, .55)
    h = np.array([transport(p['H'][[1, 2, 3]], feedback(records[p['record']], .55),
        controller(cs[0], fm, .55)) for p in pp])
    v = h@dc; x = np.column_stack([v.real, v.imag]); n = len(v)
    cov = np.cov(x, rowvar=False)/n
    L = np.linalg.cholesky(cov*(2*(n-1)/(n-2)*stats.f.ppf(.95, 2, n-2)))
    cases.append((v.mean(), L))
    ellipse_errors = []
    a = np.arange(1000000)*2*np.pi/1000000
    unit = np.array([np.cos(a), np.sin(a)])
    for mean, L in cases:
        lo, hi = distance_extrema(mean, L)
        xy = L@unit
        dist = abs(mean+xy[0]+1j*xy[1]-1)
        delta = np.array([(1-mean).real, (1-mean).imag])
        inside = np.linalg.norm(np.linalg.solve(L, delta)) <= 1
        dense_lo = 0. if inside else float(dist.min())
        ellipse_errors.extend([abs(lo-dense_lo), abs(hi-float(dist.max()))])
    assert max(ellipse_errors) < 1e-9
    self_predictions = [r for r in predictions['results'] if r['candidate'] == 'A']
    assert all(r['predicted_gain_ratio'] == 1. and r['confidence']['ratio95'] == [1., 1.] for r in self_predictions)
    assert len(theory['joint_bootstrap_parameters']) == 800
    # Same-K candidate gains preserve the angle-step component exactly.
    baseK = cs[0]['K']
    assert all(abs(c['K']-baseK) < 1e-12 for c in cs if c['name'] in ['V45', 'V40', 'V35', 'R85_V40', 'R85_V35'])
    links = re.findall(r'\]\(([^)]+)\)', (HERE/'report.md').read_text(encoding='utf-8'))
    assert all((HERE/p).exists() for p in links if p != 'verification.json')
    for script in HERE.glob('*.py'):
        compile(script.read_text(encoding='utf-8'), str(script), 'exec')
    result = dict(raw_hashes_verified=len(provenance['raw']), computed_input_hashes_verified=len(provenance['computed_inputs']),
        augmented_state_vs_frequency_closure_max_relative_error=max(errors),
        ideal_characteristic_polynomial_max_coefficient_error=max(ideal_errors),
        ellipse_distance_vs_million_boundary_points_max_error=max(ellipse_errors),
        baseline_identity_cases=len(self_predictions), joint_bootstrap_draws=800,
        constant_K_candidates_verified=True, report_links_verified=len(links), scripts_compile=True,
        caveat='These checks validate calculations; the measured high-frequency/hold behavior remains outside the local linear pole model.')
    save('verification.json', result)
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
