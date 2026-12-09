"""Independent event extraction, numerical identities and source provenance.

The streaming event detector does not call hold_events.py. The state-space
check derives the sampled transfer from continuous transfer polynomials.
"""
from analyze import *
from audit import linalg
from transient_check import system, prediction
from confidence import fit_null, fn, invfn, vec, cplx
import csv
import re
from scipy import signal


def streaming_events(path):
    events = []
    previous = None
    hold = None
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.DictReader(line for line in stream if line.strip() and not line.startswith('#'))
        for row in rows:
            valid = (int(row['mode']) == 2 and int(row['faults']) == 0
                     and int(row['flags']) & 159 == 159
                     and int(row['run_id']) > 0 and int(row['ident_phase']) in (2, 3, 4))
            if not valid:
                previous = None
                hold = None
                continue
            r = {key: float(row[key]) for key in
                 ('tick', 'ident_tick', 'roll_rad', 'rate_rad_s', 'base_nm')}
            contiguous = previous is not None and r['tick'] == previous['tick'] + 1
            if not contiguous:
                hold = dict(bounded=False, start=r['ident_tick'], count=1, integral=0., angle=r['roll_rad'])
            elif r['roll_rad'] == previous['roll_rad']:
                hold['count'] += 1
                hold['integral'] += .001 * (previous['rate_rad_s'] + r['rate_rad_s'])
            else:
                if hold['bounded'] and hold['count'] >= 50:
                    events.append(dict(start_s=.002*hold['start'], release_s=.002*r['ident_tick'],
                        duration_s=.002*hold['count'],
                        jump_deg=(r['roll_rad']-hold['angle'])*180/np.pi,
                        integral_deg=(hold['integral']+.001*(previous['rate_rad_s']+r['rate_rad_s']))*180/np.pi,
                        base_torque_change_nm=r['base_nm']-previous['base_nm']))
                hold = dict(bounded=True, start=r['ident_tick'], count=1, integral=0., angle=r['roll_rad'])
            previous = r
    return events


def main():
    audits = json.loads((PARENT/'raw_audit.json').read_text())
    manifest = json.loads((HERE/'input_manifest.json').read_text())
    assert hashlib.sha256((PARENT/'harmonics.json').read_bytes()).hexdigest() == manifest['harmonics_sha256']
    checked = 0
    for a in audits:
        path = ROOT/a['source']
        for source, key in [(path, 'csv_sha256'), (path.with_suffix('.bin'), 'bin_sha256')]:
            assert hashlib.sha256(source.read_bytes()).hexdigest() == a[key], source
            checked += 1
    kin = json.loads((HERE/'kinematic_statistics.json').read_text())
    manual = kin['manual_tilt_reference']
    for suffix, key in [('.csv', 'csv_sha256'), ('.bin', 'bin_sha256')]:
        assert hashlib.sha256((ROOT/manual['source']).with_suffix(suffix).read_bytes()).hexdigest() == manual[key]
        checked += 1

    holds = json.loads((HERE/'hold_statistics.json').read_text())
    lookup = {Path(v['source']).parent.parent.name+'/'+Path(v['source']).stem: ROOT/v['source'] for v in audits}
    errors = []
    count = 0
    for record in holds['records']:
        found = streaming_events(lookup[record['record']])
        saved = [e for e in holds['events'] if e['record'] == record['record']]
        assert len(found) == len(saved), record['record']
        for a, b in zip(found, saved):
            errors.extend(abs(a[key]-b[key]) for key in a)
        count += len(found)
    assert max(errors) < 1e-10
    events = [e for e in holds['events'] if e['record'] in holds['primary']['records']]
    names = holds['primary']['records']
    X = np.zeros((len(events), len(names)+1))
    for i, e in enumerate(events):
        X[i, 0] = e['integral_deg']
        X[i, 1+names.index(e['record'])] = e['duration_s']
    y = np.array([e['jump_deg'] for e in events])
    beta = np.linalg.lstsq(X, y, rcond=None)[0]
    regression_error = abs(beta[0]-holds['primary']['bias_adjusted_slope'])
    assert regression_error < 1e-12
    actual_steps = [np.median([abs(e['base_torque_change_nm']) for e in events if e['record'] == n]) for n in names]
    assert holds['primary']['max_control_identity_error'] < 1e-7

    rr = read_records()
    points = get_points(rr)
    groups = json.loads((HERE/'controller_transport.json').read_text())['groups']
    transport_errors = []
    roundtrip_errors = []
    source_points = [p for p in points if p['record'] in groups['raw_A'] and p['f'] == .55]
    cold = feedback(rr[source_points[0]['record']], .55)
    cnew = feedback(rr[groups['LP8_multisine'][0]], .55)
    for p in source_points:
        h = p['H'][[1, 2, 3]]
        # H=P/(1-C*P), solve for P independently and close the new feedback.
        plant = h/(1+np.sum(cold*h))
        direct = plant/(1-np.sum(cnew*plant))
        transformed = transport(h, cold, cnew)
        transport_errors.append(float(np.max(abs(direct-transformed))))
        roundtrip_errors.append(float(np.max(abs(transport(transformed, cnew, cold)-h))))
    assert max(transport_errors+roundtrip_errors) < 1e-10

    transient = json.loads((HERE/'transient_statistics.json').read_text())
    sampled_errors = []
    recovery_errors = []
    rng = np.random.default_rng(73106)
    time = np.arange(-100, 101)*.002
    for which, par in transient['parameters'].items():
        if which == 'body':
            g, j, T = par
            num, den = [1., 0.], [-j*T, -j, g*T, g]
        else:
            j, T = par
            num, den = [1.], [j*T, j, 0.]
        Ac, Bc, Cc, Dc = signal.tf2ss(num, den)
        At, Bt, Ct, Dt, dt = signal.cont2discrete((Ac, Bc, Cc, Dc), .002)
        A, B, C = system(par, which)
        for f in np.geomspace(.1, 100., 40):
            z = np.exp(2j*np.pi*f*.002)
            direct = (Ct@np.linalg.solve(z*np.eye(len(At))-At, Bt)+Dt).item()
            implemented = C@np.linalg.solve(z*np.eye(len(A))-A, B)
            sampled_errors.append(float(abs(direct/implemented-1)))
        u = rng.normal(size=len(time))*.01
        state = rng.normal(size=len(A))*.01
        output = []
        for value in u:
            output.append(float(C@state))
            state = A@state+B*value
        for pre in [.1, .2]:
            predicted, _, _ = prediction(u, np.array(output), time, par, which, pre)
            recovery_errors.append(float(np.max(abs(predicted-np.array(output)))))
    assert max(sampled_errors) < 1e-8
    assert max(recovery_errors) < 1e-9

    # Check the observed likelihood optimizer with independently differentiated-free search.
    confidence = json.loads((HERE/'transport_confidence.json').read_text())
    likelihood_errors = []
    for case in confidence['cases']:
        f, target = case['frequency'], case['target']
        src = [p for p in points if p['record'] in groups['raw_A'] and p['f'] == f]
        tar = [p for p in points if p['record'] in groups[target] and p['f'] == f]
        za = np.array([p['H'][1] for p in src])
        if target == 'LP8_phase_blocks':
            zb = np.concatenate([p['period_H'].reshape(2, 2, 7).mean(1)[:, 1] for p in tar])
        else:
            zb = np.array([p['H'][1] for p in tar])
        delta = feedback(rr[tar[0]['record']], f)-feedback(rr[src[0]['record']], f)
        a, b = delta[0], complex(*case['non_gyro_term'])
        xa = np.column_stack([za.real, za.imag]); xb = np.column_stack([zb.real, zb.imag])
        ma, mb = xa.mean(0), xb.mean(0)
        Sa = (xa-ma).T@(xa-ma)/len(xa); Sb = (xb-mb).T@(xb-mb)/len(xb)
        def objective(x):
            da, db = x-ma, vec(fn(cplx(x), a, b))-mb
            Ca, Cb = Sa+np.outer(da, da), Sb+np.outer(db, db)
            return (len(xa)*(np.linalg.slogdet(Ca)[1]-np.linalg.slogdet(Sa)[1])
                    +len(xb)*(np.linalg.slogdet(Cb)[1]-np.linalg.slogdet(Sb)[1]))
        starts = [ma, vec(invfn(cplx(mb), a, b))]
        trials = [optimize.minimize(objective, x, method='Nelder-Mead',
                  options={'xatol': 1e-11, 'fatol': 1e-11, 'maxiter': 1500}) for x in starts]
        value = min(r.fun for r in trials)
        likelihood_errors.append(abs(value-case['likelihood_check']['profile_LR']))
    assert max(likelihood_errors) < 1e-7

    report = HERE/'report.md'
    links = re.findall(r'\]\(([^)]+)\)', report.read_text(encoding='utf-8')) if report.exists() else []
    missing = [v for v in links if not v.startswith('http') and v != 'verification.json' and not (HERE/v).exists()]
    assert not missing, missing
    for script in HERE.glob('*.py'):
        compile(script.read_text(encoding='utf-8'), str(script), 'exec')
    group_names = dict(raw_A=groups['raw_A'], LP8_multisine=groups['LP8_multisine'],
        phase_055=[n for n in groups['LP8_phase_blocks'] if n.endswith(('p17', 'p19'))],
        phase_070=[n for n in groups['LP8_phase_blocks'] if n.endswith(('p18', 'p20'))])
    kinematic_groups = {group: ci([r['diagnostics'][-1]['discrepancy_rms_deg']
        for r in kin['records'] if r['record'] in members]) for group, members in group_names.items()}
    result = dict(raw_file_hashes_verified=checked, harmonic_manifest_verified=True,
        independent_streaming_events_verified=count, primary_events=len(events),
        streaming_vs_vector_extraction_max_numeric_error=max(errors),
        explicit_design_vs_projected_hold_slope_error=regression_error,
        record_bias_coefficients_deg_s=dict(zip(names, beta[1:])),
        actual_base_step_record_median_t_interval=ci(actual_steps),
        feedback_transport_max_absolute_error=max(transport_errors),
        feedback_transport_roundtrip_max_absolute_error=max(roundtrip_errors),
        independent_transfer_discretization_max_relative_error=max(sampled_errors),
        synthetic_pre_event_state_recovery_max_absolute_error=max(recovery_errors),
        profile_likelihood_derivative_free_max_difference=max(likelihood_errors),
        one_second_kinematic_discrepancy_by_group_deg=kinematic_groups,
        report_links_checked=len(links), scripts_compile=True,
        caveat='Numerical and provenance checks do not validate independence, Gaussian assumptions, or causal interpretation.')
    save('verification.json', result)
    assert all(v.startswith('http') or (HERE/v).exists() for v in links)
    print(json.dumps(pack(result), indent=2), flush=True)


if __name__ == '__main__':
    main()
