"""Audit schema-8 LQR recordings; standard library only, never connects hardware."""
import argparse
import csv
import json
import math
from pathlib import Path
from config_contract import ConfigMetadata


def audit(path):
    config = ConfigMetadata()
    metadata = None
    with Path(path).open(encoding='utf-8-sig') as source:
        rows = []
        for line in source:
            if line.startswith('#'):
                config.feed(line.strip())
                if line.startswith('# lqr '):
                    metadata = dict(t.split('=', 1) for t in line.split() if '=' in t)
            elif line.strip():
                rows.append(line)
    if not config.complete() or not config.header or not metadata:
        raise ValueError('Incomplete LQR/config metadata')
    if metadata.get('algorithm') not in ('incremental_172_v1','incremental_feedback_v2'):
        raise ValueError('Unsupported LQR algorithm')
    mode = config.values.get('lqr.mode')
    if mode not in (1, 2) or int(metadata['mode']) != mode:
        raise ValueError('LQR mode mismatch')
    gains = {k: float(metadata[k]) for k in ('memory', 'angle', 'rate', 'wheel')}
    expected = dict(memory=.9624025050933873, angle=4.814332377644679,
                    rate=1.1485699847787554, wheel=.00014253052374603898)
    profile=config.values.get('lqr.feedback_profile',0)
    if profile not in (0,1,2,3):raise ValueError('Unsupported LQR feedback profile')
    if profile==1:
        expected['angle']=5.295765615409147
        expected['rate']=1.3208554824955686
    if profile in (2,3):
        if metadata.get('algorithm')!='incremental_feedback_v2':
            raise ValueError('Redesigned feedback requires versioned metadata')
    if profile==2:
        expected=dict(memory=.9628702410149612,angle=5.224317089550924,
                      rate=1.5048087124904521,wheel=.00030365417299043436)
    if profile==3:
        expected=dict(memory=.9654175046545351,angle=4.8363523031844124,
                      rate=1.4795050718450469,wheel=.0003342611605364439)
    scale=config.values.get('lqr.wheel_scale',1.)
    if not 1<=scale<=2: raise ValueError('LQR wheel scale outside supported range')
    expected['wheel']*=scale
    response=config.values.get('lqr.response_scale',1.)
    if not 1<=response<=1.5: raise ValueError('LQR response scale outside supported range')
    expected['memory']=1-response*(1-expected['memory'])
    for k in ('angle','rate','wheel'):expected[k]*=response
    if any(not math.isclose(gains[k], expected[k], rel_tol=2e-7) for k in gains):
        raise ValueError('Selected feedback coefficients mismatch')
    if config.values['observer.mode'] != 2 or config.values['filter.rate.mode'] != 2:
        raise ValueError('Candidate requires observer ON and rate filter ON')
    if not 4 <= config.values['filter.rate.cutoff_hz'] <= 12:
        raise ValueError('Candidate rate filter must be in 4..12 Hz')
    fast_on=config.values.get('fast.mode',0)==2
    inferred_fast_peak=0.
    limit = config.values['limit.torque_nm']
    trim = config.values['reference.trim_deg'] * math.pi / 180
    ref_limit = config.values['limit.roll_ref_rad']
    errors = {k: 0. for k in ('raw', 'limited', 'memory', 'reference', 'wheel', 'selection', 'final', 'rate_filter')}
    ft=math.tan(math.pi*config.values['filter.rate.cutoff_hz']*.002)
    fb,fa=ft/(1+ft),(1-ft)/(1+ft)
    filter_pairs=0
    n = clips = longest_clip = streak = memory_pairs = wheel_pairs = 0
    legacy_pairs = 0
    peak_raw = peak_delta = square_delta = 0.
    previous = None
    previous_sample = None
    for row in csv.DictReader(rows):
        r = {k: float(v) for k, v in row.items()}
        motor_before_tick = previous_sample
        previous_sample = r
        if not int(r['flags']) & 128:
            previous = None
            continue
        if not all(math.isfinite(v) for v in r.values()):
            raise ValueError('Nonfinite balance sample')
        flags = int(r['lqr_flags'])
        if not flags & 1 or bool(flags & 4) != (mode == 2) or bool(flags & 2) != (mode == 1):
            raise ValueError('Sample LQR mode/validity mismatch')
        if flags & ~127 or (mode == 1 and flags & 64):
            raise ValueError('Invalid LQR diagnostic flags')
        ref = max(-ref_limit, min(ref_limit, trim + r['slow_applied_rad']))
        raw = (gains['memory'] * r['lqr_previous_nm'] + gains['angle'] * (r['observer_estimate_rad'] - r['lqr_reference_rad'])
               + gains['rate'] * r['rate_filtered_rad_s'] + gains['wheel'] * r['lqr_wheel_rad_s'])
        clipped = max(-limit, min(limit, r['lqr_raw_nm']))
        selected = r['lqr_legacy_nm'] if mode == 1 else r['lqr_limited_nm']
        estimates = {'raw': (raw, r['lqr_raw_nm']), 'limited': (clipped, r['lqr_limited_nm']),
                     'reference': (ref, r['lqr_reference_rad']),
                     'selection': (selected, r['base_nm']),
                     'final': (max(-limit, min(limit, r['base_nm'] + r['applied_nm'])), r['torque_cmd_nm'])}
        if fast_on:
            # Schema 8 contains total raw torque, not full-rate observer state.
            # Check the bounded added increment; do not claim independent
            # reconstruction of the fast observer across missing samples.
            inferred=(r['lqr_raw_nm']-raw)/(1-gains['memory'])
            inferred_fast_peak=max(inferred_fast_peak,abs(inferred))
            estimates['raw']=(max(0.,abs(inferred)-.6)*(1-gains['memory']),0.)
        # TIM7: balance reads cache -> driver_motor_tick publishes queued CAN
        # feedback -> recorder snapshots wheel_rpm. The control input is thus
        # the PREVIOUS recorded wheel sample plus this tick's body rate.
        # Do not fabricate a comparison across a missing tick or at first row.
        if motor_before_tick is not None and r['tick'] == motor_before_tick['tick'] + 1:
            wheel = motor_before_tick['wheel_rpm'] * (2 * math.pi / 60) + r['rate_rad_s']
            estimates['wheel'] = (wheel, r['lqr_wheel_rad_s'])
            wheel_pairs += 1
        if previous is not None and r['tick'] == previous['tick'] + 1 and not flags & 32:
            estimates['memory'] = (previous['lqr_limited_nm'], r['lqr_previous_nm'])
            memory_pairs += 1
            estimates['rate_filter']=(fb*(r['rate_rad_s']+previous['rate_rad_s'])+
                                      fa*previous['rate_filtered_rad_s'],r['rate_filtered_rad_s'])
            filter_pairs+=1
        else:
            streak = 0
        if flags & 32 and abs(r['lqr_previous_nm']) > 1e-9:
            raise ValueError('Nonzero reset memory')
        for name, (a, b) in estimates.items():
            errors[name] = max(errors[name], abs(a - b))
        n += 1
        is_clip = bool(flags & 8)
        clips += is_clip
        streak = streak + 1 if is_clip else 0
        longest_clip = max(longest_clip, streak)
        peak_raw = max(peak_raw, abs(r['lqr_raw_nm']))
        if not flags & 64:
            legacy_pairs += 1
            delta = r['lqr_limited_nm'] - r['lqr_legacy_nm']
            peak_delta = max(peak_delta, abs(delta))
            square_delta += delta * delta
        previous = r
    if not n:
        raise ValueError('No valid balance samples')
    # rad/s wheel conversion includes the rounded firmware RAD_S_PER_RPM.
    tolerances = {k: (1e-4 if k == 'wheel' else 2e-6) for k in errors}
    passed = all(errors[k] <= tolerances[k] for k in errors) and memory_pairs > 0 and wheel_pairs > 0
    return dict(passed=passed, raw_formula_verified=not fast_on,
                raw_check='bounded_fast_increment' if fast_on else 'full_recurrence',
                inferred_fast_peak_nm=inferred_fast_peak, mode='shadow' if mode == 1 else 'on', samples=n,
                checked_memory_pairs=memory_pairs, checked_wheel_pairs=wheel_pairs,
                checked_rate_filter_pairs=filter_pairs,rate_filter_cutoff_hz=config.values['filter.rate.cutoff_hz'],
                wheel_alignment='previous_post_motor_sample_plus_current_body_rate',
                max_residual=errors, tolerance=tolerances,
                raw_peak_nm=peak_raw, candidate_clipped_samples=clips,
                candidate_clipped_fraction=clips/n, observed_longest_clip_ms=longest_clip*2,
                legacy_comparison_samples=legacy_pairs, legacy_unavailable_samples=n-legacy_pairs,
                candidate_minus_legacy_peak_nm=peak_delta if legacy_pairs else None,
                candidate_minus_legacy_rms_nm=math.sqrt(square_delta/legacy_pairs) if legacy_pairs else None,
                interpretation='Formula/interface audit only; shadow does not establish closed-loop stability.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--output', type=Path, help='JSON output, default experiment/analysis/<stem>/lqr_audit.json')
    args = parser.parse_args()
    result = audit(args.csv)
    root = args.csv.parent.parent if args.csv.parent.name == 'raw' else args.csv.parent
    output = args.output or root/'analysis'/args.csv.stem/'lqr_audit.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print(output.resolve())
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
