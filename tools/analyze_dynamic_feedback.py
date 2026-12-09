"""Audit dynamic feedback against BIN and the documented controller.

No motion simulation: shadow torque is evaluated on the recorded trajectory.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from dynamic_feedback import TARGET, validate_metadata


def audit_arrays(lines, d):
    metadata = validate_metadata(next(x for x in lines if x.startswith('# dynamic ')))
    if metadata['mode'] not in (1, 2):
        raise ValueError('Dynamic audit requires shadow/on telemetry')
    def fields(prefix):
        return dict(t.split('=',1) for t in next(x for x in lines if x.startswith(prefix)).split() if '=' in t)
    filt = fields('# rate_filter ')
    if filt.get('mode') != '2':
        raise ValueError('Dynamic feedback requires active LP8')
    t = {k: float(v) for k,v in fields('# tuning ').items()}
    schema6 = 'slow_applied_rad' in d
    if 'nominal_limited_nm' not in d and any(t[f'{loop}_{term}'] != 0 for loop in ('speed','roll','rate') for term in ('ki','kd')):
        raise ValueError('Dynamic nominal controller must be pure P')
    if not all(np.isfinite(v).all() for v in d.values()):
        raise ValueError('Nonfinite dynamic telemetry')
    flags = d['dynamic_flags'].astype(int)
    valid = (d['mode']==2) & (d['faults']==0) & ((d['flags'].astype(int)&159)==159)
    if not valid.any() or np.any((flags[valid]&1)==0) or np.any(d['filter_valid'][valid]!=1):
        raise ValueError('Missing valid dynamic balance samples')
    continuous = valid[1:] & valid[:-1] & (np.diff(d['tick'])==1)
    seeded = valid & ((flags&64)!=0)
    q, qf, qb = d['rate_rad_s'], d['rate_filtered_rad_s'], d['rate_slow_rad_s']
    errors = {}
    def check(name, difference, mask, tolerance=3e-6):
        value = float(np.max(abs(difference[mask]), initial=0))
        errors[name] = value
        if value > tolerance:
            raise ValueError(f'{name} mismatch: {value:.9g} > {tolerance}')
    check('lp8_recurrence_rad_s', qf[1:]-(float(filt['b'])*(q[1:]+q[:-1])+float(filt['a'])*qf[:-1]), continuous, 1e-5)
    check('slow_recurrence_rad_s', qb[1:]-(float(metadata['b'])*(qf[1:]+qf[:-1])+float(metadata['a'])*qb[:-1]),
          continuous & ((flags[1:]&64)==0), 1e-6)
    check('seed_rad_s', qb-qf, seeded, 1e-7)
    raw = float(metadata['rate_high'])*(qf-d['dynamic_rate_ref_rad_s'])+float(metadata['rate_add'])*qb
    check('added_torque_nm', d['nominal_raw_nm']+d['dynamic_added_nm']-raw, valid)
    limit = t['rate_limit_nm']
    candidate = np.clip(raw,-limit,limit)
    check('shadow_total_nm', d['dynamic_shadow_nm']-candidate, valid)
    nominal = np.clip(d['nominal_raw_nm'],-limit,limit)
    actual = candidate if metadata['mode']==2 else nominal
    check('actual_base_nm', d['base_nm']-actual, valid)
    check('total_with_injection_nm', d['torque_cmd_nm']-np.clip(actual+d['applied_nm'],-limit,limit), valid)
    # Control consumes motor feedback before driver_motor_tick; capture logs
    # the updated feedback afterwards. Only adjacent ticks support this audit.
    wheel = d['wheel_rpm'][:-1]*.1047197551+q[1:]
    trim = np.clip(-float(metadata['w'])/float(metadata['k'])*wheel,
                   -t['speed_limit_rad'],t['speed_limit_rad'])
    applied = d['slow_applied_rad'][1:] if schema6 else 0
    ref = np.clip(t['upright_rad']+applied+trim,-t['ref_limit_rad'],t['ref_limit_rad'])
    slow_errors = None
    if schema6:
        from analyze_slow_reference import audit_slow
        slow_errors = audit_slow(lines,d,valid,continuous,wheel)
    rate_ref = np.clip((float(metadata['k'])/float(metadata['rate_high']))*(ref-d['roll_rad'][1:]),-t['roll_limit_rad_s'],t['roll_limit_rad_s'])
    check('candidate_roll_reference_rad', d['dynamic_roll_ref_rad'][1:]-ref, continuous, 1e-6)
    check('candidate_rate_reference_rad_s', d['dynamic_rate_ref_rad_s'][1:]-rate_ref, continuous, 2e-6)
    if schema6:
        # The six nominal PID I/D states are intentionally absent from schema 6.
        check('nominal_limited',d['nominal_limited_nm']-nominal,valid)
    elif 'nominal_limited_nm' in d:
        from config_contract import ConfigMetadata
        cfg=ConfigMetadata()
        for line in lines: cfg.feed(line)
        if not cfg.complete(): raise ValueError('Missing full PID configuration')
        def pid_output(loop,error):
            terms=int(cfg.values[f'pid.{loop}.terms'])
            return (cfg.values[f'pid.{loop}.kp']*error if terms&1 else 0)+d[f'{loop}_i'][1:]+d[f'{loop}_d'][1:]
        speed=pid_output('speed',-wheel)
        nominal_ref=np.clip(t['upright_rad']+np.clip(speed,-t['speed_limit_rad'],t['speed_limit_rad']),-t['ref_limit_rad'],t['ref_limit_rad'])
        rate=np.clip(pid_output('angle',nominal_ref-d['roll_rad'][1:]),-t['roll_limit_rad_s'],t['roll_limit_rad_s'])
        check('nominal_roll_reference',d['nominal_roll_ref_rad'][1:]-nominal_ref,continuous)
        check('nominal_rate_reference',d['nominal_rate_ref_rad_s'][1:]-rate,continuous)
        check('nominal_raw_PID',d['nominal_raw_nm'][1:]-pid_output('rate',qf[1:]-rate),continuous)
        check('nominal_limited',d['nominal_limited_nm']-nominal,valid)
    else:
        nominal_ref = np.clip(t['upright_rad']+np.clip(-t['speed_kp']*wheel,
            -t['speed_limit_rad'],t['speed_limit_rad']),-t['ref_limit_rad'],t['ref_limit_rad'])
        nominal_rate = np.clip(t['roll_kp']*(nominal_ref-d['roll_rad'][1:]),
                              -t['roll_limit_rad_s'],t['roll_limit_rad_s'])
        check('nominal_controller_nm', d['nominal_raw_nm'][1:]-t['rate_kp']*(qf[1:]-nominal_rate), continuous)
    if metadata['mode']==2:
        check('active_roll_reference_rad',d['roll_ref_rad']-d['dynamic_roll_ref_rad'],valid)
        check('active_rate_reference_rad_s',d['rate_ref_rad_s']-d['dynamic_rate_ref_rad_s'],valid)
    return dict(metadata=metadata, valid_samples=int(valid.sum()), adjacent_samples=int(continuous.sum()),
        error_max=errors, max_added_nm=float(np.max(abs(d['dynamic_added_nm'][valid]))),
        max_shadow_nm=float(np.max(abs(candidate[valid]))),
        actual_rms_nm=float(np.sqrt(np.mean(actual[valid]**2))),
        shadow_rms_nm=float(np.sqrt(np.mean(candidate[valid]**2))),
        reference_clipped_samples=int(np.count_nonzero(flags[valid]&14)),
        candidate_torque_clipped_samples=int(np.count_nonzero(flags[valid]&16)),
        shadow_at_or_above_ident_limit_samples=int(np.count_nonzero(abs(candidate[valid])>=.8)),
        slow=slow_errors if schema6 else None,
        interpretation='Shadow is same-trajectory arithmetic; it does not predict vehicle motion or current.')


def analyze(path):
    from analyze_phase_blocks import load_audited
    lines,d,quality,end = load_audited(path)
    return dict(source=str(Path(path).resolve()),quality=quality,end=end,**audit_arrays(lines,d))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    result=analyze(args.file)
    text=json.dumps(result,indent=2,allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(text+'\n',encoding='utf-8')
    print(text)


if __name__=='__main__': main()
