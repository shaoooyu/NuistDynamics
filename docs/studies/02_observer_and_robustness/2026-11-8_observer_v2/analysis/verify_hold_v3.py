"""Validate current production C on the recorded v2 pair, through the fault tick.

Fixed-input estimator replay only: it cannot predict post-fault vehicle motion.
Recovered ON samples use the explicitly verified original sidecar configuration.
"""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

BASE = Path(__file__).resolve().parent.parent
ROOT = BASE.parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from config_contract import ConfigMetadata
from replay_observer import compile_observer, run

OUT = BASE / 'analysis' / 'hold_v3'
OUT.mkdir(exist_ok=True)
lib = compile_observer(OUT)
reports = []
for label, stem in [
    ('shadow', '20261108_212448_557531_observer_v2_shadow_3979a8'),
    ('on', '20261108_212651_354642_observer_v2_on_b27e0a'),
]:
    config_path = BASE / (stem + '.config.json')
    cfg = ConfigMetadata()
    for line in json.loads(config_path.read_text(encoding='utf-8'))['metadata']:
        cfg.feed(line)
    assert cfg.complete() and cfg.values['observer.bias_ki'] == 0
    source = (BASE / (stem + '.csv') if label == 'shadow' else
              BASE / 'analysis' / 'recovered' / (stem + '_schema7_recovered.csv'))
    with source.open(encoding='utf-8-sig') as f:
        data = np.genfromtxt((s for s in f if s.strip() and not s.startswith('#')),
                             delimiter=',', names=True)
    fault = np.flatnonzero(data['faults'])
    fault_time = None
    if len(fault):
        # Run the first recorded fault input once; do not replay motion after
        # the motor stopped as if it had remained under active balance control.
        data = data[:fault[0]+1].copy()
        fault_time = float((data['tick'][-1]-1)*.002)
        data['mode'][-1] = 2
    r, gaps = run(lib, data, cfg)
    alternate, _ = run(lib, data, cfg, 'next')
    shadow, _ = run(lib, data, cfg, mode=1)
    valid = np.isfinite(r[:, 0])
    flags = np.nan_to_num(r[:, 5]).astype(int)
    applied = valid & ((flags & 512) == 0)
    adjacent = valid[1:] & valid[:-1] & (np.diff(data['tick']) == 1)
    assert np.all(np.isfinite(r[valid, 6]))
    assert not np.any(flags[valid] & 256)
    assert np.max(abs(r[applied, 0]-r[applied, 1]-r[applied, 2])) < 2e-8
    assert np.max(abs(r[applied, 2]))*180/np.pi <= float(cfg.values['observer.slew_deg_s'])*.002+1e-6
    assert np.all(r[applied & ((flags & 8) != 0), 2] == 0)
    assert np.max(abs(shadow[valid, 0]-r[valid, 0])) < 1e-8
    assert np.max(abs(shadow[valid, 6]-data['roll_rad'][valid])) < 1e-8
    report = dict(
        name=label, source=str(source.relative_to(ROOT)),
        source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest(),
        replay_samples=int(valid.sum()), imputed_ticks=gaps,
        original_fault_time_s=fault_time,
        nonfinite_outputs=int(np.sum(~np.isfinite(r[valid, 6]))),
        hard_rejection_samples=int(np.sum((flags[valid] & 256) != 0)),
        timeout_warning_samples=int(np.sum((flags[valid] & 4096) != 0)),
        max_correction_deg=float(np.max(abs(r[applied, 2]))*180/np.pi),
        max_adjacent_estimate_step_deg=float(np.max(abs(np.diff(r[:, 0])[adjacent]))*180/np.pi),
        max_raw_disagreement_deg=float(np.max(abs(r[valid, 0]-data['roll_rad'][valid]))*180/np.pi),
        gap_policy_difference_deg=float(np.max(abs(alternate[valid, 0]-r[valid, 0]))*180/np.pi),
        recorded_estimate_difference_deg=float(np.max(abs(r[valid, 0]-data['observer_estimate_rad'][valid]))*180/np.pi),
    )
    reports.append(report)
    np.savetxt(OUT / (label+'_replay.csv'),
               np.column_stack([(data['tick']-1)*.002, data['roll_rad'], data['rate_rad_s'], r]),
               delimiter=',', fmt='%.10g', comments='',
               header='time_s,raw_rad,rate_rad_s,estimate_rad,predicted_rad,correction_rad,innovation_rad,bias_rad_s,flags,returned_rad')
payload = dict(algorithm='gyro_hold_v3',
    source_sha256=hashlib.sha256((ROOT/'User/app_observer.c').read_bytes()).hexdigest(),
    interpretation='Fixed-input replay only. Asynchronous capture and missing inputs can shift timeout timing; synthetic C tests separately exercise timeout. No post-fault closed-loop claim.',
    runs=reports)
(OUT/'verification.json').write_text(json.dumps(payload, indent=2), encoding='utf-8')
print(json.dumps(payload, indent=2))
