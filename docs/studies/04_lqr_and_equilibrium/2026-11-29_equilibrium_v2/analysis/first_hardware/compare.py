"""Matched early-load windows and deterministic boundary sensitivity.

These ranges are sensitivity intervals, not statistical confidence intervals.
No independent force or mass measurement is available.
"""
import json
import numpy as np
import analyze as a
from metrics import EVENTS


def main():
    metrics = json.loads((a.OUT / 'metrics.json').read_text(encoding='utf8'))
    records = json.loads((a.OUT / 'records.json').read_text(encoding='utf8'))
    old, new = records[1]['config'], records[3]['config']
    result = {'config_changes': {k: [old.get(k), new.get(k)]
                               for k in sorted(set(old) | set(new))
                               if old.get(k) != new.get(k)}, 'pairs': []}
    for j in (1, 2):
        s = next(e for e in metrics['events'] if e['label'] == 'shadow_heavy' and e['event'] == j)
        n = next(e for e in metrics['events'] if e['label'] == 'on_heavy' and e['event'] == j)
        sl, sh = s['boundary_sensitivity']['event_peak_delta_rpm']
        nl, nh = n['boundary_sensitivity']['event_peak_delta_rpm']
        pair = {'event': j,
                'peak_delta_reduction_pct': 100 * (1 - n['event_peak_delta_rpm'] / s['event_peak_delta_rpm']),
                'peak_delta_reduction_boundary_range_pct': [100 * (1 - nh/sl), 100 * (1 - nl/sh)],
                'angle_peak_delta_reduction_pct': 100 * (1 - n['angle_peak_delta_deg'] / s['angle_peak_delta_deg']),
                'beta_shift_magnitude_difference_pct': 100 * (abs(n['beta_shift_deg']/s['beta_shift_deg']) - 1),
                'matched_windows': {}}
        for label in ('shadow_heavy', 'on_heavy'):
            d, _, _ = a.load(label, a.FILES[label])
            t = (d['tick']-d['tick'][0])*.002
            start, end = EVENTS[label][j-1]
            pre = (t >= start-8) & (t < start-2)
            w0 = np.median(d['wheel_rpm'][pre])
            # Both holds last at least 4.94 s: exclude contact at removal.
            mask = (t >= start+3.5) & (t < start+4.5)
            pair['matched_windows'][label] = {
                'seconds_after_load': [3.5, 4.5],
                'mean_rpm': float(np.mean(d['wheel_rpm'][mask])),
                'mean_abs_delta_rpm': float(np.mean(abs(d['wheel_rpm'][mask]-w0)))}
        result['pairs'].append(pair)
    (a.OUT/'comparison.json').write_text(json.dumps(result, indent=2), encoding='utf8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
