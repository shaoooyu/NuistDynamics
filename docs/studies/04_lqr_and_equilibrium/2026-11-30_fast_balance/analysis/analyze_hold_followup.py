"""Additional descriptive metrics; no causal significance test on two events."""
import json
import numpy as np
import analyze_fast_hardware as a

def strict_recovery(d, start):
    t = a.reltime(d)
    good = ((abs(d['wheel_rpm']) <= 100)
            & (abs(np.degrees(d['rate_rad_s'])) <= .3)
            & (abs(np.degrees(d['roll_rad']-d['lqr_reference_rad'])) <= .05))
    beginning = None
    previous = None
    for i in np.flatnonzero((t >= start) & (t <= start+20)):
        if not good[i]:
            beginning = None
        else:
            if beginning is None or (previous is not None and t[i]-previous > .05):
                beginning = t[i]
            if t[i]-beginning >= 5:
                return float(beginning-start)
        previous = t[i]
    return None

def summarize(d, windows):
    out = {}
    for name, (lo, hi) in windows.items():
        m = a.window(d, lo, hi)
        r = a.metrics(d, lo, hi)
        r['wheel_linear_slope_rpm_s'] = float(np.polyfit(a.reltime(d)[m], d['wheel_rpm'][m], 1)[0])
        r['reference_mean_deg'] = float(np.mean(np.degrees(d['lqr_reference_rad'][m])))
        out[name] = r
    return out

def main():
    d, _ = a.load(a.NEW_FILES['on_hold20'])
    old, _ = a.load(a.OLD_FILE)
    result = {'new_windows': summarize(d, {
        'pre_load': (30,55), 'left_hold_last5': (77,82),
        'between': (92,112), 'right_hold_last5': (137,142), 'post': (155,180)}),
        'old_windows': summarize(old, {'left_hold_last5': (67,72), 'right_hold_last5': (128,133)}),
        'strict_recovery_new_s': [strict_recovery(d,83.3),strict_recovery(d,143.6)],
        'strict_recovery_old_s': [strict_recovery(old,73.18),strict_recovery(old,134.16)],
        'recovery_definition': 'All recorded samples meet |wheel|<=100rpm, |rate|<=0.3deg/s, |roll-reference|<=0.05deg for 5s; gaps >50ms reset. Missing samples remain unobserved.',
        'event_timing': 'Curve-estimated release times, not measured hand-contact times.'}
    (a.HERE/'hold_followup.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(result,indent=2))

if __name__ == '__main__':
    main()
