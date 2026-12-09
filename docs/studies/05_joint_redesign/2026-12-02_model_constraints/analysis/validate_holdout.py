"""Fit only historical releases; test unseen J1/J2 with a disjoint tail zero."""
from pathlib import Path
import importlib.util
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
spec = importlib.util.spec_from_file_location('cv', ROOT/'experiments/2026-12-01_control_cleanup/analysis/cross_validate.py')
cv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cv)
TEST = [
    ('J1', '20261201_203707_064987_J1_hold60_79c700.csv', [142.462, 261.952]),
    ('J2', '20261201_204402_009658_J2_hold60_35f513.csv', [142.042, 261.050]),
]


def main():
    train = [(name, ROOT/'experiments'/rel, windows) for name, rel, windows in cv.CASES]
    test = [(name, ROOT/'experiments/2026-12-01_J1_J2_compare'/rel, onsets) for name, rel, onsets in TEST]
    data = {name: cv.load(path) for name, path, _ in train+test}
    hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for _, path, _ in train+test}
    rows = []; fits = []
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout='constrained')
    for angle in ('observer', 'gyro'):
        for delay in (.3, .45, .6):
            events = []
            for name, _, windows in train:
                d = data[name]
                for lo, hi in windows:
                    m = (d['time'] >= lo) & (d['time'] <= hi) & (abs(d['torque_cmd_nm']) > .12)
                    onset = d['time'][m][0]
                    events.append(dict(w=cv.window(d, onset+delay, onset+5, angle)))
            coef, cond, corr = cv.fit(events)
            fits.append(dict(angle=angle, delay=delay, g_over_jw=float(coef[0]), j_over_jw=float(coef[1]), g_over_j=float(coef[0]/coef[1]), condition=cond, column_cosine=corr))
            for index, (name, _, onsets) in enumerate(test):
                for event, onset in enumerate(onsets):
                    w = cv.window(data[name], onset+delay, onset+5, angle)
                    tail = cv.window(data[name], onset+6, onset+10, angle)
                    beta = cv.tail_beta(tail, coef)
                    prediction = cv.predict(w, coef, beta)
                    best_c = w['T']@(w['y']-w['X']@coef)/(w['T']@w['T'])
                    best_beta = w['theta'][0]-best_c/coef[0]
                    old = np.array([59.93549340390091/cv.JW, 3.145597741926155/cv.JW])
                    old_prediction = cv.predict(w, old, cv.tail_beta(tail, old))
                    row = dict(case=name, event=event+1, onset=onset, angle=angle, delay=delay,
                        heldout=cv.errors(w['y'], prediction), old_nominal=cv.errors(w['y'], old_prediction),
                        refit_test_zero_diagnostic_only=cv.errors(w['y'], cv.predict(w, coef, best_beta)),
                        tail_beta_deg=float(np.degrees(beta)), tail_minus_best_zero_deg=float(np.degrees(beta-best_beta)),
                        beta_sensitivity_rpm={str(v): cv.errors(w['y'], cv.predict(w, coef, beta+np.radians(v)))['rmse_rpm'] for v in (-.01, 0, .01)},
                        missing_fraction=w['missing_fraction'])
                    rows.append(row)
                    if angle == 'observer' and delay == .45:
                        ax = axes[index, event]
                        for p, label in [(w['y'], 'Measured'), (prediction, 'Historical fit + tail zero'), (old_prediction, 'Old nominal + tail zero')]:
                            ax.plot(w['t']-onset, p*30/np.pi, label=label)
                        ax.set(title=f'{name} release {event+1}', xlabel='After response onset (s)', ylabel='Delta absolute wheel speed (rpm)')
                        ax.grid(alpha=.25)
                        if index == 0 and event == 0: ax.legend(fontsize=8)
    nominal = [r for r in rows if r['angle'] == 'observer' and r['delay'] == .45]
    result = dict(method='Historical 8 releases only fit; J1/J2 4 releases held out. Measured theta/q conditional prediction, NOT free rollout. Tail +6..10s zero is retrospective.',
        provenance=hashes, fits=fits, rows=rows, nominal=nominal,
        mean_nominal_rmse={key:float(np.mean([r[key]['rmse_rpm'] for r in nominal])) for key in ('heldout', 'old_nominal', 'refit_test_zero_diagnostic_only')},
        sensitivity_rmse_range=[min(r['heldout']['rmse_rpm'] for r in rows), max(r['heldout']['rmse_rpm'] for r in rows)])
    (OUT/'holdout.json').write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf8')
    fig.savefig(OUT/'holdout.png', dpi=160)
    print(json.dumps({k: result[k] for k in ('mean_nominal_rmse', 'sensitivity_rmse_range', 'nominal')}, indent=2))


if __name__ == '__main__': main()
