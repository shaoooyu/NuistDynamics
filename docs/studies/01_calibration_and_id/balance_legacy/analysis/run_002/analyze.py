"""Analyze retained run_002 samples; do not repair lost/corrupt rows."""
from pathlib import Path
import contextlib
import io
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_debug import StreamAnalysis, StreamRowError

OUT = Path(__file__).resolve().parent
rows, rejected = [], []
parser = None
with contextlib.redirect_stdout(io.StringIO()) as messages:
    for number, raw in enumerate((OUT.parents[1] / 'raw/run_002.csv').read_text(encoding='utf-8-sig').splitlines(), 1):
        line = raw.strip()
        if line.startswith('# debug_stream_v1 '):
            parser = StreamAnalysis(line)
        elif not line or line.startswith(('# R ', '# E ', '# S ', '# F ', '# H ')):
            continue
        elif line == '# end':
            parser.finish(recover=True)
        elif parser:
            previous_count = parser.count
            try:
                parser.feed(line)
            except StreamRowError as exc:
                parser.rejected += 1
                rejected.append({'line': number, 'reason': str(exc)})
                continue
            if parser.count > previous_count:
                rows.append(dict(parser.previous, source_line=number))
(OUT / 'validation.txt').write_text(messages.getvalue(), encoding='utf-8')
assert len(rows) == 2619 and len(rejected) == 3
active = [r for r in rows if r['mode'] == 2 and r['flags'] & 128]
t0 = rows[0]['ms']
start = active[0]['ms']
end = active[-1]['ms']

def values(group, key):
    return np.array([r[key] for r in group], dtype=float)

def stats(group, key, scale=1):
    x = values(group, key) * scale
    return dict(mean=float(x.mean()), min=float(x.min()), max=float(x.max()), std=float(x.std()))

def group_stats(group):
    t = (values(group, 'ms') - start) / 1000
    return dict(samples=len(group), start_ms=group[0]['ms'], end_ms=group[-1]['ms'],
        roll_deg=stats(group, 'roll_rad', 180/np.pi),
        rate_deg_s=stats(group, 'rate_rad_s', 180/np.pi),
        torque_nm=stats(group, 'torque_cmd_nm'),
        iq_cmd_a=stats(group, 'iq_cmd_ma', .001), iq_a=stats(group, 'iq_ma', .001),
        wheel_rpm=stats(group, 'wheel_rpm'),
        wheel_slope_rpm_s=float(np.polyfit(t, values(group, 'wheel_rpm'), 1)[0]))

gaps = [dict(before_ms=a['ms'], after_ms=b['ms'], missing=(b['tick']-a['tick'])//5-1)
        for a,b in zip(rows, rows[1:]) if b['tick']-a['tick'] > 5]
transitions = [rows[0]] + [b for a,b in zip(rows, rows[1:]) if b['mode'] != a['mode']]
stable = [r for r in active if 428500 <= r['ms'] <= 433200]
predicted = np.clip(10 * (values(active, 'rate_rad_s') - values(active, 'rate_ref_rad_s')), -.48, .48)
summary = dict(source='experiments/balance_legacy/raw/run_002.csv', configuration=parser.config, rejected_rows=rejected,
    quality=dict(usable=len(rows), submitted=int(parser.footer['samples']), unavailable=82,
                 loss_percent=82/2701*100, gaps=gaps),
    transitions=[{k:r[k] for k in ('ms','mode','faults','source_line')} for r in transitions],
    active=group_stats(active), interior=group_stats(stable),
    active_faults=sorted(set(r['faults'] for r in active)),
    active_foc_status=sorted(set(r['foc_status'] for r in active)),
    torque_saturated=sum(abs(r['torque_cmd_nm']) >= .48-1e-6 for r in active),
    torque_equation_max_error_nm=float(np.max(np.abs(predicted-values(active,'torque_cmd_nm')))),
    negative_iq_samples=[r for r in active if r['iq_ma']<0],
    bins=[group_stats(g) for sec in range(6) if len(g:=[r for r in active if sec <= (r['ms']-start)/1000 < sec+1]) > 1])
(OUT / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
print(json.dumps(summary, indent=2))

# Break lines at actual transport gaps. No interpolation of missing samples.
def plot_series(ax, group, key, scale=1, label=None, **kwargs):
    ts, ys = [], []
    previous = None
    for r in group:
        if previous is not None and r['ms']-previous > 15:
            ts.append(float('nan')); ys.append(float('nan'))
        ts.append((r['ms']-t0)/1000); ys.append(r[key]*scale)
        previous = r['ms']
    ax.plot(ts, ys, label=label, **kwargs)

fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
plot_series(axs[0], rows, 'roll_rad', 180/np.pi, 'Roll angle')
axs[0].axhline(0, color='black', lw=.7)
axs[0].set_ylabel('Roll (deg)')
plot_series(axs[1], active, 'roll_rad', 180/np.pi, 'Active roll')
plot_series(axs[1], active, 'roll_ref_rad', 180/np.pi, 'Reference')
axs[1].set_ylabel('Active roll (deg)')
plot_series(axs[2], active, 'iq_cmd_ma', .001, 'Command Iq', lw=1)
plot_series(axs[2], active, 'iq_ma', .001, 'Feedback Iq', lw=.8, alpha=.65)
axs[2].set_ylabel('Active Iq (A)')
plot_series(axs[3], rows, 'wheel_rpm', label='Wheel speed')
axs[3].set_ylabel('Wheel (rpm)')
axs[3].set_xlabel('Time since first sample (s)')
for ax in axs:
    ax.axvspan((start-t0)/1000, (end-t0)/1000, color='green', alpha=.08)
    for gap in gaps:
        ax.axvspan((gap['before_ms']-t0)/1000, (gap['after_ms']-t0)/1000, color='orange', alpha=.15)
    ax.grid(alpha=.25); ax.legend(loc='upper right')
fig.suptitle('run_002: green = observed BALANCE interval; orange = data gaps\n'
             '50 A driver setting; 0.48 Nm controller limit; retained commands peak at 10.44 A')
fig.savefig(OUT / 'overview.png', dpi=160)
axs[3].set_xlim((start-t0)/1000-.1,(end-t0)/1000+.1)
axs[0].set_ylim(-.02,.14)
fig.savefig(OUT / 'balance_detail.png', dpi=160)
