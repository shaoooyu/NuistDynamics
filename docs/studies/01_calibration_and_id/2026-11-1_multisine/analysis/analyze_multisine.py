"""Audit schema-2 multisine records without modifying or interpolating raw data.

Run from any directory. Replays BIN, checks CSV equality, fits Fourier coefficients
on actual received times. Three full periods after the first period are used.
Repeat consistency and adjacent-bin contrast are descriptive, not confidence tests.
"""
from pathlib import Path
import io
import json
import re
import sys
import csv
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from debug_binary import CaptureDecoder

BINS = np.array([4, 6, 9, 11, 14, 18, 24, 32, 44, 60])
FREQ = BINS / 20
CHANNELS = {
    'applied_nm': (1., 'Injection (Nm)'),
    'roll_rad': (180 / np.pi, 'Roll (deg)'),
    'rate_rad_s': (180 / np.pi, 'Rate (deg/s)'),
    'wheel_rpm': (1., 'Wheel (rpm)'),
    'torque_cmd_nm': (1., 'Total command (Nm)'),
    'iq_ma': (.001, 'Iq feedback (A)'),
}

def stats(y):
    return dict(mean=float(y.mean()), std=float(y.std()),
                rms=float(np.sqrt(np.mean(y*y))), peak_abs=float(np.max(abs(y))),
                min=float(y.min()), max=float(y.max()))

def fourier_fit(t, y, trend=True):
    # All 0.05-Hz bins through 5 Hz, including unexcited neighbors. This avoids
    # treating missing samples as equally spaced. The trend is fit jointly.
    f = np.arange(1, 101) / 20
    phase = 2*np.pi*(t[:, None]-10)*f
    nuisance = [np.ones(len(t))]
    if trend:
        nuisance.append((t-t.mean())/20)
    x = np.column_stack(nuisance + [np.cos(phase), np.sin(phase)])
    beta, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
    assert rank == x.shape[1]
    n = len(nuisance)
    return beta[n:n+100]-1j*beta[n+100:n+200]

def high_band(d, mask):
    ids = np.flatnonzero(mask)
    segments = np.split(ids, np.flatnonzero(np.diff(d['tick'][ids]) != 1)+1)
    n = 512
    w = np.hanning(n)
    f = np.fft.rfftfreq(n, .002)
    spectra = []
    for segment in segments:
        for start in range(0, len(segment)-n+1, n//2):
            ix = segment[start:start+n]
            y = np.column_stack([d[k][ix]*CHANNELS[k][0]
                                 for k in ['rate_rad_s', 'torque_cmd_nm', 'iq_ma']])
            p = abs(np.fft.rfft((y-y.mean(axis=0))*w[:, None], axis=0))**2
            p /= 500*np.sum(w*w)
            p[1:-1] *= 2
            spectra.append(p)
    if not spectra:
        return None
    p = np.mean(spectra, axis=0)
    hi = (f >= 20) & (f <= 200)
    return dict(windows=len(spectra), rate_rms_20_200_deg_s=float(np.sqrt(p[hi, 0].sum()*500/n)),
                torque_rms_20_200_nm=float(np.sqrt(p[hi, 1].sum()*500/n)),
                iq_rms_20_200_A=float(np.sqrt(p[hi, 2].sum()*500/n)),
                rate_peak_20_200_hz=float(f[hi][np.argmax(p[hi, 0])]))

def analyze(path):
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    header = next(x for x in lines if x.startswith('tick,')).split(',')
    rows = [x for x in lines if x and x[0].isdigit()]
    a = np.loadtxt(io.StringIO('\n'.join(rows)), delimiter=',')
    d = dict(zip(header, a.T))
    sink = io.BytesIO()
    decoder = CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as handle:
        while block := handle.read(65536):
            decoder.feed(block)
    assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()] == rows
    assert 'period_ticks=10000 bins=4,6,9,11,14,18,24,32,44,60' in next(x for x in lines if x.startswith('# identify_wave'))
    tuning = {k: float(v) for k, v in re.findall(r'(\w+)=([^ ]+)', next(x for x in lines if x.startswith('# tuning ')))}
    valid = ((d['mode'] == 2) & (d['faults'] == 0) &
             ((d['flags'].astype(int) & 159) == 159) & (d['run_id'] == 9003))
    active = valid & np.isin(d['ident_phase'], [2, 3, 4])
    t = d['ident_tick']*.002
    assert np.all(np.diff(d['tick']) > 0)
    assert np.all(np.diff(d['ident_tick'][active]) > 0)
    quality = decoder.quality()
    record = dict(name=path.stem, source=str(path.relative_to(ROOT)), quality=quality,
                  end=decoder.end, bin_csv_numeric_equal=True, tuning=tuning,
                  terminal_phase=int(d['ident_phase'][-1]), reasons=np.unique(d['ident_reason']).tolist(),
                  max_gap_ms=float(np.max(np.diff(d['tick']))*2),
                  requested_applied_error=float(np.max(abs(d['requested_nm'][active]-d['applied_nm'][active]))),
                  total_command_sum_error=float(np.max(abs(d['torque_cmd_nm'][active]-d['base_nm'][active]-d['applied_nm'][active]))),
                  active={k: stats(d[k][active]*scale) for k, (scale, _) in CHANNELS.items()},
                  max_angle_deviation_from_baseline_deg=float(np.max(abs(d['roll_rad'][active]-np.mean(d['roll_rad'][valid & (t < 10)])))*180/np.pi),
                  max_base_nm=float(np.max(abs(d['base_nm'][active]))),
                  max_motor_age_ms=float(d['motor_age_ms'][active].max()),
                  max_imu_age_ms=float(d['imu_age_cycles'][active].max()/170000),
                  intervals=[], fourier={})
    for lo, hi in [(0, 10), (10, 30), (30, 50), (50, 70), (70, 90), (92, 112)]:
        mask = active & (t >= lo) & (t < hi)
        record['intervals'].append(dict(start_s=lo, end_s=hi, samples=int(mask.sum()),
             missing_or_invalid=int((hi-lo)*500-mask.sum()),
             metrics={k: stats(d[k][mask]*scale) for k, (scale, _) in CHANNELS.items()},
             high_band=high_band(d, mask)))
    ys = np.column_stack([d[k]*scale for k, (scale, _) in CHANNELS.items()])
    coefs, untrended = [], []
    for lo in (30, 50, 70):
        mask = valid & (d['ident_phase'] == 3) & (t >= lo) & (t < lo+20)
        assert mask.sum() >= 9900, 'Too many missing/invalid samples for this estimator'
        coefs.append(fourier_fit(t[mask], ys[mask]))
        untrended.append(fourier_fit(t[mask], ys[mask], trend=False))
    c = np.array(coefs)  # period, bin, channel; cos - i*sin convention
    c0 = np.array(untrended)
    u = c[:, BINS-1, 0]
    for j, k in enumerate(CHANNELS):
        y = c[:, BINS-1, j]
        h_period = y/u
        h = np.sum(y*np.conj(u), axis=0)/np.sum(abs(u)**2, axis=0)
        gamma = abs(np.sum(y*np.conj(u), axis=0))**2/(np.sum(abs(u)**2, axis=0)*np.sum(abs(y)**2, axis=0))
        scatter = np.sqrt(np.mean(abs(h_period-h)**2, axis=0))
        # Both immediate unexcited neighbors; not a noise-only estimate.
        neighbor = np.array([np.sqrt(np.mean(abs(c[:, [b-2, b], j])**2)) for b in BINS])
        h0 = np.mean(c0[:, BINS-1, j]/c0[:, BINS-1, 0], axis=0)
        record['fourier'][k] = [dict(frequency_hz=float(f),
            input_peak_nm=float(np.mean(abs(u[:, i]))),
            coherent_output_peak=float(abs(np.mean(y[:, i]))),
            period_output_peak=abs(y[:, i]).tolist(),
            gain_abs=float(abs(h[i])), phase_deg=float(np.angle(h[i], deg=True)),
            h_real=float(h[i].real), h_imag=float(h[i].imag),
            period_h_real=h_period[:, i].real.tolist(), period_h_imag=h_period[:, i].imag.tolist(),
            repeat_consistency=float(gamma[i]), relative_period_scatter=float(scatter[i]/max(abs(h[i]), 1e-30)),
            adjacent_unexcited_rms=float(neighbor[i]),
            tone_to_adjacent=float(abs(np.mean(y[:, i]))/max(neighbor[i], 1e-30)),
            trend_sensitivity_relative=float(abs(h0[i]-h[i])/max(abs(h[i]), 1e-30))) for i, f in enumerate(FREQ)]
    ids = np.flatnonzero(active)
    cuts = np.flatnonzero((np.diff(d['roll_rad'][ids]) != 0) | (np.diff(d['tick'][ids]) != 1))+1
    holds = [ix for ix in np.split(ids, cuts) if len(ix) >= 50]
    record['angle_holds'] = dict(count_100ms=len(holds), max_duration_s=max([len(ix)*.002 for ix in holds], default=0),
        fraction_received_active_samples=sum(len(ix) for ix in holds)/len(ids))
    adjacent = (np.diff(d['tick'][ids]) == 1)
    jumps = abs(np.diff(d['roll_rad'][ids]))*180/np.pi
    record['max_contiguous_angle_jump_deg'] = float(jumps[adjacent].max())

    fig, axes = plt.subplots(6, 1, figsize=(13, 12), sharex=True, layout='constrained')
    for ax, (k, (scale, label)) in zip(axes, CHANNELS.items()):
        ax.plot(t[active], d[k][active]*scale, lw=.55)
        ax.axvspan(30, 90, color='green', alpha=.08)
        for edge in (10, 30, 50, 70, 90, 92):
            ax.axvline(edge, color='gray', lw=.6, alpha=.5)
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
    axes[0].set_title(path.stem + ' | shaded: three periods used for frequency estimates')
    axes[-1].set_xlabel('Time since identification start (s)')
    fig.savefig(OUT / (path.stem+'_overview.png'), dpi=145)
    plt.close(fig)
    return record

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--names', nargs='+', help='Explicit completed records, without extension')
    args = parser.parse_args()
    paths = ([OUT.parent/'raw'/f'{name}.csv' for name in args.names] if args.names
             else sorted((OUT.parent/'raw').glob('profile_*.csv')))
    records = []
    for path in paths:
        # Recorder creates the quality file immediately but populates it only
        # after closing the capture. Do not inspect a still-growing record.
        try:
            saved_quality = json.loads(path.with_suffix('.quality.json').read_text())
        except (FileNotFoundError, json.JSONDecodeError):
            print('Skipping unfinished capture', path.name, flush=True)
            continue
        if not saved_quality.get('identification_completed') or not saved_quality.get('normal_end'):
            print('Skipping incomplete identification', path.name, flush=True)
            continue
        print('Analyzing', path.name, flush=True)
        records.append(analyze(path))
    assert records, 'No completed records'
    result = dict(method='Actual-time Fourier LS, 0.05..5 Hz + intercept + linear trend, separate 30-50/50-70/70-90s periods; no interpolation.',
        caveats=['Only three periods; repeat consistency is not a statistically established coherence or causal proof.',
                 'Adjacent unexcited bins contain background, leakage and nonlinear response; not pure sensor noise.',
                 'Observed closed-loop transfer includes actuator and sensor dynamics; injected command is not measured torque.',
                 'Angle-hold events retained in the primary analysis, not selectively removed.'], records=records)
    (OUT/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    with (OUT/'frequency_response.csv').open('w', newline='', encoding='utf-8-sig') as handle:
        writer = csv.writer(handle)
        cols = ['frequency_hz', 'input_peak_nm', 'coherent_output_peak', 'gain_abs', 'phase_deg',
                'repeat_consistency', 'relative_period_scatter', 'tone_to_adjacent', 'trend_sensitivity_relative']
        writer.writerow(['record', 'channel']+cols)
        for record in records:
            for key, rows in record['fourier'].items():
                for row in rows:
                    writer.writerow([record['name'], key]+[row[c] for c in cols])
    fig, axes = plt.subplots(3, 2, figsize=(13, 10), sharex=True, layout='constrained')
    for col, key in enumerate(['rate_rad_s', 'wheel_rpm']):
        for record in records:
            rows = record['fourier'][key]
            label = record['name']
            axes[0, col].loglog(FREQ, [r['gain_abs'] for r in rows], 'o-', label=label)
            axes[1, col].semilogx(FREQ, [r['repeat_consistency'] for r in rows], 'o-')
            axes[2, col].semilogx(FREQ, [r['tone_to_adjacent'] for r in rows], 'o-')
        axes[0, col].set_title(CHANNELS[key][1]+' / injection')
        axes[0, col].set_ylabel('Gain (output unit / Nm)')
        axes[0, col].legend()
        axes[1, col].set_ylabel('Repeat consistency (3 periods)')
        axes[1, col].set_ylim(0, 1.03)
        axes[2, col].set_ylabel('Tone / adjacent-bin amplitude')
        axes[2, col].set_xlabel('Frequency (Hz)')
        for ax in axes[:, col]:
            ax.grid(alpha=.25)
    fig.suptitle('Exploratory closed-loop estimates: inspect repeatability before fitting a model')
    fig.savefig(OUT/'frequency_response.png', dpi=150)
    plt.close(fig)
    print('Saved', OUT/'summary.json', flush=True)

if __name__ == '__main__':
    main()
