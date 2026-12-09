"""Audit schema-2 multisine records without modifying or interpolating raw data.

Run from any directory. Replays BIN, checks CSV equality, fits Fourier coefficients
on actual received times. Frequencies and periods come from recorded metadata.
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
ROOT = OUT.parent
sys.path.insert(0, str(ROOT / 'tools'))
from debug_binary import CaptureDecoder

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

def multisine_schedule(lines, profile):
    def fields(prefix):
        return dict(re.findall(r'(\w+)=([^ ]+)', next(x for x in lines if x.startswith(prefix)).strip()))
    stream, ident, wave = fields('# identify_stream_v1 '), fields('# identify '), fields('# identify_wave ')
    if int(stream['control_period_ms']) != 2 or int(stream['divider']) != 1:
        raise ValueError('Only 500 Hz identification records are supported')
    if int(ident['profile']) != profile or not 5 <= profile <= 16:
        raise ValueError('Profile mismatch or not a supported multisine profile')
    bins = [int(v) for v in wave['bins'].split(',')]
    focused = profile >= 11
    dual = profile >= 13
    expected = [11,32 if profile in (13,15) else 44] if dual else [11,14,60] if focused else [4,6,9,11,14,18,24,32,44,60]
    cycles = int(wave['cycles'])
    if (bins != expected or int(wave['version']) != (3 if dual else 2 if focused else 1)
            or int(wave['period_ticks']) != 10000 or cycles != (6 if focused else 4)
            or wave['scale'] != ('weighted' if dual else '1/3' if focused else '1/10.01')
            or int(ident['baseline_ticks']) != 5000 or int(wave['ramp_ticks']) != 1000
            or int(wave['rest_ticks']) != 10000 or wave['envelope'] != 'smoothstep'):
        raise ValueError('Unsupported or inconsistent waveform metadata; do not guess frequencies/timing')
    if dual:
        amps=[.006,.009 if profile>=15 else .006]
        actual_amps=[float(v) for v in wave['tone_peaks_nm'].split(',')]
        if (wave['phase_rad']!='0,0' or len(actual_amps)!=2 or not np.allclose(actual_amps,amps,rtol=0,atol=1e-9)
                or abs(float(ident['peak_bound_nm'])-sum(amps))>1e-8):
            raise ValueError('Incorrect dual-tone phases or amplitudes')
    elif focused:
        expected_phase = [0,2*np.pi/3,4*np.pi/3] if profile == 11 else [np.pi/2,0,np.pi]
        actual_phase = [float(x) for x in wave['phase_rad'].split(',')]
        if len(actual_phase) != 3 or not np.allclose(actual_phase,expected_phase,rtol=0,atol=1e-8):
            raise ValueError('Incorrect three-tone phases')
        if abs(float(wave['tone_peak_nm'])-.006)>1e-9 or abs(float(ident['peak_bound_nm'])-.018)>1e-8:
            raise ValueError('Incorrect three-tone amplitude metadata')
    baseline, period = 10., 20.
    excitation_end = baseline+cycles*period
    recovery = excitation_end+2
    return dict(profile=profile, wave_version=int(wave['version']), bins=bins,
                frequencies_hz=(np.array(bins)/period).tolist(), cycles=cycles,
                analyzed_periods=cycles-1,
                period_starts_s=[baseline+i*period for i in range(1,cycles)],
                steady_end_s=excitation_end, recovery_start_s=recovery, end_s=recovery+20,
                intervals_s=[(0,baseline)]+[(baseline+i*period,baseline+(i+1)*period) for i in range(cycles)]+[(recovery,recovery+20)])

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
    dynamic_audit=None
    if 'dynamic_flags' in d and any(x.startswith('# dynamic ') and 'mode=0' not in x.split() for x in lines):
        from analyze_dynamic_feedback import analyze as audit_dynamic
        dynamic_audit=audit_dynamic(path)
    sink = io.BytesIO()
    decoder = CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as handle:
        while block := handle.read(65536):
            decoder.feed(block)
    assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()] == rows
    profiles=np.unique(d['ident_profile']).astype(int)
    if len(profiles)!=1:
        raise ValueError('A record must contain exactly one profile')
    schedule=multisine_schedule(lines,int(profiles[0]))
    bins=np.array(schedule['bins']);freq=np.array(schedule['frequencies_hz'])
    run_ids=np.unique(d['run_id'][d['run_id']>0])
    if len(run_ids)!=1:
        raise ValueError('A record must contain exactly one started identification run')
    tuning = {k: float(v) for k, v in re.findall(r'(\w+)=([^ ]+)', next(x for x in lines if x.startswith('# tuning ')))}
    valid = ((d['mode'] == 2) & (d['faults'] == 0) &
             ((d['flags'].astype(int) & 159) == 159) & (d['run_id'] == run_ids[0]))
    active = valid & np.isin(d['ident_phase'], [2, 3, 4])
    t = d['ident_tick']*.002
    assert np.all(np.diff(d['tick']) > 0)
    assert np.all(np.diff(d['ident_tick'][active]) > 0)
    quality = decoder.quality()
    if not quality['normal_end'] or not quality['metadata_complete'] or d['ident_phase'][-1]!=5:
        raise ValueError('Capture/identification incomplete; full-period analysis is unavailable')
    record = dict(name=path.stem, source=str(path.resolve()), quality=quality, schedule=schedule,
                  end=decoder.end, bin_csv_numeric_equal=True, tuning=tuning,
                  terminal_phase=int(d['ident_phase'][-1]), reasons=np.unique(d['ident_reason']).tolist(),
                  max_gap_ms=float(np.max(np.diff(d['tick']))*2),
                  requested_applied_error=float(np.max(abs(d['requested_nm'][active]-d['applied_nm'][active]))),
                  total_command_sum_error=float(np.max(abs(d['torque_cmd_nm'][active]-d['base_nm'][active]-d['applied_nm'][active]))),
                  active={k: stats(d[k][active]*scale) for k, (scale, _) in CHANNELS.items()},
                  max_angle_deviation_from_baseline_deg=float(np.max(abs(d['roll_rad'][active]-np.mean(d['roll_rad'][valid & (t < 10)])))*180/np.pi),
                  max_base_nm=float(np.max(abs(d['base_nm'][active]))),
                  max_motor_age_ms=float(d['motor_age_ms'][active].max()),
                  max_imu_age_ms=float(d['imu_age_cycles'][active].max()/170000) if 'imu_age_cycles' in d else None,
                  sample_schema=decoder.begin['schema'],dynamic=dynamic_audit,
                  rate_filter_metadata=next((x for x in lines if x.startswith('# rate_filter ')),None),
                  intervals=[], fourier={})
    for lo, hi in schedule['intervals_s']:
        mask = active & (t >= lo) & (t < hi)
        record['intervals'].append(dict(start_s=lo, end_s=hi, samples=int(mask.sum()),
             missing_or_invalid=int((hi-lo)*500-mask.sum()),
             metrics={k: stats(d[k][mask]*scale) for k, (scale, _) in CHANNELS.items()},
             high_band=high_band(d, mask)))
    ys = np.column_stack([d[k]*scale for k, (scale, _) in CHANNELS.items()])
    coefs, untrended = [], []
    for lo in schedule['period_starts_s']:
        mask = valid & (d['ident_phase'] == 3) & (t >= lo) & (t < lo+20)
        assert mask.sum() >= 9900, 'Too many missing/invalid samples for this estimator'
        coefs.append(fourier_fit(t[mask], ys[mask]))
        untrended.append(fourier_fit(t[mask], ys[mask], trend=False))
    c = np.array(coefs)  # period, bin, channel; cos - i*sin convention
    c0 = np.array(untrended)
    u = c[:, bins-1, 0]
    if np.any(np.abs(u)<1e-8):
        raise ValueError('Missing actual excitation at a declared frequency')
    for j, k in enumerate(CHANNELS):
        y = c[:, bins-1, j]
        h_period = y/u
        h = np.sum(y*np.conj(u), axis=0)/np.sum(abs(u)**2, axis=0)
        gamma = abs(np.sum(y*np.conj(u), axis=0))**2/(np.sum(abs(u)**2, axis=0)*np.sum(abs(y)**2, axis=0))
        scatter = np.sqrt(np.mean(abs(h_period-h)**2, axis=0))
        # Both immediate unexcited neighbors; not a noise-only estimate.
        neighbor = np.array([np.sqrt(np.mean(abs(c[:, [b-2, b], j])**2)) for b in bins])
        h0 = np.mean(c0[:, bins-1, j]/c0[:, bins-1, 0], axis=0)
        record['fourier'][k] = [dict(frequency_hz=float(f),
            input_peak_nm=float(np.mean(abs(u[:, i]))),
            period_input_peak_nm=abs(u[:,i]).tolist(),
            coherent_output_peak=float(abs(np.mean(y[:, i]))),
            period_output_peak=abs(y[:, i]).tolist(),
            rms_period_output_peak=float(np.sqrt(np.mean(abs(y[:,i])**2))),
            period_response_phase_deg=np.angle(h_period[:,i],deg=True).tolist(),
            gain_abs=float(abs(h[i])), phase_deg=float(np.angle(h[i], deg=True)),
            h_real=float(h[i].real), h_imag=float(h[i].imag),
            period_h_real=h_period[:, i].real.tolist(), period_h_imag=h_period[:, i].imag.tolist(),
            repeat_consistency=float(gamma[i]), relative_period_scatter=float(scatter[i]/max(abs(h[i]), 1e-30)),
            adjacent_unexcited_rms=float(neighbor[i]),
            tone_to_adjacent=float(abs(np.mean(y[:, i]))/max(neighbor[i], 1e-30)),
            trend_sensitivity_relative=float(abs(h0[i]-h[i])/max(abs(h[i]), 1e-30))) for i, f in enumerate(freq)]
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
        ax.axvspan(30, schedule['steady_end_s'], color='green', alpha=.08)
        for edge in [10]+schedule['period_starts_s']+[schedule['steady_end_s'],schedule['recovery_start_s']]:
            ax.axvline(edge, color='gray', lw=.6, alpha=.5)
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
    axes[0].set_title(path.stem + f" | shaded: {schedule['analyzed_periods']} periods used for frequency estimates")
    axes[-1].set_xlabel('Time since identification start (s)')
    fig.savefig(OUT / (path.stem+'_overview.png'), dpi=145)
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(12,8),sharex=True,layout='constrained')
    for col,key in enumerate(['rate_rad_s','wheel_rpm']):
        rows=record['fourier'][key]
        for p,start in enumerate(schedule['period_starts_s']):
            axes[0,col].semilogx(freq,[v['period_output_peak'][p] for v in rows],'.',label=f'{start:g}-{start+20:g}s')
            axes[1,col].semilogx(freq,[v['period_response_phase_deg'][p] for v in rows],'.')
        axes[0,col].semilogx(freq,[v['coherent_output_peak'] for v in rows],'k-',label='Coherent mean')
        axes[0,col].semilogx(freq,[v['rms_period_output_peak'] for v in rows],'k--',label='RMS of period peaks')
        axes[0,col].set_ylabel(CHANNELS[key][1]+' peak');axes[0,col].legend(fontsize=7)
        axes[1,col].set_ylabel('Output / injection phase (deg)');axes[1,col].set_ylim(-185,185)
        axes[1,col].set_xlabel('Frequency (Hz)')
        for ax in axes[:,col]:ax.grid(alpha=.25)
    fig.suptitle(path.stem+' | individual periods: inspect phase cancellation before interpreting a small mean')
    fig.savefig(OUT/(path.stem+'_periods.png'),dpi=145);plt.close(fig)
    return record

def main():
    global OUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',nargs='+',type=Path,help='Completed multisine CSV records with matching BIN files')
    parser.add_argument('--output',type=Path,help='Analysis directory (default: sibling of raw/)')
    args = parser.parse_args()
    paths=[p.resolve() for p in args.files]
    OUT=(args.output or paths[0].parent.parent/'analysis').resolve()
    OUT.mkdir(parents=True,exist_ok=True)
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
    result = dict(method='Actual-time Fourier LS, 0.05..5 Hz + intercept + linear trend; skip first excitation period, analyze all following complete periods specified by metadata; no interpolation.',
        caveats=['Few periods; repeat consistency is not a statistically established coherence or causal proof.',
                 'A small coherent mean can result from phase cancellation. Inspect individual-period amplitudes and phases.',
                 'Adjacent unexcited bins contain background, leakage and nonlinear response; not pure sensor noise.',
                 'Observed closed-loop transfer includes actuator and sensor dynamics; injected command is not measured torque.',
                 'Angle-hold events retained in the primary analysis, not selectively removed.'], records=records)
    (OUT/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    with (OUT/'frequency_response.csv').open('w', newline='', encoding='utf-8-sig') as handle:
        writer = csv.writer(handle)
        cols = ['frequency_hz', 'input_peak_nm', 'coherent_output_peak', 'rms_period_output_peak', 'gain_abs', 'phase_deg',
                'repeat_consistency', 'relative_period_scatter', 'tone_to_adjacent', 'trend_sensitivity_relative']
        writer.writerow(['record', 'channel']+cols)
        for record in records:
            for key, rows in record['fourier'].items():
                for row in rows:
                    writer.writerow([record['name'], key]+[row[c] for c in cols])
    with (OUT/'period_response.csv').open('w',newline='',encoding='utf-8-sig') as handle:
        writer=csv.writer(handle)
        writer.writerow(['record','channel','period_start_s','frequency_hz','input_peak_nm','output_peak','response_phase_deg'])
        for record in records:
            for key,rows in record['fourier'].items():
                for row in rows:
                    for p,start in enumerate(record['schedule']['period_starts_s']):
                        writer.writerow([record['name'],key,start,row['frequency_hz'],row['period_input_peak_nm'][p],row['period_output_peak'][p],row['period_response_phase_deg'][p]])
    fig, axes = plt.subplots(3, 2, figsize=(13, 10), sharex=True, layout='constrained')
    for col, key in enumerate(['rate_rad_s', 'wheel_rpm']):
        for record in records:
            rows = record['fourier'][key]
            frequencies=[r['frequency_hz'] for r in rows]
            label = record['name']
            axes[0, col].loglog(frequencies, [r['gain_abs'] for r in rows], 'o-', label=label)
            axes[1, col].semilogx(frequencies, [r['repeat_consistency'] for r in rows], 'o-')
            axes[2, col].semilogx(frequencies, [r['tone_to_adjacent'] for r in rows], 'o-')
        axes[0, col].set_title(CHANNELS[key][1]+' / injection')
        axes[0, col].set_ylabel('Gain (output unit / Nm)')
        axes[0, col].legend()
        axes[1, col].set_ylabel('Repeat consistency (see period count)')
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
