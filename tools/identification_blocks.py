"""Versioned phase-block schedule shared by recorder and offline analysis.

No NumPy/plot dependencies: startup validation must work on the recording PC.
Per-sample block identity is derived from the firmware ident_tick, never arrival
time. Baseline admission (first 10 s) is a subset of the first background.
"""
import math


def fields(line):
    return dict(x.split('=', 1) for x in line.split() if '=' in x)


def block_schedule(identify_line, wave_line, profile):
    ident, wave = fields(identify_line), fields(wave_line)
    if profile not in range(17, 23):
        raise ValueError('Block profiles are 17..22')
    expected = dict(version='4', kind='phase_blocks', period_ticks='10000',
                    bins='11' if profile in (17, 19) else '14',
                    order='BA' if profile in (19, 20) else 'AB', scale='1/1.00001',
                    starts_ticks='10000,51000', tone_ticks='31000',
                    background_ticks='10000', total_ticks='92000', cycles='3',
                    ramp_ticks='1000', discard_cycles='1', envelope='smoothstep',
                    phase_origin='block_start')
    amplitude_test = profile == 21
    peaks = [.006, .018, .018, .006] if amplitude_test else [.018, .018] if profile == 22 else [.006, .006]
    if amplitude_test:
        expected.update(version='5', kind='amplitude_blocks', bins='11', order='AABB',
                        starts_ticks='10000,51000,92000,133000', total_ticks='174000',
                        tone_peaks_nm='0.006,0.018,0.018,0.006')
    if any(wave.get(k) != v for k, v in expected.items()):
        raise ValueError('Unsupported phase-block waveform metadata')
    if (ident.get('version') not in (('6',) if profile in (21, 22) else ('5', '6'))
            or ident.get('profile') != str(profile)
            or ident.get('baseline_ticks') != '5000'
            or not math.isclose(float(ident.get('peak_bound_nm', 'nan')), max(peaks), abs_tol=1e-9)
            or (not amplitude_test and not math.isclose(float(wave.get('tone_peak_nm', 'nan')), peaks[0], abs_tol=1e-9))):
        raise ValueError('Incorrect phase-block amplitude or identification metadata')
    order = expected['order']
    blocks, periods, phases, period_peaks, period_blocks = [], [], [], [], []
    for index, (phase, peak) in enumerate(zip(order, peaks)):
        start = 82*index
        blocks.extend([dict(name=f'background_{index+1}', start_s=start, end_s=start+20),
                       dict(name=f'tone_{index+1}', start_s=start+20, end_s=start+82,
                            phase=phase, tone_peak_nm=peak)])
        periods.extend([start+40, start+60])
        phases.extend([phase]*2)
        period_peaks.extend([peak]*2)
        period_blocks.extend([f'tone_{index+1}']*2)
    end = 82*len(peaks)+20
    blocks.append(dict(name='recovery', start_s=end-20, end_s=end))
    return dict(profile=profile, frequency_hz=int(expected['bins']) / 20,
                bin=int(expected['bins']), order=order, end_s=end,
                kind=expected['kind'], peak_bound_nm=max(peaks), oscillator_scale=1/1.00001,
                blocks=blocks, period_starts_s=periods, phase_by_period=phases,
                peak_nm_by_period=period_peaks, block_by_period=period_blocks)


def block_name(tick, schedule=None):
    if schedule is not None:
        for block in schedule['blocks']:
            if block['start_s']*500 <= tick < block['end_s']*500:
                return block['name']
        return 'done'
    if tick < 10000: return 'background_1'
    if tick < 41000: return 'tone_1'
    if tick < 51000: return 'background_2'
    if tick < 82000: return 'tone_2'
    if tick < 92000: return 'recovery'
    return 'done'
