"""Audit profiles 17..22, comparing phase and amplitude-normalized responses.

Requires matching BIN; replay verifies CSV metadata as well as numeric rows.
No interpolation, background subtraction, physical calibration or automatic
gain recommendation. Period scatter describes this record, not confidence.
"""
import argparse
import io
import json
from pathlib import Path
import numpy as np
from analyze_identification import CHANNELS, fourier_fit, stats, high_band
from debug_binary import CaptureDecoder
from identification_blocks import block_schedule, fields
import matplotlib.pyplot as plt


def load_audited(path):
    path = Path(path)
    sink = io.BytesIO()
    decoder = CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as handle:
        while chunk := handle.read(65536):
            decoder.feed(chunk)
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    replay = sink.getvalue().decode('ascii').splitlines()
    # Transport replies are not analytical inputs; every source header and
    # numeric sample must agree with independently replayed binary content.
    def source_rows(xs):
        return [x for x in xs if x and (x[0].isdigit() or x.startswith((
            'tick,', '# identify', '# rate_filter ', '# dynamic ', '# motor_config ', '# tuning ', '# lqr ', '# config ', '# cfg ')))]
    if source_rows(lines) != source_rows(replay):
        raise ValueError('CSV source headers or samples differ from BIN replay')
    quality = decoder.quality()
    if (decoder.begin is None or decoder.begin['schema'] not in (3,4,5,6,7,8)
            or not quality['normal_end'] or not quality['metadata_complete']
            or quality['semantic_errors'] or decoder.end['dropped']
            or decoder.end['overruns']):
        raise ValueError('Requires complete schema-3..8 capture without MCU drops/overruns or semantic errors')
    header = next(x for x in lines if x.startswith('tick,')).split(',')
    rows = [x for x in lines if x and x[0].isdigit()]
    if len(rows) < 2:
        raise ValueError('Insufficient samples')
    a = np.loadtxt(io.StringIO('\n'.join(rows)), delimiter=',', ndmin=2)
    if not np.all(np.isfinite(a)):
        raise ValueError('Non-finite samples')
    return lines, dict(zip(header, a.T)), quality, decoder.end


def expected_wave(t, schedule):
    result = np.zeros_like(t)
    for block in schedule['blocks']:
        if 'phase' not in block: continue
        local = t-block['start_s']
        mask = (local >= 0) & (local < 62)
        x = np.minimum(np.clip(local/2, 0, 1), np.clip((62-local)/2, 0, 1))
        envelope = x*x*(3-2*x)
        result[mask] = (block['tone_peak_nm']*schedule['oscillator_scale'] * envelope[mask]
            * np.sin(2*np.pi*schedule['frequency_hz']*local[mask])
            * (1 if block['phase'] == 'A' else -1))
    return result


def response_summary(y, u):
    h_each = y/u
    h = np.sum(y*np.conj(u))/np.sum(abs(u)**2)
    power = np.sum(abs(y)**2)
    return dict(h_real=float(h.real), h_imag=float(h.imag), gain_abs=float(abs(h)),
                phase_deg=float(np.angle(h, deg=True)),
                relative_period_scatter=float(np.sqrt(np.mean(abs(h_each-h)**2))/abs(h)) if abs(h)>1e-15 else None,
                repeat_consistency=float(abs(np.sum(y*np.conj(u)))**2/(np.sum(abs(u)**2)*power)) if power>1e-30 else None,
                period_h_real=h_each.real.tolist(), period_h_imag=h_each.imag.tolist(),
                period_output_peak=abs(y).tolist(),
                period_response_phase_deg=np.angle(h_each, deg=True).tolist())


def phase_summary(y, u, phases):
    summary = response_summary(y, u)
    summary['by_phase'] = {p:response_summary(y[phases==p],u[phases==p]) for p in ('A','B')}
    ha,hb = [complex(summary['by_phase'][p]['h_real'],summary['by_phase'][p]['h_imag']) for p in ('A','B')]
    summary['phase_group_difference_relative'] = float(abs(ha-hb)/max((abs(ha)+abs(hb))/2,1e-15))
    summary['phase_group_angle_difference_deg'] = float(np.angle(hb/ha,deg=True)) if abs(ha)>1e-15 else None
    return summary


def motion_summary(coef, d, mask, bin_index):
    """Total and off-target motion, without calling autonomous motion noise."""
    frequencies = np.arange(1,101)/20
    band = (frequencies>=.15)&(frequencies<=3)
    off = band.copy(); off[bin_index]=False
    q = coef[:,list(CHANNELS).index('rate_rad_s')]
    return dict(low_q_rms_deg_s=float(np.sqrt(np.sum(abs(q[band])**2)/2)),
                off_target_low_q_rms_deg_s=float(np.sqrt(np.sum(abs(q[off])**2)/2)),
                roll_std_deg=float(np.std(d['roll_rad'][mask])*180/np.pi),
                iq_rms_A=float(np.sqrt(np.mean(d['iq_ma'][mask]**2))*.001),
                torque_rms_nm=float(np.sqrt(np.mean(d['torque_cmd_nm'][mask]**2))),
                mean_rpm=float(np.mean(d['wheel_rpm'][mask])))


def analyze(path, output=None):
    lines, d, quality, end = load_audited(path)
    dynamic_audit=None
    lqr_audit=None
    if 'lqr_flags' in d:
        from analyze_lqr import audit
        lqr_audit=audit(path)
        if not lqr_audit['passed']: raise ValueError('LQR recurrence/interface audit failed')
    if 'dynamic_flags' in d and any(x.startswith('# dynamic ') and 'mode=0' not in x.split() for x in lines):
        from analyze_dynamic_feedback import audit_arrays
        dynamic_audit=audit_arrays(lines,d)
    profiles = np.unique(d['ident_profile']).astype(int)
    if len(profiles) != 1: raise ValueError('Expected one profile')
    schedule = block_schedule(next(x for x in lines if x.startswith('# identify ')),
                              next(x for x in lines if x.startswith('# identify_wave ')), int(profiles[0]))
    stream = fields(next(x for x in lines if x.startswith('# identify_stream_v1 ')))
    if stream.get('divider') != '1' or stream.get('control_period_ms') != '2':
        raise ValueError('Expected 500 Hz control snapshots')
    run_ids = np.unique(d['run_id'][d['run_id'] > 0])
    if len(run_ids) != 1: raise ValueError('Expected one started run')
    run = d['run_id'] == run_ids[0]
    if d['ident_phase'][-1] != 5 or np.any(d['ident_reason'][run] != 0):
        raise ValueError('Identification did not complete normally')
    active = run & np.isin(d['ident_phase'], [2, 3, 4])
    t = d['ident_tick']*.002
    if (not np.all(np.diff(d['tick']) > 0) or
            not np.all(np.diff(d['ident_tick'][active]) > 0)):
        raise ValueError('Nonmonotonic control ticks')
    # Loss is permitted; sampled tick differences must still track the same ISR.
    ids = np.flatnonzero(active)
    if len(ids)<2 or not np.array_equal(np.diff(d['tick'][ids]), np.diff(d['ident_tick'][ids])):
        raise ValueError('Capture and identification clocks disagree')
    valid = active & (d['mode'] == 2) & (d['faults'] == 0) & ((d['flags'].astype(int) & 159) == 159)
    filter_info = fields(next(x for x in lines if x.startswith('# rate_filter ')))
    if filter_info.get('mode') in ('1', '2'):
        valid &= d['filter_valid'] == 1
    phase_expected = np.where(t < 10, 2, 4)
    for block in schedule['blocks']:
        if 'phase' in block:
            phase_expected[(t>=block['start_s'])&(t<block['end_s'])]=3
    if np.any(d['ident_phase'][active] != phase_expected[active]):
        raise ValueError('Recorded phase disagrees with declared block schedule')
    if abs(d['ident_tick'][run & (d['ident_phase']==5)][0]*.002 - schedule['end_s']) > .02:
        raise ValueError('Missing or incorrect terminal transition')
    expected = expected_wave(t, schedule)
    wave_error = float(np.max(abs(d['requested_nm'][active]-expected[active])))
    applied_error = float(np.max(abs(d['applied_nm'][active]-d['requested_nm'][active])))
    total_error = float(np.max(abs(d['torque_cmd_nm'][active]-d['base_nm'][active]-d['applied_nm'][active])))
    if wave_error > 2e-6 or applied_error > 1e-8 or total_error > 2e-6:
        raise ValueError('Waveform, applied injection or total command audit failed')
    result = dict(name=Path(path).stem, source=str(Path(path).resolve()), schedule=schedule,
                  quality=quality, end=end, bin_csv_source_equal=True,
                  tuning=fields(next(x for x in lines if x.startswith('# tuning '))),
                  rate_filter=filter_info, dynamic=dynamic_audit, lqr=lqr_audit, waveform_max_error_nm=wave_error,
                  requested_applied_error_nm=applied_error, total_sum_error_nm=total_error,
                  blocks=[], periods=[], fourier={})
    ys = np.column_stack([d[k]*scale for k, (scale, _) in CHANNELS.items()])
    bin_index = schedule['bin']-1
    for block in schedule['blocks']:
        mask = valid & (t>=block['start_s']) & (t<block['end_s'])
        wanted = int((block['end_s']-block['start_s'])*500)
        if mask.sum()<.99*wanted: raise ValueError('Too many missing/invalid samples in '+block['name'])
        summary = dict(**block, samples=int(mask.sum()), missing_or_invalid=int(wanted-mask.sum()),
                       metrics={k:stats(d[k][mask]*scale) for k,(scale,_) in CHANNELS.items()},
                       high_band=high_band(d,mask))
        if 'phase' not in block:
            coefficients = fourier_fit(t[mask], ys[mask])
            summary['background_tone_peak'] = {k:float(abs(coefficients[bin_index,j])) for j,k in enumerate(CHANNELS)}
            summary['motion'] = motion_summary(coefficients,d,mask,bin_index)
        result['blocks'].append(summary)
    coefs, untrended = [], []
    for start, phase, peak, block in zip(schedule['period_starts_s'], schedule['phase_by_period'],
                                       schedule['peak_nm_by_period'], schedule['block_by_period']):
        mask = valid & (t>=start) & (t<start+20)
        if mask.sum()<9900: raise ValueError('Too many missing/invalid samples in steady period')
        coefs.append(fourier_fit(t[mask],ys[mask]))
        untrended.append(fourier_fit(t[mask],ys[mask],trend=False))
        result['periods'].append(dict(start_s=start,end_s=start+20,phase=phase,tone_peak_nm=peak,
                                     block=block,samples=int(mask.sum()),
                                     motion=motion_summary(coefs[-1],d,mask,bin_index)))
    c, c0 = np.array(coefs), np.array(untrended)
    u = c[:,bin_index,0]
    peaks = np.array(schedule['peak_nm_by_period'])
    phases = np.array(schedule['phase_by_period'])
    if np.any(abs(abs(u)-peaks) > 2e-6): raise ValueError('Incorrect steady injection amplitude')
    result['input_peak_nm_by_period'] = abs(u).tolist()
    for j,k in enumerate(CHANNELS):
        y = c[:,bin_index,j]
        summary = phase_summary(y,u,phases)
        h = complex(summary['h_real'],summary['h_imag'])
        h0 = np.sum(c0[:,bin_index,j]*np.conj(c0[:,bin_index,0]))/np.sum(abs(c0[:,bin_index,0])**2)
        summary['trend_sensitivity_relative'] = float(abs(h0-h)/max(abs(h),1e-15))
        neighbors = np.sqrt(np.mean(abs(c[:,[bin_index-1,bin_index+1],j])**2,axis=1))
        summary['tone_to_adjacent_by_period'] = (abs(y)/np.maximum(neighbors,1e-15)).tolist()
        # Response-based amplitude is invariant to prescribed phase reversals.
        summary['phase_normalized_output_peak'] = float(abs(h)*np.mean(abs(u)))
        if schedule['profile']==21:
            summary['by_amplitude'] = {}
            for peak in (.006,.018):
                group = peaks==peak
                part = phase_summary(y[group],u[group],phases[group])
                part['period_starts_s'] = np.array(schedule['period_starts_s'])[group].tolist()
                part['phase_normalized_output_peak'] = part['gain_abs']*float(np.mean(abs(u[group])))
                part['tone_to_adjacent_by_period'] = (abs(y[group])/np.maximum(neighbors[group],1e-15)).tolist()
                summary['by_amplitude'][f'{peak:g}'] = part
            low,high = [summary['by_amplitude'][key] for key in ('0.006','0.018')]
            hl,hh = [complex(part['h_real'],part['h_imag']) for part in (low,high)]
            summary['high_over_low'] = dict(
                gain_ratio=float(abs(hh/hl)) if abs(hl)>1e-15 else None,
                phase_change_deg=float(np.angle(hh/hl,deg=True)) if abs(hl)>1e-15 else None,
                complex_difference_relative=float(abs(hh-hl)/abs(hl)) if abs(hl)>1e-15 else None)
        result['fourier'][k]=summary
    if schedule['profile']==21:
        result['motion_by_amplitude'] = {}
        for peak in (.006,.018):
            selected = [p['motion'] for p in result['periods'] if p['tone_peak_nm']==peak]
            result['motion_by_amplitude'][f'{peak:g}'] = {
                key:float(np.mean([p[key] for p in selected])) if key=='mean_rpm' else
                    float(np.sqrt(np.mean([p[key]**2 for p in selected]))) for key in selected[0]}
    result['caveats'] = [
        'Backgrounds are different times, may contain recovery; no subtraction or noise-only interpretation.',
        'A/B response is normalized by actual injection before averaging; no raw anti-phase cancellation.',
        'Four steady periods per amplitude, two per phase: scatter/consistency are descriptive, not confidence bounds.',
        'First 20 s of each tone block and final 2 s ramp-out excluded from steady estimates.',
        'Command-equivalent closed-loop response; no physical torque calibration or external-body-disturbance claim.',
        'Different phase blocks also differ in time and running point; reversed-order records help assess this confound.']
    if schedule['profile']==21:
        result['caveats'].append('Use by_amplitude as the primary result. The pooled complex estimate weights 18 mNm nine times as much per period as 6 mNm; it is not an amplitude comparison. Low amplitude brackets high amplitude but does not remove arbitrary drift.')
    if output is not None:
        output=Path(output); output.mkdir(parents=True,exist_ok=True)
        (output/(Path(path).stem+'_blocks.json')).write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
        fig,axes=plt.subplots(6,1,figsize=(13,12),sharex=True,layout='constrained')
        for ax,(k,(scale,label)) in zip(axes,CHANNELS.items()):
            ax.plot(t[active],d[k][active]*scale,lw=.5)
            for start in schedule['period_starts_s']: ax.axvspan(start,start+20,color='green',alpha=.10)
            for b in schedule['blocks']: ax.axvline(b['start_s'],color='gray',lw=.6)
            ax.set_ylabel(label);ax.grid(alpha=.2)
        axes[0].set_title(Path(path).stem+f" | green: {len(result['periods'])} steady periods; backgrounds retained separately")
        axes[-1].set_xlabel('Identification time (s)')
        fig.savefig(output/(Path(path).stem+'_blocks.png'),dpi=140);plt.close(fig)
        if schedule['profile']==21:
            fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
            q_summary=result['fourier']['rate_rad_s']
            all_h=np.array(q_summary['period_h_real'])+1j*np.array(q_summary['period_h_imag'])
            phase_center=float(np.angle(np.sum(all_h),deg=True))
            phase_offsets=np.angle(all_h*np.exp(-1j*np.deg2rad(phase_center)),deg=True)
            phase_span=max(2.,float(np.max(abs(phase_offsets)))*1.1)
            for peak,color in ((.006,'tab:blue'),(.018,'tab:orange')):
                part=result['fourier']['rate_rad_s']['by_amplitude'][f'{peak:g}']
                hs=np.array(part['period_h_real'])+1j*np.array(part['period_h_imag'])
                times=np.array(part['period_starts_s'])+10
                axes[0,0].plot(times,abs(hs),'o',color=color,label=f'{peak*1000:g} mNm')
                axes[0,0].axhline(part['gain_abs'],color=color,ls='--',alpha=.6)
                display_phase=phase_center+np.angle(hs*np.exp(-1j*np.deg2rad(phase_center)),deg=True)
                axes[0,1].plot(times,display_phase,'o',color=color,label=f'{peak*1000:g} mNm')
            axes[0,1].set_ylim(phase_center-phase_span,phase_center+phase_span)
            axes[0,1].ticklabel_format(axis='y',useOffset=False,style='plain')
            for key,label in (('low_q_rms_deg_s','Total 0.15-3 Hz'),('off_target_low_q_rms_deg_s','Off target')):
                axes[1,0].plot([p['start_s']+10 for p in result['periods']],
                               [p['motion'][key] for p in result['periods']],'.-',label=label)
            axes[1,1].plot([p['start_s']+10 for p in result['periods']],
                           [p['motion']['iq_rms_A'] for p in result['periods']],'.-',label='Measured Iq')
            for ax,title,unit in zip(axes.flat,['Normalized rate response','Response phase','Total and off-target motion','Measured current'],
                                    ['(deg/s)/Nm','deg','deg/s RMS','A RMS']):
                ax.set(title=title,ylabel=unit,xlabel='Identification time (s)');ax.grid(alpha=.25);ax.legend()
            fig.savefig(output/(Path(path).stem+'_amplitudes.png'),dpi=140);plt.close(fig)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',type=Path,nargs='+')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    records=[analyze(path,args.output) for path in args.files]
    (args.output/'phase_blocks_summary.json').write_text(json.dumps(records,indent=2,allow_nan=False),encoding='utf-8')
    for r in records:
        q=r['fourier']['rate_rad_s']
        if r['schedule']['profile']==21:
            for peak,part in q['by_amplitude'].items():
                scatter=part['relative_period_scatter']
                print(f"{r['name']}: {float(peak)*1000:g} mNm, q gain={part['gain_abs']:.5g} (deg/s)/Nm, scatter={scatter:.1%}" if scatter is not None else f"{r['name']}: {peak} Nm, zero mean response")
            print('18/6 mNm normalized response:',q['high_over_low'])
            continue
        print(f"{r['name']}: {r['schedule']['frequency_hz']} Hz, raw-q gain={q['gain_abs']:.5g} (deg/s)/Nm, "
              f"A/B relative difference={q['phase_group_difference_relative']:.1%}; inspect periods and backgrounds")


if __name__=='__main__': main()
