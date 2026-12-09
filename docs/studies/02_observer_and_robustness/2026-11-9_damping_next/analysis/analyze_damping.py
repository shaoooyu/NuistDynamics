"""Rlow 14/15 push experiment: audit, fixed metrics, modal and state sensitivity.

Raw captures remain immutable. Reuses frozen event definitions and fit functions
from Nov 8; no force equality, calibrated mechanical inertia, or CI assumed.
"""
from pathlib import Path
import importlib.util
import json
import hashlib
import sys
import numpy as np
OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
EXP = OUT.parent
sys.path.insert(0, str(ROOT/'tools'))
sys.path.append(str(ROOT/'build/research_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import find_peaks
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
DEG = 180/np.pi


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    obj = importlib.util.module_from_spec(spec); spec.loader.exec_module(obj)
    return obj


def read(path): return json.loads(path.read_text(encoding='utf8'))
def span(x): return np.quantile(x, [0, .5, 1]).tolist()


ring = module('damping_ring', ROOT/'experiments/2026-11-8_kw_scan/analysis/analyze_ringdown.py')
hf = module('damping_hf', ROOT/'experiments/2026-11-6_CB_p21/analyze_cb.py')
follow = module('damping_match', ROOT/'experiments/2026-11-9_kw_scan/analysis/analyze_followup.py')


def main():
    paths = sorted(EXP.glob('*.csv')); rows = []; arrays = {}; all_windows = []
    reference_config = read(ROOT/'experiments/2026-11-9_kw_scan/analysis/results.json')[1]['config']
    fig, axes = plt.subplots(5, len(paths), figsize=(7*len(paths), 13), squeeze=False, layout='constrained')
    fitfig, fax = plt.subplots(2, len(paths), figsize=(7*len(paths), 8), squeeze=False, layout='constrained')
    for i, path in enumerate(paths):
        print('Auditing', path.name, flush=True)
        lines, d, quality, end = load_audited(path)
        meta = ConfigMetadata()
        for line in lines: meta.feed(line)
        assert meta.complete()
        assert all(s in lines for s in read(path.with_suffix('.config.json'))['metadata'])
        c = meta.values
        config_diff = {k: [reference_config[k], v] for k, v in c.items() if v != reference_config[k]}
        assert set(config_diff) <= {'dynamic.rate_low'}
        assert c['dynamic.rate_low'] in [14, 15]
        savedq = read(path.with_suffix('.quality.json'))
        for k in ['received_samples', 'mcu_dropped', 'crc_errors', 'unavailable_transmitted']:
            assert quality[k] == savedq[k]
        t = (d['ms']-d['ms'][0])*.001
        valid = (d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159)
        angle = d['observer_estimate_rad']*DEG; q = d['rate_filtered_rad_s']*DEG
        flags = d['dynamic_flags'].astype(int)
        continuous = np.r_[False, np.diff(d['tick'])==1]
        unclipped = valid&continuous&((flags&6)==0)
        omega = np.r_[d['wheel_rpm'][0], d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        b = (d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])+c['dynamic.w']/c['dynamic.k']*omega)*DEG
        b[~unclipped] = np.nan
        raw_u = c['dynamic.rate_high']*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+(c['dynamic.rate_low']-c['dynamic.rate_high'])*d['rate_slow_rad_s']
        uerr = float(max(abs(np.clip(raw_u[valid], -c['limit.torque_nm'], c['limit.torque_nm'])-d['base_nm'][valid])))
        expected_ref = np.clip(c['dynamic.k']/c['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad']), -c['limit.rate_ref_rad_s'], c['limit.rate_ref_rad_s'])
        referr = float(max(abs(expected_ref[valid]-d['dynamic_rate_ref_rad_s'][valid])))
        assert uerr < 1e-6 and referr < 1e-6
        step = np.r_[np.nan, np.diff(b)]; vstep = unclipped&np.r_[False, unclipped[:-1]]
        gate = (abs(q)>c['slow.rate_gate_deg_s'])|(abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*DEG>c['slow.angle_gate_deg'])|((flags&62)!=0)
        frozen = np.r_[False, gate[:-1]]&vstep
        freeze_error = float(max(abs(step[frozen]), default=0))
        assert freeze_error < 2e-7
        assert max(abs(step[vstep])) < c['slow.slew_deg_s']*.002+2e-7
        assert np.nanmax(abs(b)) <= c['slow.limit_deg']+1e-6
        peaks, _ = find_peaks(np.where(valid, abs(q), 0), height=.6, distance=5000, prominence=.4)
        peaks = peaks[t[peaks]>15]
        events = []
        for n, pk in enumerate(peaks, 1):
            anchor = float(t[pk]); tt = t-anchor; direction = float(np.sign(q[pk]))
            pre = valid&(tt>=-3)&(tt<-1); post = valid&(tt>=6)&(tt<10)
            ap = float(np.median(angle[pre])); at = float(np.median(angle[post])); qp = float(np.median(q[pre]))
            wp = float(np.median(d['wheel_rpm'][pre])); q0 = float(abs(q[pk]))
            first = valid&(tt>=-.5)&(tt<1); rev = valid&(tt>=.15)&(tt<4)
            event = valid&(tt>=-.5)&(tt<8)
            references = {}
            refs = dict(pre=np.full(len(t), ap), post=np.full(len(t), at), linear_bridge=ap+(at-ap)*np.clip((tt+2)/10, 0, 1))
            for key, ref in refs.items():
                a = angle-ref; peak = float(max(direction*a[first])); back = float(max(0, max(-direction*a[rev])))
                references[key] = dict(first_deg=peak, ratio=back/peak,
                    recovery_s=ring.settling(t, valid, (abs(a)<=.05)&(abs(q)<=.3), anchor))
            qrel = direction*(q-qp)
            gyro = dict(reverse_ratio=float(max(-qrel[valid&(tt>=.2)&(tt<1.4)])/q0),
                second_forward_ratio=float(max(qrel[valid&(tt>=1)&(tt<2.8)])/q0),
                recovery_s=ring.settling(t, valid, abs(q-qp)<=.3, anchor))
            fits = [ring.fit_mode(tt[valid], qrel[valid], start, stop, trend)
                for start, stop in [(.35,2.5),(.5,3),(.7,3.5)] for trend in [False, True]]
            primary = fits[3]
            excursion = float(max(abs(d['wheel_rpm'][event]-wp)))
            f = references['pre']['first_deg']
            e = dict(number=n, anchor_s=anchor, direction=direction, pre_roll_deg=ap, pre_rpm=wp,
                q_initial_deg_s=q0, first_deg=f, first_per_q_s=f/q0,
                reverse_ratio=references['pre']['ratio'], recovery_s=references['pre']['recovery_s'],
                wheel_excursion_rpm=excursion, wheel_per_initial_q=excursion/q0,
                peak_torque_nm=float(max(abs(d['torque_cmd_nm'][event]))),
                peak_abs_rpm=float(max(abs(d['wheel_rpm'][event]))),
                saturation_received_s=float(np.sum(abs(d['torque_cmd_nm'][event])>=1.599)*.002),
                iae_per_first_s=float(np.trapezoid(abs(angle[event]-ap), t[event])/f),
                pre_slow_deg=float(np.nanmedian(b[pre])), baseline_shift_deg=at-ap,
                references=references, gyro=gyro, primary_fit=primary, mode_fits=fits)
            events.append(e)
            show = valid&(tt>=0)&(tt<4)
            fax[0,i].plot(tt[show][::3], qrel[show][::3]/q0, label=str(n), lw=.8)
            fax[1,i].scatter([f['frequency_hz'] for f in fits], [f['sigma'] for f in fits], s=20, label=str(n))
        assert len(events) == 6, f'{path.name}: found {len(events)} events; review before proceeding'
        bg = valid&(t>20)
        for e in events: bg &= ~((t>=e['anchor_s']-4)&(t<e['anchor_s']+10))
        ids = np.flatnonzero(bg); segments = np.split(ids, np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
        nwin = 512; h = np.hanning(nwin); freq = np.fft.rfftfreq(nwin, .002)
        for seg in segments:
            for start in range(0, len(seg)-nwin+1, nwin):
                ix = seg[start:start+nwin]
                y = np.column_stack([d['rate_rad_s'][ix]*DEG, d['torque_cmd_nm'][ix], d['iq_ma'][ix]*.001])
                ps = abs(np.fft.rfft((y-y.mean(axis=0))*h[:,None],axis=0))**2/(500*sum(h*h)); ps[1:-1]*=2
                rms = np.sqrt(ps[(freq>=20)&(freq<=30)].sum(axis=0)*500/nwin)
                all_windows.append(dict(group=i, time_s=float(t[ix].mean()), rpm=float(np.mean(d['wheel_rpm'][ix])),
                    qf_rms=float(np.sqrt(np.mean(q[ix]**2))), rms=rms.tolist()))
        med = {key: float(np.median([8 if e[key] is None else e[key] for e in events])) for key in
            ['first_deg','first_per_q_s','reverse_ratio','recovery_s','q_initial_deg_s','wheel_excursion_rpm',
             'wheel_per_initial_q','peak_torque_nm','iae_per_first_s']}
        sensitivity = {key: span([np.median([e['mode_fits'][j][key] for e in events]) for j in range(6)])
            for key in ['frequency_hz','sigma','zeta']}
        label = f"Run{i+1}_K106_RL{c['dynamic.rate_low']:g}"
        row = dict(name=label, file=path.name, config=c, config_diff_from_previous_B=config_diff, quality=quality, end=end,
            duration_s=float(t[-1]), missing_pct=100*quality['unavailable_transmitted']/end['samples'], max_gap_ms=float(max(np.diff(d['ms']))),
            controller_residual_max_nm=uerr, rate_reference_residual_max_rad_s=referr,
            events=events, event_medians=med, recovery_censored_count=sum(e['recovery_s'] is None for e in events),
            mode_primary={key: span([e['primary_fit'][key] for e in events]) for key in ['frequency_hz','sigma','zeta','rmse_deg_s','r2']},
            mode_group_median_sensitivity=sensitivity,
            references={key:{metric:span([8 if e['references'][key][metric] is None else e['references'][key][metric] for e in events]) for metric in ['ratio','recovery_s']} for key in refs},
            gyro={key:span([8 if e['gyro'][key] is None else e['gyro'][key] for e in events]) for key in gyro},
            slow=dict(applied_deg=span(b[unclipped]), motion_gate_freeze_max_step_deg=freeze_error,
                pre_rpm_median=float(np.median([e['pre_rpm'] for e in events])),
                final20_rpm_median=float(np.median(d['wheel_rpm'][valid&(t>t[-1]-20)])),
                final20_slow_deg=float(np.nanmedian(b[valid&(t>t[-1]-20)]))),
            background=dict(hf={str(n):hf.hf(d,bg,n) for n in [512,1024]}, qf_rms_deg_s=float(np.sqrt(np.mean(q[bg]**2)))),
            hashes={ext:hashlib.sha256(path.with_suffix(ext).read_bytes()).hexdigest() for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']})
        rows.append(row)
        arrays.update({f'{i}_{key}': value for key,value in dict(d,t=t,valid=valid,bg=bg,slow_applied_deg=b).items()})
        ix = np.flatnonzero(valid&(t>20))[::5]
        for ax, y in zip(axes[:,i], [angle,q,d['wheel_rpm'],d['torque_cmd_nm'],b]):
            ax.plot(t[ix], y[ix], lw=.7); ax.grid(alpha=.2)
            for e in events: ax.axvline(e['anchor_s'], color='gray', alpha=.3)
        axes[0,i].set_title(label); axes[-1,i].set_xlabel('Seconds from first sample')
        fax[0,i].set_title(label); fax[0,i].set_xlabel('Seconds after initial rate peak'); fax[1,i].set_xlabel('Damped frequency (Hz)')
        for ax in fax[:,i]: ax.grid(alpha=.2); ax.legend(ncol=3, fontsize=8)
        print(json.dumps({k:row[k] for k in ['name','duration_s','missing_pct','max_gap_ms','controller_residual_max_nm','event_medians','mode_primary','mode_group_median_sensitivity','slow']}, indent=2), flush=True)
    for ax, label in zip(axes[:,0], ['Observer angle (deg)','LP8 rate (deg/s)','Wheel (rpm)','Nominal command (Nm)','Slow reference (deg)']): ax.set_ylabel(label)
    fax[0,0].set_ylabel('Rate / initial rate peak'); fax[1,0].set_ylabel('Decay rate (1/s)')
    fig.savefig(OUT/'overview.png', dpi=150); plt.close(fig)
    fitfig.savefig(OUT/'modal_comparison.png', dpi=150); plt.close(fitfig)
    matches = [dict(a=i,b=j,checks=[follow.matched(rows[i]['events'],rows[j]['events'],lim) for lim in [50,100,200,2000]])
        for i in range(len(rows)) for j in range(i+1,len(rows))]
    output = dict(records=rows, matches=matches, hf_windows=all_windows,
        context='User confirmed RL14 then RL15, six alternating same-point short pushes each, immediate release, no other contact or mechanical/observer change. First pushes measured near 91 s; no separate user-specified quiet duration.',
        uncertainty='All events retained. Sensitivity ranges are not confidence intervals; q matching is not equal applied force.')
    (OUT/'results.json').write_text(json.dumps(output, indent=2, allow_nan=False), encoding='utf8')
    np.savez_compressed(OUT/'audited_arrays.npz', **arrays)


if __name__ == '__main__': main()
