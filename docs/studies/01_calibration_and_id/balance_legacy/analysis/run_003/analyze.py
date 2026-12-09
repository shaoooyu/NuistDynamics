"""Reproduce run_003 trends without repairing rejected rows."""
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
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_debug import StreamAnalysis, StreamRowError

rows, rejected, parser = [], [], None
with contextlib.redirect_stdout(io.StringIO()) as messages:
    for number, raw in enumerate((OUT.parents[1] / 'raw/run_003.csv').read_text(encoding='utf-8-sig').splitlines(), 1):
        line = raw.strip()
        if line.startswith('# debug_stream_v1 '):
            parser = StreamAnalysis(line)
        elif not line or line.startswith(('# R ', '# E ', '# S ', '# F ', '# H ')):
            continue
        elif line == '# end':
            parser.finish(recover=True)
        elif parser:
            count = parser.count
            try:
                parser.feed(line)
            except StreamRowError as exc:
                parser.rejected += 1
                rejected.append(dict(line=number, reason=str(exc)))
            if parser.count > count:
                rows.append(dict(parser.previous, source_line=number))
(OUT/'validation.txt').write_text(messages.getvalue(), encoding='utf-8')
active = [r for r in rows if r['mode']==2 and r['flags']&128]
start = active[0]['ms']
def v(group, key):
    return np.array([r[key] for r in group], dtype=float)
def stats(x):
    return dict(mean=float(x.mean()), min=float(x.min()), max=float(x.max()), std=float(x.std()))
def describe(group):
    return dict(samples=len(group), start_s=(group[0]['ms']-start)/1000,
        end_s=(group[-1]['ms']-start)/1000,
        **{label:stats(v(group,key)*scale) for key,label,scale in
        [('roll_rad','roll_deg',180/np.pi),('roll_ref_rad','roll_ref_deg',180/np.pi),
         ('rate_rad_s','rate_deg_s',180/np.pi),('wheel_rpm','wheel_rpm',1),
         ('iq_cmd_ma','iq_cmd_a',.001),('iq_ma','iq_a',.001),('torque_cmd_nm','torque_cmd_nm',1)]})

cfg={k:float(x) for k,x in parser.config['tuning'].items()}
transitions=[rows[0]]+[b for a,b in zip(rows,rows[1:]) if b['mode']!=a['mode']]
t=(v(active,'ms')-start)/1000
rate_component=cfg['rate_kp']*v(active,'rate_rad_s')
angle_component=-cfg['rate_kp']*v(active,'rate_ref_rad_s')
reference_predicted=np.clip(cfg['upright_rad']-cfg['speed_kp']*(v(active,'wheel_rpm')*0.1047197551+v(active,'rate_rad_s')),
    -cfg['ref_limit_rad'],cfg['ref_limit_rad'])
# The reference uses feedback at control time; capture snapshots the driver afterward.
summary=dict(source='experiments/balance_legacy/raw/run_003.csv', configuration=parser.config, rejected=rejected,
    usable=len(rows), submitted=int(parser.footer['samples']), active=describe(active),
    transitions=[{k:r[k] for k in ['ms','mode','faults','source_line']} for r in transitions],
    faults=sorted(set(r['faults'] for r in active)),
    foc_status=sorted(set(r['foc_status'] for r in active)),
    torque_at_limit=int(np.sum(abs(v(active,'torque_cmd_nm'))>=cfg['rate_limit_nm']-1e-6)),
    speed_trim_at_limit=int(np.sum(abs(v(active,'roll_ref_rad')-cfg['upright_rad'])>=cfg['speed_limit_rad']-1e-6)),
    rate_ref_at_limit=int(np.sum(abs(v(active,'rate_ref_rad_s'))>=cfg['roll_limit_rad_s']-1e-6)),
    torque_equation_max_error=float(np.max(abs(v(active,'torque_cmd_nm')-np.clip(rate_component+angle_component,-cfg['rate_limit_nm'],cfg['rate_limit_nm'])))),
    bins=[describe(g) for sec in range(0,40,5) if (g:=[r for r in active if sec<=(r['ms']-start)/1000<sec+5])],
    spectral_checks=[])
for lo,hi in [(5,15),(15,25),(25,30),(30,35),(35,38)]:
    mask=(t>=lo)&(t<hi)
    tg=t[mask]
    if not np.allclose(np.diff(tg),.01,atol=1e-7):
        continue
    entry=dict(start_s=lo,end_s=hi,apparent_frequency_only=True)
    for key in ['roll_rad','rate_rad_s','iq_cmd_ma','wheel_rpm']:
        x=v(active,key)[mask]
        y=x-np.polyval(np.polyfit(tg,x,1),tg)
        magnitude=abs(np.fft.rfft(y*np.hanning(len(y))))
        freq=np.fft.rfftfreq(len(y),.01)
        entry[key]=dict(low_peak_hz=float(freq[np.where((freq>=.1)&(freq<3))[0][np.argmax(magnitude[(freq>=.1)&(freq<3)])]]),
            fast_peak_hz=float(freq[np.where((freq>=3)&(freq<45))[0][np.argmax(magnitude[(freq>=3)&(freq<45)])]]))
    entry['rate_torque_std']=float(rate_component[mask].std())
    entry['angle_torque_std']=float(angle_component[mask].std())
    summary['spectral_checks'].append(entry)
(OUT/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
print(json.dumps(summary,indent=2))

fig,axs=plt.subplots(4,1,figsize=(13,11),sharex=True,constrained_layout=True)
axs[0].plot(t,v(active,'roll_rad')*180/np.pi,label='Roll')
axs[0].plot(t,v(active,'roll_ref_rad')*180/np.pi,label='Reference')
axs[0].set_ylabel('Angle (deg)')
axs[1].plot(t,v(active,'wheel_rpm'),label='Wheel speed')
axs[1].set_ylabel('Wheel (rpm)')
axs[2].plot(t,v(active,'iq_cmd_ma')*.001,label='Command',lw=.9)
axs[2].plot(t,v(active,'iq_ma')*.001,label='Feedback',alpha=.7,lw=.8)
axs[2].set_ylabel('Iq (A)')
axs[3].plot(t,rate_component,label='Rate contribution',lw=.8)
axs[3].plot(t,angle_component,label='Angle/reference contribution',lw=.9)
axs[3].set_ylabel('Torque terms (Nm)')
axs[3].set_xlabel('Time since first BALANCE sample (s); hand support intervals unknown')
for ax in axs:
    ax.grid(alpha=.25); ax.legend(loc='upper left')
fig.suptitle('run_003: speed Kp=0.0001; speed limit=3 deg; torque limit=1.6 Nm\n'
             '100 Hz unfiltered decimation: fast oscillation frequency may be aliased')
fig.savefig(OUT/'balance_overview.png',dpi=150)
axs[3].set_xlim(36,37)
fig.savefig(OUT/'fast_detail.png',dpi=150)
plt.close(fig)
