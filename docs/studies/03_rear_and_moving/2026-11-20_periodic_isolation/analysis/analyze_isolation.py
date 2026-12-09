"""Read-only input audit; save derived evidence next to this script."""
import io
import json
from pathlib import Path
import struct
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent
SOURCE=HERE.parent
ROOT=HERE.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from moving_capture import MOTION,PERIODIC,LAYOUTS

def read(stem,suffix):
    d=pd.read_csv(SOURCE/(stem+suffix),comment='#')
    d['t_s']=(d.tick-1)*.002
    return d

results=[];configs=[];windows=[]
fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
for idx,run in enumerate(sorted(SOURCE.glob('*.run.json'))):
    stem=run.name.removesuffix('.run.json')
    config=json.loads((SOURCE/(stem+'.config.json')).read_text())
    cfg={x.split()[2].split('=')[0]:float(x.split()[2].split('=')[1]) for x in config['metadata'][1:]}
    configs.append(cfg)
    d=read(stem,'.csv');m=read(stem,'.motion.csv');p=read(stem,'.periodic.csv');e=read(stem,'.events.csv')
    q=json.loads((SOURCE/(stem+'.quality.json')).read_text())
    commands=[json.loads(x) for x in (SOURCE/(stem+'.commands.jsonl')).read_text().splitlines()]
    diag=[x['reply'] for x in commands if x['event']=='reply']
    on=False;edges=[]
    for row in e[e.event==1].itertuples():
        enabled=bool(row.b&8)
        if enabled!=on:edges.append(dict(t_s=row.t_s,tick=row.tick,ms=row.ms,enabled=enabled))
        on=enabled
    start=next(x for x in edges if x['enabled']);stop=next(x for x in edges if not x['enabled'])
    balance=d[d['mode']==2].copy()
    balance['periodic_residual_nm']=balance.torque_cmd_nm-balance.base_nm-balance.applied_nm
    faultwin=d[(d.tick>=start['tick'])&(d.tick<=stop['tick'])]
    fullwin=d[(d.t_s>=start['t_s']-.3)&(d.t_s<=stop['t_s']+.5)].copy()
    fullwin.insert(0,'run',stem);windows.append(fullwin)
    # Decode original CRC-validated frames, independently of CSV export.
    buf=io.BytesIO();decoder=CaptureDecoder(buf,moving=True);raw_m=[];raw_p=[]
    with (SOURCE/(stem+'.bin')).open('rb') as f:
        while chunk:=f.read(65536):
            for kind,payload in decoder.feed(chunk):
                if kind==MOTION:raw_m.append(LAYOUTS[kind].unpack(payload))
                if kind==PERIODIC:raw_p.append(LAYOUTS[kind].unpack(payload))
    replay=pd.read_csv(io.BytesIO(buf.getvalue()),comment='#')
    rb=replay[replay['mode']==2]
    actual=m[(m.t_s>=start['t_s'])&(m.t_s<=stop['t_s'])]
    steady=actual[actual.t_s>=start['t_s']+2]
    first_negative=m[(m.t_s>=start['t_s'])&(m.rear_actual_rpm < -5)]
    r=dict(stem=stem,mode=cfg['periodic.mode'],limit_nm=cfg['periodic.limit_nm'],
        first_ms=int(d.ms.iloc[0]),last_ms=int(d.ms.iloc[-1]),edges=edges,
        enabled_s=stop['t_s']-start['t_s'],main_samples=len(d),balance_samples=len(balance),
        loss_percent=100*q['sample_tick_gaps']/(len(d)+q['sample_tick_gaps']),crc_errors=q['crc_errors'],
        max_gap_ms=q['max_sample_gap_ms'],end=decoder.end,
        periodic_rows=len(p),ready_rows=int(((p['flags'].astype(int)&8)!=0).sum()),max_cycles=int(p.cycles.max()),
        phase_peak_rad=float(p.phase_rad.abs().max()),periodic_flags={str(k):int(v) for k,v in p['flags'].value_counts().items()},
        candidate_peak_nm=float(p.candidate_nm.abs().max()),applied_peak_nm=float(p.applied_nm.abs().max()),
        periodic_residual_peak_nm=float(balance.periodic_residual_nm.abs().max()),
        binary_main_samples=len(replay),binary_periodic_peak_nm=max(abs(x[7]) for x in raw_p),
        binary_residual_peak_nm=float((rb.torque_cmd_nm-rb.base_nm-rb.applied_nm).abs().max()),
        binary_motion_min_rpm=min(x[3] for x in raw_m),
        enabled_expected_ticks=stop['tick']-start['tick']+1,enabled_received_ticks=len(faultwin),
        enabled_missing_ticks=stop['tick']-start['tick']+1-len(faultwin),
        enabled_max_gap_ms=float(faultwin.tick.diff().max()*2),
        rear_min_rpm=float(m.rear_actual_rpm.min()),rear_max_rpm=float(m.rear_actual_rpm.max()),
        rear_first_below_minus5_s=None if first_negative.empty else float(first_negative.t_s.iloc[0]),
        steady_median_rpm=None if steady.empty else float(steady.rear_actual_rpm.median()),
        ready_first_s=None if not ((p['flags'].astype(int)&8)!=0).any() else float(p.loc[(p['flags'].astype(int)&8)!=0,'t_s'].iloc[0]),
        diagnostic_replies=diag,
        diagnostic_timeout=any(x['event']=='timeout' for x in commands))
    before=balance[(balance.t_s>=start['t_s']-2)&(balance.t_s<start['t_s'])]
    during=balance[(balance.t_s>=start['t_s'])&(balance.t_s<=stop['t_s'])]
    for name,section in [('before2s',before),('enabled',during)]:
        r[name]={col:dict(min=float(section[col].min()),max=float(section[col].max()),mean=float(section[col].mean()))
            for col in ['wheel_rpm','base_nm','iq_cmd_ma','iq_ma','roll_rad','rate_rad_s','vbus_mv']}
    r['work_max_ms']=decoder.end['work_max_cycles']/170000
    results.append(r)
    title=['SHADOW limit=0','ON limit=0','ON limit=0.03'][idx]
    for ax,zoom in zip(axes[idx],[False,True]):
        a=m if not zoom else m[(m.t_s>=start['t_s']-.3)&(m.t_s<=start['t_s']+1)]
        ax.plot(a.t_s-start['t_s'],a.rear_actual_rpm,'o-',ms=2,label='Rear feedback rpm')
        ax.plot(a.t_s-start['t_s'],a.rear_target_rpm,'--',label='Target rpm')
        ax.axvline(0,color='black',ls=':',label='Rear enabled')
        if not zoom or stop['t_s']-start['t_s']<=1:ax.axvline(stop['t_s']-start['t_s'],color='red',ls=':',label='Rear disabled')
        ax.set_title(title+(' / startup' if zoom else ' / full record'))
        ax.set_xlabel('Seconds from rear enabled');ax.set_ylabel('FOC shaft rpm');ax.legend(fontsize=8)
diff={k:[c[k] for c in configs] for k in configs[0] if len({c[k] for c in configs})>1}
(HERE/'evidence.json').write_text(json.dumps(dict(config_differences=diff,runs=results),indent=2,allow_nan=False)+'\n')
pd.DataFrame([{k:r[k] for k in ['stem','mode','limit_nm','enabled_s','ready_rows','max_cycles','applied_peak_nm',
    'periodic_residual_peak_nm','enabled_missing_ticks','rear_min_rpm','rear_max_rpm','loss_percent','work_max_ms']} for r in results]).to_csv(HERE/'summary.csv',index=False)
pd.concat(windows).to_csv(HERE/'enabled_windows.csv',index=False)
fig.savefig(HERE/'isolation_startup.png',dpi=150)
fig.savefig(HERE/'isolation_startup.svg')
print(json.dumps(dict(config_differences=diff,runs=results),indent=2))
