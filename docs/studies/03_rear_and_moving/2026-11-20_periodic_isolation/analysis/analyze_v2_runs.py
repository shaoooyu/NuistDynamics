"""Audit the two post-fix captures, including the full-rate owner counters."""
import io
import json
from pathlib import Path
import sys
import numpy as np
import pandas as pd
HERE=Path(__file__).resolve().parent
SOURCE=HERE.parent
sys.path.insert(0,str(HERE.parents[2]/'tools'))
from debug_binary import CaptureDecoder

def params(stem):
    c=json.loads((SOURCE/(stem+'.config.json')).read_text())
    return {x.split()[2].split('=')[0]:float(x.split()[2].split('=')[1]) for x in c['metadata'][1:]}

results=[]
old=params('20261120_100556_561869_P1_on_20_30_20_68165d')
for path in sorted(SOURCE.glob('20261120_104*.run.json')):
    stem=path.name.removesuffix('.run.json')
    data={key:pd.read_csv(SOURCE/(stem+suffix),comment='#') for key,suffix in
        [('main','.csv'),('motion','.motion.csv'),('periodic','.periodic.csv'),('events','.events.csv')]}
    d,m,p,e=[data[k] for k in ('main','motion','periodic','events')]
    config=params(stem)
    q=json.loads((SOURCE/(stem+'.quality.json')).read_text())
    replies=[json.loads(s) for s in (SOURCE/(stem+'.commands.jsonl')).read_text().splitlines()]
    diag={}
    for x in replies:
        if x['event']=='reply':diag.update(t.split('=',1) for t in x['reply'].split() if '=' in t)
    edges=[];enabled=False
    for row in e[e.event==1].itertuples():
        on=bool(row.b&8)
        if on!=enabled:edges.append(dict(ms=row.ms,t_s=(row.tick-1)*.002,enabled=on))
        enabled=on
    assert len(edges)==2 and edges[0]['enabled'] and not edges[1]['enabled']
    start,end=edges[0]['ms'],edges[1]['ms']
    moving=m[(m.ms>=start)&(m.ms<end)]
    steady=moving[moving.ms>=start+5000]
    balance=d[d['mode']==2].copy()
    balance['periodic_residual_nm']=balance.torque_cmd_nm-balance.base_nm-balance.applied_nm
    # Independently decode CRC-validated binary to ensure the actual sum and
    # counters are not artifacts of a CSV conversion.
    out=io.BytesIO();decoder=CaptureDecoder(out,moving=True)
    with (SOURCE/(stem+'.bin')).open('rb') as src:
        while chunk:=src.read(65536):decoder.feed(chunk)
    raw=pd.read_csv(io.BytesIO(out.getvalue()),comment='#')
    common=raw.merge(d,on='tick',suffixes=('_raw','_saved'))
    assert (common.ms_raw==common.ms_saved).all()
    assert np.allclose(common.torque_cmd_nm_raw,common.torque_cmd_nm_saved,rtol=0,atol=0,equal_nan=True)
    rb=raw[raw['mode']==2]
    residual=rb.torque_cmd_nm-rb.base_nm-rb.applied_nm
    r=dict(stem=stem,algorithm=q['moving']['periodic_algorithm'],mode=config['periodic.mode'],limit_nm=config['periodic.limit_nm'],
        config_changes_from_old_failure={k:[old[k],config[k]] for k in old if old[k]!=config[k]},
        edges=edges,enabled_s=(end-start)*.001,targets=list(map(float,moving.rear_target_rpm.unique())),
        foc_fault=int(diag['foc_fault']),stop_valid=int(diag['stop_valid']),bad=int(diag['bad']),can_errors=int(diag['can_errors']),
        audit={k:float(v) if k=='p_peak' else int(v) for k,v in diag.items() if k.startswith('p_')},
        full_rate_nonzero_time_s=int(diag['p_nz'])*.002,
        first_output_after_enable_s=(int(diag['p_first'])-start)*.001 if int(diag['p_nz']) else None,
        output_observation_span_s=(end-int(diag['p_first']))*.001 if int(diag['p_nz']) else 0,
        ready_rows=int(((p['flags']&8)!=0).sum()),max_cycles=int(p.cycles.max()),
        periodic_10hz_peak_nm=float(p.applied_nm.abs().max()),main_residual_peak_nm=float(balance.periodic_residual_nm.abs().max()),
        binary_residual_peak_nm=float(residual.abs().max()),
        received_main_nonzero_ticks=int((residual.abs()>1e-7).sum()),
        rear_enabled_min_rpm=float(moving.rear_actual_rpm.min()),rear_enabled_max_rpm=float(moving.rear_actual_rpm.max()),
        rear_steady_median_rpm=float(steady.rear_actual_rpm.median()),rear_steady_p05_rpm=float(steady.rear_actual_rpm.quantile(.05)),
        rear_steady_p95_rpm=float(steady.rear_actual_rpm.quantile(.95)),
        rear_negative_enabled_samples=int((moving.rear_actual_rpm<0).sum()),
        loss_percent=100*q['sample_tick_gaps']/(len(d)+q['sample_tick_gaps']),max_gap_ms=q['max_sample_gap_ms'],
        crc_errors=q['crc_errors'],mcu_dropped=q['mcu_dropped'],main_samples=len(d),
        binary_main_samples=len(raw),binary_replay_sample_delta=len(raw)-len(d),common_samples=len(common),
        overruns=decoder.end['overruns'],work_max_ms=decoder.end['work_max_cycles']/170000,
        main_faults=list(map(int,d.faults.unique())))
    results.append(r)
(HERE/'v2_runs_evidence.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
pd.DataFrame([{k:r[k] for k in ['stem','algorithm','limit_nm','enabled_s','foc_fault','full_rate_nonzero_time_s',
    'first_output_after_enable_s','main_residual_peak_nm','rear_steady_median_rpm','loss_percent']} for r in results]).to_csv(HERE/'v2_runs_summary.csv',index=False)
print(json.dumps(results,indent=2))
