"""Audit 2026-11-20 captures: motor faults, phase of operation, periodic admission.

All elapsed times are MCU capture tick times, not host reply times.
Original CSV and BIN files are left untouched.
"""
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
from moving_capture import MOTION, LAYOUTS


def read(path):
    return pd.read_csv(path,comment='#')


def time_column(df):
    df['t_s']=(df.tick-1)*.002
    return df


def fields(line):
    return dict(t.split('=',1) for t in line.split() if '=' in t)


def finite_json(value):
    if isinstance(value,dict): return {k:finite_json(v) for k,v in value.items()}
    if isinstance(value,list): return [finite_json(v) for v in value]
    if isinstance(value,float) and not np.isfinite(value): return None
    return value


def main():
    results=[]; summary=[]; windows=[]
    fig, axes=plt.subplots(3,2,figsize=(13,10),layout='constrained')
    active_index=0
    for runfile in sorted(SOURCE.glob('20261120*.run.json')):
        stem=runfile.name.removesuffix('.run.json')
        config=json.loads((SOURCE/(stem+'.config.json')).read_text())
        params={s.split()[2].split('=')[0]:float(s.split()[2].split('=')[1]) for s in config['metadata'][1:]}
        q=json.loads((SOURCE/(stem+'.quality.json')).read_text())
        m=time_column(read(SOURCE/(stem+'.motion.csv')))
        p=time_column(read(SOURCE/(stem+'.periodic.csv')))
        b=time_column(read(SOURCE/(stem+'.bias.csv')))
        e=time_column(read(SOURCE/(stem+'.events.csv')))
        d=time_column(read(SOURCE/(stem+'.csv')))
        commands=[json.loads(s) for s in (SOURCE/(stem+'.commands.jsonl')).read_text().splitlines() if s]
        diag=[fields(x['reply']) for x in commands if x['event']=='reply' and x['command']=='rear diag']
        # Recheck original framed transport and timing counters independently.
        decoder=CaptureDecoder(io.BytesIO(),moving=True)
        raw_motion=[]
        with (SOURCE/(stem+'.bin')).open('rb') as src:
            while data:=src.read(65536):
                for kind,payload in decoder.feed(data):
                    if kind==MOTION: raw_motion.append(LAYOUTS[MOTION].unpack(payload))
        end=decoder.end
        assert len(d)==q['received_samples']
        replay_delta=decoder.samples-q['received_samples']
        edges=[]
        for row in e[e.event==1].itertuples():
            target=struct.unpack('<f',struct.pack('<I',row.a))[0]
            edges.append(dict(t_s=row.t_s,ms=row.ms,target_rpm=target,enabled=bool(row.b&8),sequence=row.c))
        enabled=m[(m['flags'].astype(int)&8)!=0]
        ons=[]; previous=False
        for x in edges:
            if x['enabled'] and not previous: ons.append(x['t_s'])
            previous=x['enabled']
        offs=[]; previous=False
        for x in edges:
            if previous and not x['enabled']: offs.append(x['t_s'])
            previous=x['enabled']
        r=dict(stem=stem,periodic_mode=params['periodic.mode'],trim_deg=params['reference.trim_deg'],
            duration_s=float(d.t_s.max()),first_ms=int(d.ms.iloc[0]),last_ms=int(d.ms.iloc[-1]),
            main_samples=len(d),binary_replay_sample_delta=replay_delta,missing_ticks=q['sample_tick_gaps'],
            missing_pct=100*q['sample_tick_gaps']/(len(d)+q['sample_tick_gaps']),
            mcu_dropped=q['mcu_dropped'],crc_errors=q['crc_errors'],max_gap_ms=q['max_sample_gap_ms'],
            received_periodic=len(p),periodic_ready_samples=int(((p['flags'].astype(int)&8)!=0).sum()),
            candidate_max_nm=float(p.candidate_nm.abs().max()),applied_max_nm=float(p.applied_nm.abs().max()),
            max_cycles=int(p.cycles.max()),max_phase_rad=float(p.phase_rad.max()),
            periodic_flag_counts={str(k):int(v) for k,v in p['flags'].value_counts().items()},
            bias_flag_counts={str(k):int(v) for k,v in b['flags'].value_counts().items()},
            rear_enabled_motion_samples=len(enabled),enable_times=ons,disable_times=offs,rear_events=edges,
            rear_actual_min_rpm=float(m.rear_actual_rpm.min()),rear_actual_max_rpm=float(m.rear_actual_rpm.max()),
            rear_feedback_max_age_ms=int(m.rear_age_ms.max()),diagnostics=diag,
            main_faults=[int(v) for v in d.faults.unique()],
            end=end,work_max_ms=end['work_max_cycles']/170000,
            period_min_ms=end['period_min_cycles']/170000,period_max_ms=end['period_max_cycles']/170000,
            mode_intervals=[])
        balance=d[d['mode']==2]
        r['balance_duration_observed_s']=len(balance)*.002
        # Full-rate test of whether a periodic torque was added (rounding tolerance only).
        if len(balance):
            residual=balance.torque_cmd_nm-balance.base_nm-balance.applied_nm
            r['main_periodic_residual_peak_nm']=float(residual.abs().max())
        r['segments']=[]
        if offs:
            after=m[m.t_s>=offs[-1]+2].copy()
            high=after.rear_actual_rpm.abs()>100
            starts=high & ~high.shift(1,fill_value=False)
            r['post_fault_after_2s']=dict(n=len(after),duration_s=float(after.t_s.iloc[-1]-after.t_s.iloc[0]) if len(after) else 0,
                output_on_samples=int(((after['flags'].astype(int)&8)!=0).sum()),
                abs_over_100rpm_samples=int(high.sum()),abs_over_100rpm_runs=int(starts.sum()),
                min_rpm=float(after.rear_actual_rpm.min()),max_rpm=float(after.rear_actual_rpm.max()),
                last_over_100rpm_s=float(after.loc[high,'t_s'].max()),max_age_ms=int(after.rear_age_ms.max()))
            raw_after=[v for v in raw_motion if (v[0]-1)*.002>=offs[-1]+2]
            r['post_fault_after_2s']['crc_validated_bin_abs_over_100rpm_samples']=sum(abs(v[3])>100 for v in raw_after)
            assert r['post_fault_after_2s']['crc_validated_bin_abs_over_100rpm_samples']==int(high.sum())
        ready=p[(p['flags'].astype(int)&8)!=0]
        r['periodic_ready_range_s']=[] if ready.empty else [float(ready.t_s.min()),float(ready.t_s.max())]
        for i,start in enumerate(ons):
            stop=next((v for v in offs if v>start),float(d.t_s.max()))
            seg=m[(m.t_s>=start)&(m.t_s<stop)]
            r['segments'].append(dict(start_s=start,stop_s=stop,duration_s=stop-start,
                targets=sorted(float(x) for x in seg.rear_target_rpm.unique()),
                actual_min_rpm=float(seg.rear_actual_rpm.min()),actual_max_rpm=float(seg.rear_actual_rpm.max())))
            faultwin=m[(m.t_s>=stop-2)&(m.t_s<=stop+1)].copy()
            faultwin.insert(0,'run',stem);windows.append(faultwin)
        if len(enabled):
            for target in sorted(enabled.rear_target_rpm.unique()):
                seg=enabled[enabled.rear_target_rpm==target]
                first=seg.t_s.iloc[0]
                stable=seg[(seg.t_s>=first+2)&(seg.t_s<seg.t_s.iloc[-1]-1)]
                r.setdefault('tracking',[]).append(dict(target_rpm=float(target),n=len(stable),
                    median_rpm=float(stable.rear_actual_rpm.median()),
                    q05_rpm=float(stable.rear_actual_rpm.quantile(.05)),q95_rpm=float(stable.rear_actual_rpm.quantile(.95)),
                    negative_fraction=float((stable.rear_actual_rpm<0).mean()),
                    within_15pct_fraction=float((abs(stable.rear_actual_rpm-target)<=max(2,.15*abs(target))).mean())))
            ax1,ax2=axes[active_index]
            ax1.plot(m.t_s,m.rear_actual_rpm,lw=.8,label='rear feedback')
            ax1.plot(m.t_s,m.rear_target_rpm,lw=.8,label='target')
            ax1.set_title(stem[9:15]+' '+('shadow' if params['periodic.mode']==1 else 'on'))
            ax1.set_ylabel('FOC shaft rpm');ax1.set_xlabel('Capture time (s)');ax1.legend()
            stop=offs[-1]
            w=m[(m.t_s>=stop-2)&(m.t_s<=stop+1)]
            ax2.plot(w.t_s-stop,w.rear_actual_rpm,'o-',ms=3,label='rear feedback, 20 Hz')
            ax2.plot(w.t_s-stop,w.rear_target_rpm,'--',label='target')
            ax2.axvline(0,color='r',ls=':',label='enabled -> off')
            ax2.set_title('Last 2 s before output off');ax2.set_xlabel('Relative time (s)');ax2.legend()
            active_index+=1
        faults=sorted(set(int(x['foc_fault']) for x in diag if 'foc_fault' in x))
        summary.append(dict(run=stem[9:15],periodic='shadow' if params['periodic.mode']==1 else 'on',
            duration_s=r['duration_s'],enabled_intervals=len(ons),enabled_s=sum(x['duration_s'] for x in r['segments']),
            fault_codes=','.join(map(str,faults)),rear_min_rpm=r['rear_actual_min_rpm'],rear_max_rpm=r['rear_actual_max_rpm'],
            periodic_ready_samples=r['periodic_ready_samples'],periodic_applied_peak_nm=r['applied_max_nm'],
            main_periodic_residual_peak_nm=r.get('main_periodic_residual_peak_nm'),loss_pct=r['missing_pct'],crc=r['crc_errors']))
        results.append(r)
    results=finite_json(results)
    (HERE/'morning_runs_evidence.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    pd.DataFrame(summary).to_csv(HERE/'morning_runs_summary.csv',index=False)
    pd.concat(windows).to_csv(HERE/'morning_fault_windows.csv',index=False)
    fig.savefig(HERE/'morning_rear_faults.png',dpi=160)
    fig.savefig(HERE/'morning_rear_faults.svg')
    print(pd.DataFrame(summary).to_string(index=False))
    for r in results:
        print(r['stem'],json.dumps({k:r[k] for k in ['segments','tracking','periodic_flag_counts','work_max_ms','main_faults'] if k in r}))


if __name__=='__main__':main()
