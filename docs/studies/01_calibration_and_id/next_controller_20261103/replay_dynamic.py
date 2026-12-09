"""Offline shadow of DYN1 on observed paths; no claims of new closed-loop motion.

Missing ticks are not interpolated. Restart the lowpass on each contiguous valid
segment and discard 1 s (homogeneous state error factor < 8.1e-5).
"""
from pathlib import Path
import sys
import json
import importlib.util
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
spec=importlib.util.spec_from_file_location('baseline',ROOT/'experiments/2026-11-3_damping_baseline/analyze_comparison.py')
methods=importlib.util.module_from_spec(spec);spec.loader.exec_module(methods)


def main():
    design=json.loads((OUT/'results.json').read_text())
    c=next(x for x in design['candidates'] if x['name']=='DYN1_R105_R80_fc15')
    co=c['shelf_implementation'];b=co['lowpass_b'];a=co['lowpass_a']
    path=ROOT/'experiments/2026-11-3_joint_gain/raw/R85_V35.csv'
    _,d,_,_=load_audited(path)
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['filter_valid']==1)
    ids=np.flatnonzero(valid);t=(d['tick']-d['tick'][ids[0]])*.002
    parts=np.split(ids,np.flatnonzero((np.diff(d['tick'][ids])!=1)|(np.diff(ids)!=1))+1)
    qb=np.zeros(len(t));keep=np.zeros(len(t),dtype=bool)
    for part in parts:
        if not len(part):continue
        state=d['rate_filtered_rad_s'][part[0]]
        previous=state
        for idx in part:
            current=d['rate_filtered_rad_s'][idx]
            state=b*(current+previous)+a*state
            previous=current;qb[idx]=state
        keep[part[500:]]=True
    du=-.5*d['rate_filtered_rad_s']+2.5*qb
    shadow=d['base_nm']+du
    rows=[]
    for end in [140,200]:
        mask=valid&(t>=20)&(t<end);m=mask&keep
        actual=d['base_nm'][m];new=shadow[m]
        sd=dict(d);sd['torque_cmd_nm']=shadow
        actual_hf=methods.hf_metrics(d,m)
        shadow_hf=methods.hf_metrics(sd,m)
        rows.append(dict(window_s=[20,end],available_samples=int(mask.sum()),used_samples=int(m.sum()),
            used_fraction=float(m.sum()/mask.sum()),actual_rms_nm=rms(actual),shadow_rms_nm=rms(new),
            rms_ratio=rms(new)/rms(actual),increment_rms_nm=rms(du[m]),increment_peak_nm=float(max(abs(du[m]))),
            actual_peak_nm=float(max(abs(actual))),shadow_peak_nm=float(max(abs(new))),
            above_08nm_samples=int(sum(abs(new)>=.8)),above_16nm_samples=int(sum(abs(new)>=1.6)),
            high20_30_torque_ratio=shadow_hf['bands']['20-30']['rms']['torque_cmd_nm']/actual_hf['bands']['20-30']['rms']['torque_cmd_nm'],
            high20_200_torque_ratio=shadow_hf['bands']['20-200']['rms']['torque_cmd_nm']/actual_hf['bands']['20-200']['rms']['torque_cmd_nm']))
    out=dict(source=str(path),candidate=c['name'],coefficient_a=a,coefficient_b=b,
        warmup_s=1.,state_error_remaining_factor=a**500,windows=rows,
        scope='Recorded trajectory shadow: not a simulated new vehicle trajectory or predicted actual current.')
    (OUT/'shadow_replay.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(out,indent=2))


def rms(x):return float(np.sqrt(np.mean(x*x)))
if __name__=='__main__':main()
