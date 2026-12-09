"""First hardware tests: BIN/CSV/config audits and load/removal analysis.
No firmware changes. Missing telemetry is counted, never interpreted as zero.
"""
from pathlib import Path
import sys,io,json,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
DATA=OUT.parents[1]
ROOT=OUT.parents[3]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from analyze_lqr import audit
from config_contract import ConfigMetadata
FILES={
    'shadow_light':'20261129_215416_328559_EQ2_shadow_hold_50fd72',
    'shadow_heavy':'20261129_215733_475317_EQ2_shadow_hold_aaa610',
    'on_baseline':'20261129_220034_361030_EQ2_W15_baseline_97b1ac',
    'on_heavy':'20261129_220611_640033_EQ2_W15_hold_ee8633',
}
DEG=180/np.pi

def parse(text):
    lines=text.splitlines();header=next(l for l in lines if l.startswith('tick,'))
    rows=[l for l in lines if l and l[0].isdigit()]
    a=np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',',ndmin=2)
    return dict(zip(header.split(','),a.T))

def load(label,stem):
    p=DATA/(stem+'.csv');cache=OUT/(label+'_arrays.npz');side=OUT/(label+'_eq.npz')
    meta=OUT/(label+'_audit.json')
    if cache.exists() and meta.exists():
        old=json.loads(meta.read_text(encoding='utf8'))
        if old['sha256']['.csv']==hashlib.sha256(p.read_bytes()).hexdigest():
            return dict(np.load(cache)),dict(np.load(side)),old
    main=io.BytesIO();eq=io.BytesIO();dec=CaptureDecoder(main,moving=True,equilibrium_file=eq)
    with p.with_suffix('.bin').open('rb') as f:
        while b:=f.read(65536):dec.feed(b)
    text=p.read_text(encoding='utf-8-sig');replay=main.getvalue().decode('ascii')
    def relevant(s):
        return [l for l in s.splitlines() if l and (l[0].isdigit() or l.startswith(('tick,','# identify','# config ','# cfg ','# lqr ','# dynamic ','# rate_filter ','# motor_config ','# tuning ')))]
    assert relevant(text)==relevant(replay),'Main CSV differs from binary'
    assert eq.getvalue().decode('ascii').splitlines()==p.with_suffix('.equilibrium.csv').read_text(encoding='utf8').splitlines(),'Sidecar differs from binary'
    d=parse(text);q=parse(eq.getvalue().decode('ascii'))
    cfg=ConfigMetadata()
    for line in text.splitlines():
        if line.startswith('#'):cfg.feed(line)
    qa=dec.quality();rec=audit(p)
    assert qa['metadata_complete'] and qa['normal_end'] and not qa['semantic_errors']
    assert rec['passed'],rec
    t=(d['tick']-d['tick'][0])*.002
    valid=(d['mode']==2)&(d['faults']==0)&((d['lqr_flags'].astype(int)&1)>0)
    record=dict(source=stem,sha256={s:hashlib.sha256(p.with_suffix(s).read_bytes()).hexdigest() for s in ['.csv','.bin','.equilibrium.csv']},
                quality=qa,config=cfg.values,config_id=cfg.header['id'],lqr_audit=rec,
                duration_s=float(t[-1]),balance_start_s=float(t[valid][0]),balance_end_s=float(t[valid][-1]),
                samples=len(t),missing_fraction=float(1-len(t)/(d['tick'][-1]-d['tick'][0]+1)),
                max_gap_ms=float(max(np.diff(d['tick']))*2),
                faults=np.unique(d['faults']).tolist(),modes=np.unique(d['mode']).tolist(),
                peak_rpm=float(max(abs(d['wheel_rpm'][valid]))),peak_torque_nm=float(max(abs(d['torque_cmd_nm'][valid]))),
                angle_range_deg=[float(min(d['observer_estimate_rad'][valid])*DEG),float(max(d['observer_estimate_rad'][valid])*DEG)],
                clipping_fraction=float(np.mean((d['lqr_flags'][valid].astype(int)&8)>0)))
    np.savez_compressed(cache,**d);np.savez_compressed(side,**q)
    meta.write_text(json.dumps(record,indent=2),encoding='utf8')
    return d,q,record

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    records=[]
    fig,axes=plt.subplots(5,4,figsize=(18,12),sharex='col',layout='constrained')
    for col,(label,stem) in enumerate(FILES.items()):
        d,q,r=load(label,stem);records.append(r)
        t=(d['tick']-d['tick'][0])*.002;tq=(q['tick']-d['tick'][0])*.002
        valid=(d['mode']==2)&(d['faults']==0);take=np.flatnonzero(valid)[::20]
        axes[0,col].plot(t[take],d['wheel_rpm'][take],lw=.8)
        axes[1,col].plot(t[take],d['observer_estimate_rad'][take]*DEG,lw=.8,label='observer angle')
        axes[1,col].plot(t[take],d['lqr_reference_rad'][take]*DEG,lw=.8,label='reference')
        eqok=(q['flags'].astype(int)&1)>0
        axes[2,col].plot(tq[eqok],q['beta_rad'][eqok]*DEG,lw=.8,label='beta')
        axes[2,col].plot(tq[eqok],(q['candidate_rad'][eqok])*DEG+r['config']['reference.trim_deg'],lw=.8,label='candidate+trim')
        axes[3,col].plot(t[take],d['rate_filtered_rad_s'][take]*DEG,lw=.7)
        axes[4,col].plot(t[take],d['torque_cmd_nm'][take],lw=.7)
        axes[0,col].set_title(label)
        for row,y in enumerate(['wheel rpm','angle / ref deg','estimated equilibrium deg','filtered gyro deg/s','command torque Nm']):
            axes[row,col].set_ylabel(y);axes[row,col].grid(alpha=.2)
        axes[4,col].set_xlabel('record time (s)');axes[1,col].legend(fontsize=7);axes[2,col].legend(fontsize=7)
        print(label,{k:r[k] for k in ['duration_s','balance_start_s','missing_fraction','max_gap_ms','peak_rpm','peak_torque_nm','angle_range_deg','clipping_fraction']},flush=True)
        print('config',r['config_id'],{k:r['config'][k] for k in ['equilibrium.mode','lqr.wheel_scale','reference.trim_deg','momentum.mode']},flush=True)
    fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
    (OUT/'records.json').write_text(json.dumps(records,indent=2),encoding='utf8')

if __name__=='__main__':main()
