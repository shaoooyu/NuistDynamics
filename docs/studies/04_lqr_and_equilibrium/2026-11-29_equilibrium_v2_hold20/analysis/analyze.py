"""Hold20 audit and metrics. Raw files remain untouched; no end-frame assumption."""
from pathlib import Path
import sys, io, json, hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
DATA=OUT.parent
ROOT=OUT.parents[2]
PREV=ROOT/'experiments/2026-11-29_equilibrium_v2/analysis/first_hardware'
sys.path.insert(0,str(PREV))
import analyze as old
from metrics import event, recover

STEM='20261129_223055_120960_EQ2_W15_hold20_b352e3'
# First placement is a multi-stage contact (~51.1 to 53 s), not an ideal step.
EVENTS=[(51.08,71.96),(111.36,132.76)]

def terminal(d,q,start,end):
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002
    lo=end-8.5;hi=end-.5
    s=(t>=lo)&(t<hi);sq=(te>=lo)&(te<hi)
    w=d['wheel_rpm'][s];tt=t[s]
    slope=float(np.polyfit(tt-lo,w,1)[0])
    # Interpolation cross-check for uneven sample timing, not reconstructed peaks.
    grid=np.arange(lo,hi,.02);wg=np.interp(grid,t,d['wheel_rpm'])
    eqf=q['flags'][sq].astype(int)
    return dict(window_s=[lo,hi],mean_rpm=float(np.mean(w)),std_rpm=float(np.std(w)),
        abs_rpm_p95=float(np.quantile(abs(w),.95)),slope_rpm_s=slope,
        slope_50hz_crosscheck_rpm_s=float(np.polyfit(grid-lo,wg,1)[0]),
        track_rms_deg=float(np.sqrt(np.mean((d['observer_estimate_rad'][s]-d['lqr_reference_rad'][s])**2))*180/np.pi),
        beta_mean_deg=float(np.mean(q['beta_rad'][sq])*180/np.pi),
        reference_mean_deg=float(np.mean(d['lqr_reference_rad'][s])*180/np.pi),
        residual_mean_deg=float(np.mean(q['residual_rad'][sq])*180/np.pi),
        residual_start_end_deg=[float(q['residual_rad'][sq][k]*180/np.pi) for k in [0,-1]],
        residual_slope_deg_s=float(np.polyfit(te[sq]-lo,q['residual_rad'][sq]*180/np.pi,1)[0]),
        beta_slope_deg_s=float(np.polyfit(te[sq]-lo,q['beta_rad'][sq]*180/np.pi,1)[0]),
        wheel_lp_mean_rpm=float(np.mean(q['wheel_lp_rad_s'][sq])*30/np.pi),
        frozen_input_residual_equilibrium_deg=float(-4.4e-6/.1*np.mean(q['wheel_lp_rad_s'][sq])*180/np.pi),
        residual_held_fraction=float(np.mean((eqf&16384)>0)),
        screening_pass=bool(np.quantile(abs(w),.95)<=150 and abs(slope)<=10))

def calculate(d,q,r):
    t=(d['tick']-d['tick'][0])*.002;te=(q['tick']-d['tick'][0])*.002;deg=180/np.pi
    events=[]
    for j,(start,end) in enumerate(EVENTS):
        stop=EVENTS[j+1][0]-1 if j==0 else t[-1]-1
        e=event(d,q,r,start,end,stop);e['terminal8']=terminal(d,q,start,end)
        sensitivity=[terminal(d,q,start,end+de) for de in [-.3,0,.3]]
        e['terminal_boundary_sensitivity']={k:[min(v[k] for v in sensitivity),max(v[k] for v in sensitivity)]
             for k in ['mean_rpm','abs_rpm_p95','slope_rpm_s']}
        e['recovery_boundary_sensitivity_s']=[recover(t,(abs(d['wheel_rpm'])<=100)&(abs(d['rate_filtered_rad_s'])*deg<=.3)&(abs(d['observer_estimate_rad']-d['lqr_reference_rad'])*deg<=.05),end+de,stop) for de in [-.3,0,.3]]
        whole=(t>=start)&(t<end+15);es=(te>=start)&(te<end+15)
        eqf=q['flags'][es].astype(int)
        e['eq_guard_event_fraction']=float(np.mean((eqf&32768)>0))
        e['eq_slew_event_fraction']=float(np.mean((eqf&1024)>0))
        e['eq_range_event_fraction']=float(np.mean((eqf&512)>0))
        e['reference_offset_peak_deg']=float(max(abs(d['slow_applied_rad'][whole]))*deg)
        e['torque_limit_utilization']=e['torque_peak_nm']/1.6
        post=(te>=end+20)&(te<min(stop,end+30))
        e['post_beta_deg']=float(np.median(q['beta_rad'][post])*deg)
        events.append(e)
    s=(t>=25)&(t<45)
    base=dict(window_s=[25,45],mean_rpm=float(np.mean(d['wheel_rpm'][s])),std_rpm=float(np.std(d['wheel_rpm'][s])),track_rms_deg=float(np.sqrt(np.mean((d['observer_estimate_rad'][s]-d['lqr_reference_rad'][s])**2))*deg))
    result=dict(events=events,baseline=base,boundary_uncertainty_s=.3)
    (OUT/'metrics.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    fig,ax=plt.subplots(3,2,figsize=(13,9),layout='constrained')
    for j,e in enumerate(events):
        start,end=EVENTS[j];s=np.flatnonzero((t>=start-3)&(t<end+20))[::8];rel=t[s]-start
        ys=[d['wheel_rpm'][s],d['observer_estimate_rad'][s]*deg,d['torque_cmd_nm'][s]]
        for k,y in enumerate(ys):
            ax[k,j].plot(rel,y,lw=1);ax[k,j].axvline(end-start,color='gray',ls=':');ax[k,j].grid(alpha=.2)
            ax[k,j].axvspan(end-start-8.5,end-start-.5,alpha=.12,color='green')
        ax[1,j].plot(rel,d['lqr_reference_rad'][s]*deg,label='reference');ax[1,j].legend()
        ax[0,j].set_title(f'Placement {j+1}; green = terminal 8 s')
        for level in [-100,100]:ax[0,j].axhline(level,color='gray',ls=':',lw=.8)
        ax[2,j].set_xlabel('Time from first contact (s)')
    for row,label in enumerate(['Wheel rpm','Angle / reference deg','Torque command Nm']):
        for j in range(2):ax[row,j].set_ylabel(label)
    fig.savefig(OUT/'events.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2))

def load():
    p=DATA/(STEM+'.csv')
    hashes={s:hashlib.sha256(p.with_suffix(s).read_bytes()).hexdigest() for s in ['.csv','.bin','.equilibrium.csv']}
    cache=OUT/'audit.json'
    if cache.exists():
        r=json.loads(cache.read_text(encoding='utf8'))
        if r['sha256']==hashes:
            return dict(np.load(OUT/'main.npz')),dict(np.load(OUT/'eq.npz')),r
    main=io.BytesIO();eq=io.BytesIO()
    decoder=old.CaptureDecoder(main,moving=True,equilibrium_file=eq)
    with p.with_suffix('.bin').open('rb') as f:
        while b:=f.read(65536):decoder.feed(b)
    src=p.read_text(encoding='utf-8-sig')
    def relevant(s):
        return [l for l in s.splitlines() if l and (l[0].isdigit() or l.startswith(('tick,','# identify','# config ','# cfg ','# lqr ','# dynamic ','# rate_filter ','# motor_config ','# tuning ')))]
    assert relevant(src)==relevant(main.getvalue().decode('ascii'))
    assert eq.getvalue().decode('ascii').splitlines()==p.with_suffix('.equilibrium.csv').read_text(encoding='utf8').splitlines()
    cfg=old.ConfigMetadata()
    for l in src.splitlines():
        if l.startswith('#'):cfg.feed(l)
    qa=decoder.quality();lr=old.audit(p)
    assert qa['metadata_complete'] and not qa['semantic_errors'] and lr['passed']
    d=old.parse(src);q=old.parse(eq.getvalue().decode('ascii'))
    previous=json.loads((PREV/'on_heavy_audit.json').read_text())['config']
    r=dict(source=STEM,sha256=hashes,quality=qa,lqr_audit=lr,config=cfg.values,
           config_changes={k:[previous.get(k),cfg.values.get(k)] for k in set(previous)|set(cfg.values) if previous.get(k)!=cfg.values.get(k)},
           duration_s=float((d['tick'][-1]-d['tick'][0])*.002),
           missing_fraction=float(1-len(d['tick'])/(d['tick'][-1]-d['tick'][0]+1)),
           balance_start_s=float((d['tick'][d['mode']==2][0]-d['tick'][0])*.002),
           faults=np.unique(d['faults']).tolist(),
           clipping_fraction=float(np.mean((d['lqr_flags'][d['mode']==2].astype(int)&8)>0)))
    np.savez_compressed(OUT/'main.npz',**d);np.savez_compressed(OUT/'eq.npz',**q)
    cache.write_text(json.dumps(r,indent=2),encoding='utf8')
    return d,q,r

def main():
    d,q,r=load(); t=(d['tick']-d['tick'][0])*.002; te=(q['tick']-d['tick'][0])*.002
    deg=180/np.pi
    fig,ax=plt.subplots(5,1,figsize=(13,12),sharex=True,layout='constrained')
    s=np.flatnonzero(d['mode']==2)[::10]; se=(q['flags'].astype(int)&1)>0
    ax[0].plot(t[s],d['wheel_rpm'][s]);ax[0].axhline(100,color='gray',ls=':');ax[0].axhline(-100,color='gray',ls=':')
    ax[1].plot(t[s],d['observer_estimate_rad'][s]*deg,label='angle')
    ax[1].plot(t[s],d['lqr_reference_rad'][s]*deg,label='reference');ax[1].legend()
    ax[2].plot(te[se],q['beta_rad'][se]*deg,label='beta')
    ax[2].plot(te[se],q['residual_rad'][se]*deg,label='residual');ax[2].legend()
    ax[3].plot(t[s],d['rate_filtered_rad_s'][s]*deg)
    ax[4].plot(t[s],d['torque_cmd_nm'][s])
    for a,y in zip(ax,['Wheel rpm','Angle / reference deg','Beta / residual deg','Rate deg/s','Torque command Nm']):
        a.set_ylabel(y);a.grid(alpha=.2)
    ax[-1].set_xlabel('Record time (s)')
    fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
    print({k:r[k] for k in ['duration_s','balance_start_s','missing_fraction','faults','clipping_fraction','config_changes']})
    print('normal_end',r['quality']['normal_end'],'maxgap',r['quality']['max_sample_gap_ms'])
    calculate(d,q,r)

if __name__=='__main__':main()
