"""Forensic recovery and analysis of Nov 8 hold-v2 pair; no fabricated BEGIN.

The ON BEGIN has invalid CRC. We explicitly decode only CRC-validated sample
frames under schema7, supported independently by ACK, the column header,
148-byte payload size, and the complete before-run config snapshot. The
original production decoder remains strict. Original files are never edited.
"""
from pathlib import Path
import csv
import hashlib
import io
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
BASE=OUT.parent
ROOT=BASE.parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import WireDecoder, SAMPLE, BEGIN, END, META, IDENT7_STRUCT, IDENT7_COLUMNS
from config_contract import ConfigMetadata

STEMS={
 'Shadow':'20261108_212448_557531_observer_v2_shadow_3979a8',
 'ON':'20261108_212651_354642_observer_v2_on_b27e0a',
}
DEG=180/np.pi
configs={}; datasets={}; result={}
for name,stem in STEMS.items():
    config=ConfigMetadata()
    for line in json.loads((BASE/(stem+'.config.json')).read_text())['metadata']: config.feed(line)
    assert config.complete() and len(config.values)==48
    configs[name]=config
    wire=WireDecoder(); raw=(BASE/(stem+'.bin')).read_bytes(); events=wire.feed(raw)
    metadata=[p.decode('ascii').strip() for k,p in events if k==META]
    headers=[s for s in metadata if s.startswith('tick,')]
    assert headers==[','.join(IDENT7_COLUMNS)]
    assert b'result=ok format=bin binary_protocol=3 frame_bytes=164 sample_schema=7' in raw[:150]
    received=ConfigMetadata()
    for line in metadata: received.feed(line)
    assert received.header==config.header
    for key,val in received.bits.items(): assert config.bits[key]==val
    missing_config=sorted(set(config.bits)-set(received.bits))
    rows=[]
    for kind,payload in events:
        if kind!=SAMPLE: continue
        assert len(payload)==148
        f=list(IDENT7_STRUCT.unpack(payload)); status=f[7]
        parts=[status&7,(status>>3)&7,(status>>6)&31,(status>>11)&31,
               (status>>16)&255,(status>>24)&127,(status>>31)&1]
        assert parts[0]<=4 and parts[1]<=6 and parts[2]<=13 and parts[3]<=22
        f=f[:7]+parts+f[8:]; f[23]*=2; f[24]*=2
        assert not int(f[37])&~127 and not int(f[46])&~8191
        rows.append(f)
    a=np.array(rows)
    assert np.isfinite(a).all()
    d={k:a[:,i] for i,k in enumerate(IDENT7_COLUMNS)}
    assert np.all(np.diff(d['tick'])>0)
    assert np.array_equal(np.diff(d['ms']),2*np.diff(d['tick']))
    t=(d['tick']-1)*.002
    begin_ok=any(k==BEGIN for k,p in events)
    end_ok=any(k==END for k,p in events)
    import struct
    end=next(struct.unpack('<12I',p) for k,p in events if k==END)
    assert d['tick'][-1]==end[2]
    quality=dict(original_begin_received=begin_ok,original_end_received=end_ok,
        end_reason=end[1],end_samples=end[2],decoded_samples=len(a),
        missing_samples=int(end[2]-len(a)),wire=wire.stats,
        missing_stream_config_fields=missing_config,
        matching_stream_config_fields=len(received.bits),
        assumed_schema=7 if not begin_ok else None,
        evidence=['intact ACK sample_schema=7','CRC-valid schema7 column header',
                  'all sample payloads 148 bytes','matching sidecar config header and available config field bits'],
        bin_sha256=hashlib.sha256(raw).hexdigest())
    if name=='Shadow':
        original=np.genfromtxt((s for s in (BASE/(stem+'.csv')).read_text().splitlines()
                               if s and not s.startswith('#')),delimiter=',',names=True)
        for key in IDENT7_COLUMNS:
            assert np.allclose(original[key],d[key],rtol=6e-9,atol=1e-9),key
    else:
        recovered=OUT/'recovered';recovered.mkdir(exist_ok=True)
        p=recovered/(stem+'_schema7_recovered.csv')
        with p.open('w',encoding='utf-8',newline='') as f:
            f.write('# FORENSIC RECOVERY: original BEGIN CRC failed; explicit schema7 assumption from ACK/header/size.\n')
            f.write('# Original stream is incomplete; no BEGIN or missing metadata has been fabricated.\n')
            f.write('# Configuration snapshot stays in original sidecar; available stream fields verified against it.\n')
            writer=csv.writer(f);writer.writerow(IDENT7_COLUMNS);writer.writerows(rows)
        (p.with_suffix('.recovery.json')).write_text(json.dumps(quality,indent=2),encoding='utf-8')
    flags=d['observer_flags'].astype(int)
    active=(d['mode']==2)&((flags&1)!=0)
    faults=np.flatnonzero(d['faults']!=0)
    fault_i=int(faults[0]) if len(faults) else None
    transitions=[]
    for i in np.r_[0,np.flatnonzero((np.diff(d['mode'])!=0)|(np.diff(d['faults'])!=0))+1]:
        transitions.append(dict(t_s=float(t[i]),mode=int(d['mode'][i]),faults=int(d['faults'][i])))
    def stats(mask):
        out={'samples':int(mask.sum())}
        for k,scale in [('roll_rad',DEG),('observer_estimate_rad',DEG),('rate_rad_s',DEG),
                         ('wheel_rpm',1),('torque_cmd_nm',1)]:
            x=d[k][mask]*scale
            out[k]=dict(mean=float(x.mean()),std=float(x.std()),rms=float(np.sqrt(np.mean(x*x))),
                        abs_p95=float(np.quantile(abs(x),.95)),abs_max=float(max(abs(x))))
        out['flags']={str(bit):int(np.count_nonzero(flags[mask]&bit)) for bit in [64,128,256,1024,2048,4096]}
        return out
    common=active&(t>=10)&(t<33.546)
    steady=active&(t>=10)
    steps=steady[1:]&steady[:-1]&(np.diff(d['tick'])==1)
    jump_stats={}
    for k,scale in [('roll_rad',DEG),('observer_estimate_rad',DEG),('torque_cmd_nm',1)]:
        x=abs(np.diff(d[k]))[steps]*scale
        jump_stats[k]=dict(max=float(max(x)),p99=float(np.quantile(x,.99)))
    # Dynamic formula can be checked even with slow ON: logged reference
    # contains the actual previous slow-reference state.
    angle=d['roll_rad'] if name=='Shadow' else d['observer_estimate_rad']
    ref=d['dynamic_roll_ref_rad']; k=config.values['dynamic.k']
    high=config.values['dynamic.rate_high'];low=config.values['dynamic.rate_low']
    candidate=high*d['rate_filtered_rad_s']+k*(angle-ref)+(low-high)*d['rate_slow_rad_s']
    error=max(abs(np.clip(candidate[steady],-1.6,1.6)-d['torque_cmd_nm'][steady]))
    assert error<1e-5
    # Inference only: slow state is not directly available in schema7.
    # Encoder snapshot may update across capture/control. Reconstruct wheel
    # used by the controller from its same-tick unsaturated nominal P reference.
    assert config.values['pid.speed.ki']==config.values['pid.speed.kd']==0
    trim=config.values['reference.trim_deg']/DEG
    wheel=(trim-d['nominal_roll_ref_rad'])/config.values['pid.speed.kp']
    inferred_slow=(ref-trim+config.values['dynamic.w']/k*wheel)*DEG
    assert max(abs(inferred_slow[active]))<=config.values['slow.limit_deg']+1e-5
    output=dict(quality=quality,transitions=transitions,common_10s_to_fault=stats(common),
        all_prefault_from_10s=stats(steady),jump_stats=jump_stats,
        control_reconstruction_error_nm=float(error),
        inferred_slow_deg_range=[float(min(inferred_slow[steady])),float(max(inferred_slow[steady]))],
        control_overruns=end[8],work_max_us=end[7]/170,
        fault=None)
    if fault_i is not None:
        i=fault_i
        j=i-1
        while j>0 and d['roll_rad'][j-1]==d['roll_rad'][i] and d['mode'][j-1]==2:j-=1
        delta=(d['observer_estimate_rad']-d['roll_rad'])*DEG
        # Replay exactly the v2 timeout state from logged innovation and estimate.
        # First boundary/fault neighborhood have no lost samples. Else use
        # timestamp increments and state the gap assumption in output.
        timer=0.; armed_at=None; reconstructed_cross=None
        for n in np.flatnonzero(active | (np.arange(len(t))==i)):
            if n>i: break
            dt=.002 if n==0 else (t[n]-t[n-1])
            if ((flags[n]&1024 and abs(d['observer_innovation_rad'][n])*DEG<=.5) or abs(delta[n])<=.02):
                timer=0.;armed_at=None
            else:
                if armed_at is None:armed_at=float(t[n])
                timer+=dt
            if timer>=8-1e-8:
                reconstructed_cross=float(t[n]);break
        output['fault']=dict(t_s=float(t[i]),ms=int(d['ms'][i]),tick=int(d['tick'][i]),
            flags=int(flags[i]),faults=int(d['faults'][i]),
            active_duration_s=float(t[i]-t[np.flatnonzero(active)[0]]),
            raw_deg=float(d['roll_rad'][i]*DEG),estimate_deg=float(d['observer_estimate_rad'][i]*DEG),
            delta_deg=float(delta[i]),gyro_deg_s=float(d['rate_rad_s'][i]*DEG),
            wheel_rpm=float(d['wheel_rpm'][i]),torque_before_nm=float(d['torque_cmd_nm'][i-1]),
            torque_after_nm=float(d['torque_cmd_nm'][i]),
            hold_start_s=float(t[j]),hold_to_fault_s=float(t[i]-t[j]),
            hold_gyro_integral_deg=float(np.trapezoid(d['rate_rad_s'][j:i+1],t[j:i+1])*DEG),
            timeout_started_s=armed_at,timeout_reconstructed_fault_s=reconstructed_cross,
            timeout_gap_assumption='use MCU elapsed time between samples; flags in missing ticks unknown',
            missing_samples_in_timeout=int(np.sum(np.diff(d['tick'][(t>=armed_at)&(t<=t[i])])-1)),
            slow_inferred_before_deg=float(inferred_slow[i-1]),
            first_10s_before=stats(active&(t>=t[i]-10)&(t<t[i])))
        # Save actual fault neighborhood, without combining it with startup.
        p=OUT/'fault_neighborhood.csv'
        with p.open('w',newline='',encoding='utf-8') as f:
            w=csv.writer(f);w.writerow(['t_s']+IDENT7_COLUMNS)
            for n in np.flatnonzero((t>=t[i]-.1)&(t<=t[i]+.1)):w.writerow([t[n]]+a[n].tolist())
    result[name]=output;datasets[name]=(d,t,active,inferred_slow)

result['config_diff']={k:[configs['Shadow'].values[k],configs['ON'].values[k]]
    for k in configs['Shadow'].bits if configs['Shadow'].bits[k]!=configs['ON'].bits[k]}
assert list(result['config_diff'])==['observer.mode']
(OUT/'pair_metrics.json').write_text(json.dumps(result,indent=2),encoding='utf-8')

fig,axes=plt.subplots(4,2,figsize=(14,11),sharex='col',sharey='row',layout='constrained')
for c,name in enumerate(STEMS):
    d,t,active,slow=datasets[name]; m=t>=10
    # Show fault marker and short post-fault period without treating held
    # observer diagnostics after shutdown as live angle measurements.
    axes[0,c].plot(t[m],d['roll_rad'][m]*DEG,label='raw',lw=.8)
    axes[0,c].plot(t[active&m],d['observer_estimate_rad'][active&m]*DEG,label='observer',lw=.8)
    axes[1,c].plot(t[m],d['rate_rad_s'][m]*DEG,lw=.6)
    axes[2,c].plot(t[m],d['torque_cmd_nm'][m],lw=.8)
    axes[3,c].plot(t[m],d['wheel_rpm'][m],lw=.8)
    for ax in axes[:,c]:
        ax.set_xlim(10,35); ax.grid(alpha=.25)
        if name=='ON':ax.axvline(result[name]['fault']['t_s'],color='r',ls='--',label='CONTROL fault')
    axes[0,c].set_title(name+' (slow reference ON)');axes[0,c].legend()
    axes[3,c].set_xlabel('Seconds since recording start')
for ax,label in zip(axes[:,0],['Angle (deg)','Gyro (deg/s)','Command torque (N m)','Wheel (rpm)']):ax.set_ylabel(label)
fig.savefig(OUT/'v2_common_window.png',dpi=150);plt.close(fig)

d,t,active,slow=datasets['ON'];f=result['ON']['fault'];m=(t>=10)&(t<=f['t_s'])
fig,ax=plt.subplots(4,1,figsize=(12,10),sharex=True,layout='constrained')
ax[0].plot(t[m],d['roll_rad'][m]*DEG,label='raw')
ax[0].plot(t[m],d['observer_estimate_rad'][m]*DEG,label='observer')
ax[0].legend();ax[0].set_ylabel('Angle (deg)')
delta=(d['observer_estimate_rad']-d['roll_rad'])*DEG
ax[1].plot(t[m],delta[m]);ax[1].axhline(-.02,color='k',ls=':',label='-0.02 deg timeout gate')
ax[1].axvspan(f['timeout_started_s'],f['t_s'],alpha=.15,color='r',label='8 s timer');ax[1].legend();ax[1].set_ylabel('Estimate - raw (deg)')
ax[2].plot(t[m],d['torque_cmd_nm'][m]);ax[2].set_ylabel('Command torque (N m)')
ax[3].plot(t[m],d['wheel_rpm'][m],label='wheel rpm');ax[3].set_ylabel('Wheel (rpm)')
for a in ax:a.grid(alpha=.25);a.axvline(f['t_s'],color='r',ls='--');a.set_xlim(10,34)
ax[3].set_xlabel('Seconds since recording start')
fig.savefig(OUT/'v2_timeout.png',dpi=150);plt.close(fig)
print(json.dumps(result,indent=2))
