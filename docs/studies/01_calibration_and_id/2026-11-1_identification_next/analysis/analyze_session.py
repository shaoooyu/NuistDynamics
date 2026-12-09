"""Profile 3 audit; compare observed samples with previous pulse experiment."""
from pathlib import Path
import io
import json
import re
import sys
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--name',default='profile_003')
args=parser.parse_args()
path=OUT.parent/'raw'/f'{args.name}.csv'
if args.name!='profile_003': OUT=OUT/args.name
OUT.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder

lines=path.read_text(encoding='utf-8-sig').splitlines()
header=next(x for x in lines if x.startswith('tick,'))
rows=[x for x in lines if x and x[0].isdigit()]
a=np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',')
d=dict(zip(header.split(','),a.T))
tuning={k:float(v) for k,v in re.findall(r'(\w+)=([^ ]+)',next(x for x in lines if x.startswith('# tuning ')))}
sink=io.BytesIO(); decoder=CaptureDecoder(sink)
with path.with_suffix('.bin').open('rb') as f:
    while block:=f.read(65536):decoder.feed(block)
assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]==rows
quality=decoder.quality()
valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['run_id']==9003)
t=d['ident_tick']*.002
active=valid&np.isin(d['ident_phase'],[2,3,4])
baseline=valid&(d['ident_phase']==2)
channels={'roll_rad':(180/np.pi,'Roll (deg)'), 'rate_rad_s':(180/np.pi,'Rate (deg/s)'),
          'wheel_rpm':(1,'Wheel speed (rpm)'), 'torque_cmd_nm':(1,'Total command (Nm)'), 'iq_ma':(.001,'Measured Iq (A)')}
def stats(x):
    return dict(mean=float(np.mean(x)),std=float(np.std(x)),rms=float(np.sqrt(np.mean(x*x))),min=float(np.min(x)),max=float(np.max(x)))
result=dict(source=str(path.relative_to(ROOT)),tuning=tuning,quality=quality,end=decoder.end,
            baseline={k:stats(d[k][baseline]*scale) for k,(scale,_) in channels.items()},
            active={k:stats(d[k][active]*scale) for k,(scale,_) in channels.items()},
            phase_counts={str(int(p)):int(np.sum(d['ident_phase']==p)) for p in np.unique(d['ident_phase'])},
            reasons=np.unique(d['ident_reason']).tolist(),
            requested_applied_max_error=float(np.max(np.abs(d['requested_nm'][active]-d['applied_nm'][active]))),
            sum_max_error=float(np.max(np.abs(d['torque_cmd_nm'][active]-d['base_nm'][active]-d['applied_nm'][active]))),
            max_gap_ms=float(np.max(np.diff(d['tick']))*2),events=[])

for onset in (10.,30.24):
    rel=t-onset; pre=valid&(rel>=-1)&(rel<0); pulse=valid&(rel>=-1e-8)&(rel<.24-1e-8)
    sign=float(np.sign(d['applied_nm'][pulse].sum()))
    e=dict(onset_s=onset,sign=sign,pulse_samples=int(pulse.sum()),peak_nm=float(np.max(np.abs(d['applied_nm'][pulse]))),
           observed_impulse_nm_s=float(np.sum(d['applied_nm'][pulse])*.002),responses={},curves={})
    selected=valid&(rel>=-1)&(rel<4)
    e['missing_samples_minus1_to4']=2500-int(selected.sum())
    for k,(scale,_) in channels.items():
        y=d[k]*scale; y0=float(y[pre].mean())
        # Same per-event sign and preceding 1 second baseline as prior audit.
        e['responses'][k]={}
        for duration in (.1,.24,.5,1.):
            after=valid&(rel>=-1e-8)&(rel<duration-1e-8)
            response=sign*(float(y[after].mean())-y0)
            # Overlapping quiet-window controls describe background, not independent replicates.
            placebo=[]
            for pseudo in np.arange(1.,9.,.25):
                before=baseline&(t>=pseudo-1)&(t<pseudo)
                after0=baseline&(t>=pseudo)&(t<pseudo+duration)
                if before.sum()>400 and after0.sum()>.9*duration*500:
                    placebo.append(float(y[after0].mean()-y[before].mean()))
            e['responses'][k][str(duration)]=dict(signed_change=response,placebo_std=float(np.std(placebo)),
                                                placebo_abs_p95=float(np.percentile(np.abs(placebo),95)))
        e['curves'][k]=[sign*(float(y[valid&(rel>=b-1e-8)&(rel<b+.1-1e-8)].mean())-y0) for b in np.arange(-1,4,.1)]
    result['events'].append(e)

previous=json.loads((ROOT/'experiments/2026-11-1_identification/analysis/summary.json').read_text())
result['comparison_previous_5mnm']={k:{'previous_baseline_std_range':[min(r['metrics'][k]['std'] for r in previous['records'] if r['identification']),max(r['metrics'][k]['std'] for r in previous['records'] if r['identification'])],
    'previous_signed_mean_0_5':previous['pulse_aggregate'][k]['mean'],
    'current_two_pulse_mean_0_5':float(np.mean([e['responses'][k]['0.5']['signed_change'] for e in result['events']]))} for k in channels}

# Examine zero-input intervals and exact flat attitude stretches. No resampling.
result['zero_input_intervals']=[]
spectra=[]
for start,end in [(5,10),(12,18),(21,28),(34,38),(38,45),(47,50)]:
    mask=active&(t>=start)&(t<end)
    assert np.all(d['applied_nm'][mask]==0)
    item=dict(start_s=start,end_s=end,stats={k:stats(d[k][mask]*scale) for k,(scale,_) in channels.items()})
    ids=np.flatnonzero(mask)
    segments=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
    powers=[]; roll_powers=[]; torque_powers=[]; iq_powers=[]; n=512; w=np.hanning(n)
    for ids0 in segments:
        for offset in range(0,len(ids0)-n+1,n//2):
            ix=ids0[offset:offset+n]
            for key,power in [('rate_rad_s',powers),('roll_rad',roll_powers),('torque_cmd_nm',torque_powers),('iq_ma',iq_powers)]:
                y=d[key][ix]*channels[key][0]
                p=np.abs(np.fft.rfft((y-y.mean())*w))**2/(500*np.sum(w*w));p[1:-1]*=2
                power.append(p)
    if powers:
        f=np.fft.rfftfreq(n,.002);p=np.mean(powers,axis=0)
        hi=(f>=20)&(f<=200);lo=(f>=.5)&(f<5)
        item['spectrum']=dict(contiguous_windows=len(powers),bin_hz=500/n,
            high_frequency_peak_hz=float(f[hi][np.argmax(p[hi])]),
            rate_rms_20_to_200_deg_s=float(np.sqrt(p[hi].sum()*500/n)),
            rate_rms_0_5_to_5_deg_s=float(np.sqrt(p[lo].sum()*500/n)),
            torque_rms_20_to_200_nm=float(np.sqrt(np.mean(torque_powers,axis=0)[hi].sum()*500/n)),
            iq_rms_20_to_200_A=float(np.sqrt(np.mean(iq_powers,axis=0)[hi].sum()*500/n)))
        spectra.append((start,end,f,p,np.mean(roll_powers,axis=0)))
    result['zero_input_intervals'].append(item)
ids=np.flatnonzero(active)
splits=np.flatnonzero((np.diff(d['roll_rad'][ids])!=0)|(np.diff(d['tick'][ids])!=1))+1
result['flat_roll_stretches']=[]
for ix in np.split(ids,splits):
    if len(ix)>=50:
        result['flat_roll_stretches'].append(dict(start_s=float(t[ix[0]]),end_s=float(t[ix[-1]]),samples=len(ix),
            roll_deg=float(d['roll_rad'][ix[0]]*180/np.pi),imu_unique=len(np.unique(d['imu_seq'][ix])),
            rate_std_deg_s=float(np.std(d['rate_rad_s'][ix])*180/np.pi)))
result['imu_freshness']=dict(repeated_sequence_pairs=int(np.sum(np.diff(d['imu_seq'][ids])==0)),
    max_age_ms=float(np.max(d['imu_age_cycles'][ids])/170000),max_motor_age_ms=float(np.max(d['motor_age_ms'][ids])))

# Check whether attitude plateaus predate the larger pulse.
result['previous_plateau_audit']=[]
for folder in ['2026-11-1_balance_baseline','2026-11-1_identification']:
    for oldpath in sorted((ROOT/'experiments'/folder/'raw').glob('*.csv')):
        ls=oldpath.read_text().splitlines(); h=next(x for x in ls if x.startswith('tick,')).split(',')
        keys=['tick','mode','roll_rad','imu_seq']
        old=np.loadtxt(io.StringIO('\n'.join(x for x in ls if x and x[0].isdigit())),delimiter=',',usecols=[h.index(k) for k in keys])
        old=old[old[:,1]==2]
        cuts=np.flatnonzero((np.diff(old[:,2])!=0)|(np.diff(old[:,0])!=1))+1
        chunks=[x for x in np.split(old,cuts) if len(x)>=50]
        result['previous_plateau_audit'].append(dict(file=str(oldpath.relative_to(ROOT)),
            plateaus_over_100ms=len(chunks),longest_s=max([len(x)*.002 for x in chunks],default=0),
            advancing_imu_in_plateau=any(len(np.unique(x[:,3]))>1 for x in chunks)))
(OUT/'summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
fig,ax=plt.subplots(1,2,figsize=(12,4))
for start,end,f,p,pr in spectra:
    ax[0].semilogy(f[1:],p[1:],label=f'{start}-{end}s')
    ax[1].semilogy(f[1:],pr[1:],label=f'{start}-{end}s')
for a0 in ax:a0.set_xlim(0,200);a0.set_xlabel('Frequency (Hz)');a0.grid(alpha=.25)
ax[0].set_ylabel('Rate PSD (deg/s)^2/Hz');ax[1].set_ylabel('Roll PSD deg^2/Hz');ax[0].legend(fontsize=8)
fig.tight_layout();fig.savefig(OUT/'zero_input_spectra.png',dpi=160);plt.close(fig)
(OUT/'summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')

fig,axes=plt.subplots(5,1,figsize=(11,12),sharex=True)
for ax,(k,(_,label)) in zip(axes,channels.items()):
    old=np.array([e['curves'][k] for r in previous['records'] if r['identification'] for e in r['events']])
    x=np.arange(-1,4,.1)+.05
    ax.fill_between(x,old.min(axis=0),old.max(axis=0),color='gray',alpha=.15,label='Previous 5 mNm range (12 pulses)')
    for i,e in enumerate(result['events']):ax.plot(x,e['curves'][k],label=f'10 mNm pulse {i+1}, sign aligned')
    ax.axvspan(0,.24,color='orange',alpha=.15);ax.axhline(0,color='black',linewidth=.5)
    ax.set_ylabel(label+'\nrelative to pre-pulse mean');ax.grid(alpha=.25)
axes[0].legend(fontsize=8);axes[-1].set_xlabel('Time from pulse onset (s); 100 ms observed-sample bins')
fig.tight_layout();fig.savefig(OUT/'pulse_comparison.png',dpi=140);plt.close(fig)
fig,axes=plt.subplots(4,1,figsize=(11,9),sharex=True)
for ax,k in zip(axes,['applied_nm','roll_rad','rate_rad_s','wheel_rpm']):
    scale=channels.get(k,(1,''))[0]
    ax.plot(t[active],d[k][active]*scale,linewidth=.6)
    ax.axvspan(10,10.24,color='orange',alpha=.3);ax.axvspan(30.24,30.48,color='orange',alpha=.3)
    ax.set_ylabel(k+(' (deg)' if k=='roll_rad' else ' (deg/s)' if k=='rate_rad_s' else ''));ax.grid(alpha=.25)
axes[-1].set_xlabel('Time from identification start (s)');fig.tight_layout();fig.savefig(OUT/'overview.png',dpi=140);plt.close(fig)
print(json.dumps({k:v for k,v in result.items() if k!='events'},indent=2))
for e in result['events']: print(json.dumps({k:v for k,v in e.items() if k!='curves'},indent=2))
