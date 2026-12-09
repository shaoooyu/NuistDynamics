"""Read-only raw-data audit of a stopped-motor manual tilt recording."""
from pathlib import Path
import io
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
p=OUT.parent/'raw/manual_tilt_001.csv'
lines=p.read_text(encoding='utf-8-sig').splitlines()
header=next(x for x in lines if x.startswith('tick,')).split(',')
rows=[x for x in lines if x and x[0].isdigit()]
a=np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',');d=dict(zip(header,a.T))
sink=io.BytesIO();dec=CaptureDecoder(sink)
with p.with_suffix('.bin').open('rb') as f:
    while block:=f.read(65536):dec.feed(block)
assert [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]==rows
t=(d['tick']-d['tick'][0])*.002
angle=d['roll_rad']*180/np.pi;rate=d['rate_rad_s']*180/np.pi
flags=d['flags'].astype(int);fresh=(flags&5)==5

def stats(x):
    return dict(mean=float(x.mean()),std=float(x.std()),min=float(x.min()),max=float(x.max()))

result=dict(source=str(p.relative_to(ROOT)),quality=dec.quality(),end=dec.end,
    duration_s=float(t[-1]-t[0]),mode_counts={str(int(k)):int(np.sum(d['mode']==k)) for k in np.unique(d['mode'])},
    faults=np.unique(d['faults']).tolist(),foc_status=np.unique(d['foc_status']).tolist(),
    motor_enabled_rows=int(np.sum((flags&16)!=0)),torque_command=stats(d['torque_cmd_nm']),
    roll_deg=stats(angle),rate_deg_s=stats(rate),imu_fresh_fraction=float(fresh.mean()),
    max_imu_age_ms=float(d['imu_age_cycles'].max()/170000),
    fresh_motor_rows=int(np.sum((flags&8)!=0)),stale_motor_rows=int(np.sum((flags&8)==0)),
    max_gap_ms=float(np.diff(t).max()*1000),holds=[],segments=[],large_jumps=[])

# Define holds by identical reported angle; preserve gap information rather than filling it.
cuts=np.flatnonzero(np.diff(angle)!=0)+1
for ix in np.split(np.arange(len(t)),cuts):
    duration=t[ix[-1]]-t[ix[0]]
    if duration<.1:continue
    j=ix[-1]+1
    h=dict(start_s=float(t[ix[0]]),end_s=float(t[ix[-1]]),duration_s=float(duration),samples=len(ix),
        unique_imu=len(np.unique(d['imu_seq'][ix])),roll_deg=float(angle[ix[0]]),
        missing=int(d['tick'][ix[-1]]-d['tick'][ix[0]]+1-len(ix)),rate=stats(rate[ix]),
        starts_at_capture_boundary=bool(ix[0]==0),ends_at_capture_boundary=bool(j==len(t)))
    if j<len(t):
        h['release_s']=float(t[j]);h['jump_deg']=float(angle[j]-angle[ix[-1]])
        h['release_gap_ms']=float((t[j]-t[ix[-1]])*1000)
        if h['missing']==0 and h['release_gap_ms']<2.01:
            jj=np.arange(ix[0],j+1)
            h['gyro_integral_deg']=float(np.sum((rate[jj[1:]]+rate[jj[:-1]])*.5*np.diff(t[jj])))
            h['integral_minus_jump_deg']=h['gyro_integral_deg']-h['jump_deg']
    result['holds'].append(h)

# One-second blocks summarize actual observation, without assuming the user followed exact timing.
for start in range(30):
    m=(t>=start)&(t<start+1)
    result['segments'].append(dict(start_s=start,roll=stats(angle[m]),rate=stats(rate[m]),unique_roll=int(len(np.unique(angle[m])))))

delta=np.diff(angle);dt=np.diff(t);prediction=(rate[1:]+rate[:-1])*.5*dt
for i in np.flatnonzero((np.abs(delta)>.03)&(np.diff(d['tick'])==1)):
    result['large_jumps'].append(dict(t_s=float(t[i+1]),delta_deg=float(delta[i]),gyro_step_deg=float(prediction[i])))

# Integrated-angle motion consistency over complete 100 ms windows, excluding hold/release windows.
observed=[];integrated=[];all_observed=[];all_integrated=[]
for start in np.arange(0,29.9,.1):
    ix=np.flatnonzero((t>=start-1e-8)&(t<=start+.1+1e-8))
    if len(ix)!=51 or np.any(np.diff(d['tick'][ix])!=1):continue
    change=angle[ix[-1]]-angle[ix[0]]
    estimate=float(np.sum((rate[ix[1:]]+rate[ix[:-1]])*.5*np.diff(t[ix])))
    all_observed.append(change);all_integrated.append(estimate)
    if len(np.unique(angle[ix]))<45 or np.max(np.abs(np.diff(angle[ix])))>.03:continue
    if np.max(np.abs(rate[ix]))<.5:continue
    observed.append(change);integrated.append(estimate)
if len(observed)>2:
    x=np.array(integrated);y=np.array(observed)
    slope,offset=np.linalg.lstsq(np.c_[x,np.ones(len(x))],y,rcond=None)[0]
    result['moving_100ms_consistency']=dict(windows=len(x),slope=float(slope),intercept_deg=float(offset),
        correlation=float(np.corrcoef(x,y)[0,1]),rmse_deg=float(np.sqrt(np.mean((x-y)**2))),
        caveat='Selection excludes holds, jumps and low-rate intervals; diagnostic agreement, not absolute calibration.')

# Spectrum only in uninterrupted one-second windows with low mean rate and little angle variation.
n=512;w=np.hanning(n);power=[];spectral_windows=[]
for ix in np.split(np.arange(len(t)),np.flatnonzero(np.diff(d['tick'])!=1)+1):
    for start in range(0,len(ix)-n+1,n//2):
        jj=ix[start:start+n]
        if abs(rate[jj].mean())>.1 or np.ptp(angle[jj])>.05:continue
        v=rate[jj]-rate[jj].mean();ps=np.abs(np.fft.rfft(v*w))**2/(500*np.sum(w*w));ps[1:-1]*=2
        power.append(ps);spectral_windows.append([float(t[jj[0]]),float(t[jj[-1]])])
if power:
    freq=np.fft.rfftfreq(n,.002);ps=np.mean(power,axis=0);hi=(freq>=20)&(freq<=200)
    result['quiet_spectrum']=dict(windows=len(power),window_times=spectral_windows,bin_hz=500/n,
        peak_20_200_hz=float(freq[hi][np.argmax(ps[hi])]),rms_20_200_deg_s=float(np.sqrt(np.sum(ps[hi])*500/n)))
    fig,ax=plt.subplots(figsize=(9,4));ax.semilogy(freq[1:],ps[1:],label='Motor STOP, selected quiet windows')
    ax.axvline(23.4375,color='orange',linestyle='--',label='Previous balance peak ~23.4 Hz')
    ax.set(xlim=(0,200),xlabel='Frequency (Hz)',ylabel='Rate PSD (deg/s)^2/Hz');ax.legend();ax.grid(alpha=.25)
    fig.tight_layout();fig.savefig(OUT/'quiet_spectrum.png',dpi=150);plt.close(fig)

fig,ax=plt.subplots(3,1,figsize=(12,9),sharex=True)
ax[0].plot(t,angle,linewidth=.8);ax[0].set_ylabel('Reported angle (deg)')
ax[1].plot(t,rate,linewidth=.6);ax[1].set_ylabel('Gyro rate (deg/s)')
ax[2].plot(t,d['mode'],label='Control mode');ax[2].plot(t,d['torque_cmd_nm'],linestyle='--',label='Torque command (Nm)');ax[2].legend()
for a0 in ax:
    for h in result['holds']:a0.axvspan(h['start_s'],h['end_s'],color='orange',alpha=.15)
    a0.grid(alpha=.25)
ax[-1].set_xlabel('Time from capture start (s); orange = exact angle holds >=100 ms')
fig.tight_layout();fig.savefig(OUT/'overview.png',dpi=150);plt.close(fig)
fig,ax=plt.subplots(figsize=(6,6));ax.scatter(all_integrated,all_observed,s=10,alpha=.4,label='All contiguous 100 ms windows')
if observed:ax.scatter(integrated,observed,s=10,label='Continuous-angle moving windows')
lim=max(np.max(np.abs(all_observed)),np.max(np.abs(all_integrated)))
ax.plot([-lim,lim],[-lim,lim],color='black',linestyle='--');ax.set(xlabel='Gyro integrated angle change (deg)',ylabel='Euler angle change (deg)');ax.legend(fontsize=8);ax.grid(alpha=.25)
fig.tight_layout();fig.savefig(OUT/'angle_gyro_consistency.png',dpi=150);plt.close(fig)
(OUT/'summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k!='segments'},indent=2))
