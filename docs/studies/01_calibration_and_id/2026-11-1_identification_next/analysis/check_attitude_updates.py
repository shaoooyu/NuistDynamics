"""Independent held-angle / gyro-integral check. Derived data only."""
from pathlib import Path
import csv
import json
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--name',default='profile_003-2')
args=parser.parse_args()
p=OUT.parent/'raw'/f'{args.name}.csv'
baseout=OUT
if args.name!='profile_003-2': OUT=OUT/args.name
OUT.mkdir(parents=True,exist_ok=True)
with p.open() as f:r=[x for x in csv.DictReader(x for x in f if not x.startswith('#')) if x['run_id']=='9003']
keys=['ident_tick','roll_rad','rate_rad_s','tick','imu_seq','torque_cmd_nm','base_nm','applied_nm']
d={k:np.array([float(x[k]) for x in r]) for k in keys};t=d['ident_tick']*.002
checks=[]
summary_path=baseout/'summary.json' if args.name=='profile_003' else baseout/args.name/'summary.json'
holds=json.loads(summary_path.read_text())['flat_roll_stretches']
for hold in holds:
    start,end=hold['start_s'],hold['end_s']
    ix=np.flatnonzero((t>=start-1e-8)&(t<=end+1e-8));j=ix[-1]+1
    # A transport gap can split one hold into two chunks; do not compare a
    # partial chunk's gyro integral with the entire subsequent angle jump.
    if ix[0]>0 and d['roll_rad'][ix[0]-1]==d['roll_rad'][ix[0]]:continue
    if j>=len(t) or d['roll_rad'][j]==d['roll_rad'][ix[0]] or d['tick'][j]-d['tick'][j-1]!=1:continue
    assert np.all(np.diff(d['tick'][ix])==1)
    assert len(np.unique(d['roll_rad'][ix]))==1
    # Trapezoidal integration starts at the first held sample, ends on the release sample.
    jj=np.arange(ix[0],j+1)
    integral=np.sum((d['rate_rad_s'][jj[1:]]+d['rate_rad_s'][jj[:-1]])*.5*np.diff(t[jj]))
    delta=d['roll_rad'][j]-d['roll_rad'][ix[0]]
    checks.append(dict(start_s=start,end_s=end,samples=len(ix),unique_imu=len(np.unique(d['imu_seq'][ix])),
        integration_end_s=float(t[j]),integral_deg=float(integral*180/np.pi),jump_deg=float(delta*180/np.pi),
        actual_torque_step_nm=float(d['torque_cmd_nm'][j]-d['torque_cmd_nm'][j-1]),
        predicted_angle_term_step_nm=float(delta*9*11.5600004)))
    if args.name=='profile_003-2' and abs(start-9.258)<1e-6:
        estimated=d['roll_rad'][ix[0]]+np.r_[0,np.cumsum((d['rate_rad_s'][jj[1:]]+d['rate_rad_s'][jj[:-1]])*.5*np.diff(t[jj]))]
        fig,ax=plt.subplots(3,1,figsize=(10,8),sharex=True)
        zoom=(t>=8.8)&(t<11.5)
        ax[0].plot(t[zoom],d['roll_rad'][zoom]*180/np.pi,label='CH040 angle received by MCU')
        ax[0].plot(t[jj],estimated*180/np.pi,label='Gyro integral anchored at start (diagnostic)')
        ax[0].set_ylabel('Angle (deg)');ax[0].legend(fontsize=9)
        ax[1].plot(t[zoom],d['rate_rad_s'][zoom]*180/np.pi,linewidth=.7);ax[1].set_ylabel('Gyro rate (deg/s)')
        ax[2].plot(t[zoom],d['torque_cmd_nm'][zoom],label='Total torque command')
        ax[2].plot(t[zoom],d['applied_nm'][zoom],label='Identification injection')
        ax[2].set_ylabel('Command torque (Nm)');ax[2].legend(fontsize=9)
        for axis in ax:axis.axvspan(10,10.24,color='orange',alpha=.2);axis.grid(alpha=.25)
        ax[-1].set_xlabel('Time from identification start (s)')
        fig.tight_layout();fig.savefig(OUT/'attitude_update_check.png',dpi=160);plt.close(fig)
(OUT/'attitude_checks.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
print(json.dumps(checks,indent=2))
