"""Static inspection figures from audited arrays; uses available matplotlib."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
def main():
    z=np.load(OUT/'momentum_arrays.npz')
    report=json.loads((OUT/'momentum_results.json').read_text(encoding='utf8'))
    fig,axs=plt.subplots(5,2,figsize=(14,13),layout='constrained')
    for col,r in enumerate(report['records']):
        label=r['label']; get=lambda k:z[label+'__'+k]
        t=get('t'); v=get('valid'); sl=get('slow__t'); mm=get('momentum__t')
        th=get('observer_estimate_rad')*180/np.pi
        q=get('rate_filtered_rad_s')*180/np.pi
        for ax,y in zip(axs[:3,col],[th,q,get('wheel_rpm')]):ax.plot(t[v][::5],y[v][::5],lw=.75)
        axs[3,col].plot(t[v][::5],get('torque_cmd_nm')[v][::5],lw=.65)
        sv=(get('slow__slow_flags').astype(int)&1)!=0
        axs[4,col].plot(sl[sv],get('slow__slow_applied_rad')[sv]*180/np.pi,label='slow reference (deg)')
        axs[2,col].plot(mm,get('momentum__mean_rpm'),label='monitor mean',lw=1)
        axs[2,col].axhline(1200,color='r',ls='--',alpha=.6);axs[2,col].axhline(-1200,color='r',ls='--',alpha=.6)
        for e in r['initial_peaks']:
            for ax in axs[:,col]: ax.axvline(e['time_s'],ls=':',alpha=.4,color='k')
            axs[1,col].annotate(str(e['number']),(e['time_s'],e['rate_dps']),fontsize=9)
        axs[0,col].set_title(label.upper()+f" | K112 / Rlow18 | gain=1 throughout")
        for ax in axs[:,col]:ax.grid(alpha=.25);ax.set_xlim(r['balance_start_s'],r['duration_s'])
        axs[2,col].legend();axs[-1,col].set_xlabel('Seconds since recording start')
    for ax,lab in zip(axs[:,0],['Observer roll (deg)','LP8 rate (deg/s)','Flywheel (rpm)','Torque command (Nm)','Slow reference (deg)']):ax.set_ylabel(lab)
    fig.savefig(OUT/'momentum_overview.png',dpi=145);plt.close(fig)
    fig,axs=plt.subplots(4,4,figsize=(16,12),layout='constrained')
    for r in report['records']:
        label=r['label'];get=lambda k:z[label+'__'+k];t=get('t');v=get('valid')
        for j,e in enumerate(r['initial_peaks']):
            ax=axs[j//4+(0 if label=='shadow' else 2),j%4]
            t0=e['time_s'];m=v&(t>=t0-1)&(t<t0+7);pre=v&(t>=t0-3)&(t<t0-1)
            y=get('observer_estimate_rad')*180/np.pi
            ax.plot(t[m]-t0,(y[m]-np.median(y[pre])),label='angle delta (deg)',lw=1)
            ax.plot(t[m]-t0,get('rate_filtered_rad_s')[m]*180/np.pi,label='rate (deg/s)',lw=.7)
            ax.set_title(f"{label} #{j+1} at {t0:.1f}s");ax.grid(alpha=.2)
            if j==0:ax.legend(fontsize=7)
    for ax in axs[1,2:]:ax.set_visible(False)
    fig.savefig(OUT/'push_events.png',dpi=145);plt.close(fig)

if __name__=='__main__':main()
