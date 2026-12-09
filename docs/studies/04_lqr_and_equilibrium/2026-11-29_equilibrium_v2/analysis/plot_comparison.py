"""Export actual-C nominal trajectories, separated from measured replay evidence."""
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import verify as v

def main():
    loaded=[];data={};rows=[]
    cases={'hold060':[0,0,.6,.25,12,.15,65,0],
           'medium_push':[0,0,.8,.025,.225,.025,45,0]}
    choices=[('Previous reference','v1',1,[2,.1,1.1e-6,.5,.08,.2]),
             ('New reference, wheel x1','v2',1,[2,.4,4.4e-6,1,1.5,.04]),
             ('New reference, wheel x1.5','v2',1.5,[2,.4,4.4e-6,1,1.5,.04]),
             ('New reference, wheel x2','v2',2,[2,.4,4.4e-6,1,1.5,.04])]
    fig,axes=plt.subplots(3,2,figsize=(13,9),sharex='col',layout='constrained')
    for name,version,scale,cfg in choices:
        lib,fn=v.build(version,scale);loaded.append(lib)
        for col,(sn,scene) in enumerate(cases.items()):
            met,tr=v.run(fn,v.NOM,cfg,scene,True)
            rows.append(dict(candidate=name,scene=sn,**met));data[f'{version}_{scale}_{sn}']=tr
            for row,field in enumerate([2,1,4]):axes[row,col].plot(tr[:,0]-5,tr[:,field],label=name,lw=1.4)
    for col,(sn,sc) in enumerate(cases.items()):
        release=sc[3]+sc[4]
        for row,label in enumerate(['Flywheel speed (rpm)','Body lean (deg)','Reference offset (deg)']):
            ax=axes[row,col];ax.axvspan(0,release,color='grey',alpha=.12)
            ax.axvline(release+sc[5],color='grey',ls=':',lw=1)
            ax.set_ylabel(label);ax.grid(alpha=.2);ax.set_xlim(-2,35 if col==0 else 12)
        axes[0,col].set_title('0.60 nominal Nm: hold + release' if col==0 else '0.80 nominal Nm: short push')
        axes[2,col].set_xlabel('Time since load onset (s)')
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Actual C controller + nominal model | SIMULATION, not measured force or performance')
    fig.savefig(v.OUT/'nominal_comparison.png',dpi=160)
    plt.close(fig)
    np.savez_compressed(v.OUT/'nominal_comparison.npz',**data)
    (v.OUT/'nominal_comparison.json').write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
    for r in rows:
        print(r['candidate'],r['scene'],{k:r[k] for k in ['peak_rpm','peak_angle_deg','held_abs_mean_rpm','recovery_s','trip_s']})

if __name__=='__main__':main()
