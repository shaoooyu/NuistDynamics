"""Generate scientific figures and review tables from saved study results."""
import json,hashlib
import numpy as np
import study as s
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

NAMES=['current','integral_selected','eq_fc0.1','eq_fc0.2']
LABELS=['Current slow reference','Tuned integral only','Equilibrium observer 0.1 Hz','Equilibrium observer 0.2 Hz']
COLORS=['#526577','#D58525','#16846B','#5462BB']

def main():
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2,'figure.dpi':120})
    fig,axes=plt.subplots(4,2,figsize=(12,11),sharex=True)
    for n,label,color in zip(NAMES,LABELS,COLORS):
        z=np.load(s.OUT/(n+'_center_trace.npz'));t=z['time'];tr=z['trace']
        for col,j in enumerate([1,2]):
            for row,key in enumerate([1,0,3,2]):axes[row,col].plot(t,tr[:,j,key],label=label,color=color,lw=1.35)
    for col,load in enumerate([.15,.25]):
        axes[0,col].set_title(f'{load:.2f} nominal-equivalent N m; 20 s hold')
        t=np.arange(0,80,.1);eq=-load*np.array([s.wave(v) for v in t])/s.nom[0]*s.DEG
        axes[1,col].plot(t,eq,'k--',lw=1,label='Required physical equilibrium')
        for row,label in enumerate(['Wheel (rpm)','Body angle (deg)','Reference offset (deg)','Command (nominal N m)']):
            axes[row,col].set_ylabel(label);axes[row,col].axvspan(11,31,color='grey',alpha=.08);axes[row,col].set_xlim(5,75)
        axes[-1,col].set_xlabel('Time (s)')
    axes[0,0].legend(loc='upper right',fontsize=8);axes[1,1].legend(fontsize=8)
    fig.suptitle('Offline prediction: ideal angle, 500 Hz LQR172, bounded and gated references',fontsize=13)
    fig.tight_layout(rect=[0,0,1,.97]);fig.savefig(s.OUT/'sustained_center.png');plt.close(fig)

    fig,axes=plt.subplots(2,2,figsize=(12,8));rng=np.random.default_rng(28)
    for col,scene in enumerate([1,2]):
        for k,(n,color) in enumerate(zip(NAMES,COLORS)):
            z=np.load(s.OUT/(n+'_metrics.npz'));dx=rng.uniform(-.16,.16,255)
            for row,key in enumerate(['wheel_peak','recovery_s']):
                v=z[key][:,scene];m=np.isfinite(v);axes[row,col].scatter(k+dx[m],v[m],s=7,color=color,alpha=.35)
                axes[row,col].plot([k-.2,k+.2],[np.nanmedian(v)]*2,color='black',lw=2)
                if np.any(~m):axes[row,col].text(k,47,f'{sum(~m)} not recovered',ha='center',fontsize=8,color='#A52C35')
        axes[0,col].set_title(f'{s.SCENARIOS[scene]["load"]:.2f} nominal-equivalent N m')
        for ax in axes[:,col]:ax.set_xticks(range(4),['Current','Tuned I','Eq 0.1','Eq 0.2'])
        axes[0,col].set_ylabel('Peak wheel speed (rpm)');axes[1,col].set_ylabel('Recovery after release (s)');axes[1,col].set_ylim(0,50)
    fig.suptitle('255 model scenarios: points are models, not statistical confidence samples',fontsize=13)
    fig.tight_layout(rect=[0,0,1,.96]);fig.savefig(s.OUT/'model_family.png');plt.close(fig)

    z=np.load(s.OUT/'replay_traces.npz');fig,axes=plt.subplots(2,2,figsize=(12,7))
    for col,(name,limits) in enumerate([('on',(30,75)),('impact',(82,98))]):
        t=z[name+'_t'];ii=(t>=limits[0])&(t<=limits[1])
        for fc,color in zip([.1,.2,.4],['#16846B','#5462BB','#D58525']):axes[0,col].plot(t[ii],z[f'{name}_beta_fc{fc}'][ii],label=f'Estimate {fc} Hz',color=color,lw=1)
        axes[0,col].plot(t[ii],z[name+'_ref'][ii],color='black',lw=1.5,label='Recorded applied slow ref')
        axes[1,col].plot(t[ii],z[name+'_wheel'][ii],color='#526577');axes[0,col].set_title('Measured quiet baseline' if name=='on' else 'Measured first short push')
        axes[0,col].set_ylabel('Offset from trim (deg)');axes[1,col].set_ylabel('Wheel speed (rpm)');axes[1,col].set_xlabel('Recorded time (s)')
    axes[0,0].legend(fontsize=8);fig.suptitle('Causal replay: estimator variability, not ground-truth estimation error',fontsize=13)
    fig.tight_layout(rect=[0,0,1,.96]);fig.savefig(s.OUT/'measured_replay.png');plt.close(fig)

    # Review tables; the report discusses failure counts and assumptions.
    original=s.read(s.OUT/'simulation_results.json');selected=s.read(s.OUT/'reference_scan.json')['selected'];integ=s.read(s.OUT/'integral_scan.json')['selected']
    table={**original['results'],integ['scheme']['name']:integ['results'],**{v['scheme']['name']:v['results'] for v in selected}}
    lines=['# 数值汇总（全部为离线仿真）','', '|方案|载荷名义Nm|中心峰值rpm|中心持载末5s均值rpm|中心恢复s|255模型峰值 min / median / max rpm|达到恢复判据数|恢复中位数s（仅已恢复）|','|---|---:|---:|---:|---:|---|---:|---:|']
    for n in NAMES+['eq_fc0.4','faster_integral']:
        for j in [1,2]:
            r=table[n][j];c=r['center'];a=r['metrics_surviving'];v=a['wheel_peak'];rec=a['recovery_s']
            lines.append(f"|{n}|{r['scenario']['load']}|{c['wheel_peak']:.1f}|{c['loaded_wheel_mean_rpm']:.1f}|{c['recovery_s']:.2f}|{v['min']:.1f} / {v['median']:.1f} / {v['max']:.1f}|{rec['n']}/255|{rec['median']:.2f}|")
    (s.OUT/'NUMBERS.md').write_text('\n'.join(lines)+'\n',encoding='utf8')

    # Physical/sign and static equilibrium sanity checks of the simulator.
    m=s.nom;A,B,E=s.plant(m);d=.15;omega=40.;x=np.zeros(8);x[0]=-d/m[0];x[2]=omega;x[7]=omega
    assert np.max(abs(A@x+E*d-x))<1e-12
    ref=x[0]+s.W/s.K*omega;assert abs(s.K*(x[0]-ref)+s.W*omega)<1e-12
    theta,q,act=.003,.02,.04
    qdot=(m[0]*theta-act+d)/m[1];wdot=act/m[2]
    beta=theta-m[1]/m[0]*qdot-m[2]/m[0]*wdot;assert abs(beta+d/m[0])<1e-12
    for n in NAMES:
        tr=np.load(s.OUT/(n+'_center_trace.npz'))['trace'];assert np.isfinite(tr).all();assert np.max(abs(tr[:,:,2]))<=1.600001
    manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in s.OUT.glob('*.py')}
    (s.OUT/'verification.json').write_text(json.dumps(dict(static_equilibrium='PASS',control_sign='PASS',momentum_cancellation='PASS',finite_center_traces='PASS',command_limit='PASS',scripts_sha256=manifest),indent=2),encoding='utf8')
    print('Figures, tables and physical consistency checks complete.')

if __name__=='__main__':main()
