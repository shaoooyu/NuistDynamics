"""Reproducible offline identification audit. No firmware or raw-data changes.

Dependencies: numpy, matplotlib, scipy (optional local build/research_deps).
Fitted physical parameters are diagnostics, not accepted plant calibration.
"""
from pathlib import Path
import sys
import json
import hashlib
import csv

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "build/research_deps"))
import numpy as np
from scipy import signal, integrate, optimize
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from compare_balance_runs import read_run, metrics

OUT = Path(__file__).resolve().parent
JW = .008352841  # flywheel ONLY; missing rotor/hub is an explicit scale uncertainty
MG = 15.8 * 9.7949


def regress(X, y):
    scales = np.sqrt(np.mean(X*X, axis=0))
    scales[scales < 1e-15] = 1
    xn = X/scales
    coef, _, rank, sv = np.linalg.lstsq(xn, y, rcond=None)
    coef /= scales
    residual = y-X@coef
    return dict(coef=coef.tolist(), rank=int(rank), condition=float(sv[0]/sv[-1]),
                r2=float(1-np.sum(residual**2)/max(np.sum((y-y.mean())**2),1e-30)),
                rmse=float(np.sqrt(np.mean(residual**2))), n=len(y))


def segments(d, divider, dt):
    breaks = ((np.diff(d['tick']) != divider)
              | ~np.isclose(np.diff(d['t']), dt, atol=1e-6))
    cuts = np.r_[0, np.flatnonzero(breaks)+1, len(d['t'])]
    return [(int(a), int(b)) for a,b in zip(cuts[:-1],cuts[1:])]


def prepare(d, divider, dt):
    result = []
    for a,b in segments(d,divider,dt):
        if b-a < int(1/dt):
            continue
        win = max(5, int(.08/dt)//2*2+1)
        # Symmetric smoothing for offline integral diagnostics, NOT a deployable filter.
        arr = {key: signal.savgol_filter(d[key][a:b], win, 2) for key in
               ('roll_rad','rate_rad_s','wheel_rpm','iq_a','torque_cmd_nm')}
        arr['t'] = d['t'][a:b]
        arr['omega'] = arr['wheel_rpm']*np.pi/30+arr['rate_rad_s']
        arr['relative_omega'] = arr['wheel_rpm']*np.pi/30
        arr['sign'] = np.sign(arr['wheel_rpm'])
        arr['one'] = np.ones(b-a)
        arr['int'] = {k:integrate.cumulative_trapezoid(v,dx=dt,initial=0)
                      for k,v in arr.items() if k not in ('t','int')}
        result.append(arr)
    return result


def integral_rows(parts, dt, horizon):
    rows=[]
    n=max(2,round(horizon/dt))
    edge=max(2,round(.08/dt))
    for p in parts:
        for a in range(edge,len(p['t'])-n-edge,n):
            b=a+n
            # Saturation/high speed are excluded from local identification.
            if max(abs(p['torque_cmd_nm'][a:b+1])) > 1.2 or max(abs(p['wheel_rpm'][a:b+1])) > 800:
                continue
            row = {k: float(v[b]-v[a]) for k,v in p['int'].items()}
            row.update(t=float((p['t'][a]+p['t'][b])/2),
                       dy=float(p['roll_rad'][b]-p['roll_rad'][a]),
                       dq=float(p['rate_rad_s'][b]-p['rate_rad_s'][a]),
                       dw=float(p['omega'][b]-p['omega'][a]))
            rows.append(row)
    return rows


def identification(parts, dt):
    out={}
    for h in (.1,.25,.5,1.,2.):
        rows=integral_rows(parts,dt,h)
        if len(rows)<12:
            continue
        r={k:np.array([x[k] for x in rows]) for k in rows[0]}
        one=r['one']
        # Integral kinematics: delta angle = scale * integral gyro + bias * time.
        kin=regress(np.c_[r['rate_rad_s'],one],r['dy'])
        # Wheel balance: Jw*delta omega = Kt*int iq - B*int wrel - Fc*int sign + c*T.
        Xw=np.c_[r['iq_a'],-r['relative_omega'],-r['sign'],one]
        yw=JW*r['dw']
        wheel=regress(Xw,yw)
        train=r['t']<np.quantile(r['t'],.6)
        fit=regress(Xw[train],yw[train]); pred=Xw[~train]@np.array(fit['coef'])
        wheel['heldout_r2']=float(1-np.sum((yw[~train]-pred)**2)/max(np.sum((yw[~train]-yw[~train].mean())**2),1e-30))
        wheel['train_coef']=fit['coef']
        # Total momentum cancels internal electromagnetic and bearing torque:
        # -Jw*delta omega = J*delta q - G*int y - d0*T (ideal planar model).
        body=regress(np.c_[r['dq'],-r['roll_rad'],one],-JW*r['dw'])
        body['h_if_valid_m']=body['coef'][1]/MG
        # Sensitivity to local unknown balance location: eliminate 15 s block means.
        Xb=np.c_[r['dq'],-r['roll_rad']]; yb=-JW*r['dw']
        for block in np.unique((r['t']//15).astype(int)):
            m=(r['t']//15).astype(int)==block
            Xb[m]-=Xb[m].mean(axis=0); yb[m]-=yb[m].mean()
        local=regress(Xb,yb)
        local['h_if_valid_m']=local['coef'][1]/MG
        # Conventional direct closed-loop regression, included to expose sensitivity.
        direct=regress(np.c_[r['roll_rad'],r['rate_rad_s'],-r['torque_cmd_nm'],one],r['dq'])
        out[str(h)]=dict(kinematics=kin,wheel=wheel,momentum=body,momentum_local=local,direct=direct)
    return out


def psd(d, divider, dt):
    n=round(8/dt); win=np.hanning(n); acc={k:[] for k in ('roll_deg','rate_deg_s','torque_cmd_nm')}
    for a,b in segments(d,divider,dt):
        for start in range(a,b-n+1,n//2):
            for k in acc:
                x=signal.detrend(d[k][start:start+n])
                p=abs(np.fft.rfft(x*win))**2*dt/np.sum(win*win)
                p[1:-1]*=2
                acc[k].append(p)
    if not acc['roll_deg']:
        return {},None
    f=np.fft.rfftfreq(n,dt); result={}; means={}
    for k,vals in acc.items():
        p=np.mean(vals,axis=0); means[k]=p
        low=(f>=.2)&(f<=2); high=(f>=20)&(f<=30)
        result[k]=dict(windows=len(vals),low_peak_hz=float(f[low][np.argmax(p[low])]),
                       band_02_2_rms=float(np.sqrt(np.sum(p[low])*(f[1]-f[0]))),
                       band_20_30_rms=float(np.sqrt(np.sum(p[high])*(f[1]-f[0]))))
    return result,(f,means)


def decay_fit(d,start,end):
    mask=(d['t']>=start)&(d['t']<=end)
    # Raw times retained; variable projection uses actual timestamps, no gap compression.
    t=d['t'][mask][::5]-start; y=d['roll_deg'][mask][::5]
    if len(t)<30:
        return None
    def fit(alpha,f,idx):
        env=np.exp(-alpha*t)
        X=np.c_[np.ones(len(t)),t,env*np.cos(2*np.pi*f*t),env*np.sin(2*np.pi*f*t)]
        coef=np.linalg.lstsq(X[idx],y[idx],rcond=None)[0]
        return X@coef,coef
    def solve(idx):
        best=None
        for f0 in (.45,.55,.65,.8):
            def cost(v):
                pred,_=fit(v[0],v[1],idx)
                return np.mean((pred[idx]-y[idx])**2)
            sol=optimize.minimize(cost,[.15,f0],bounds=[(-.4,1.5),(.25,1.2)],method='Nelder-Mead',options={'maxiter':250})
            if best is None or sol.fun<best.fun: best=sol
        pred,coef=fit(*best.x,idx)
        return best.x,pred,coef
    par,pred,c=solve(np.ones(len(t),dtype=bool))
    train=t<(end-start)*.6
    pt,predt,ct=solve(train)
    return dict(start=start,end=end,alpha=float(par[0]),frequency_hz=float(par[1]),
                r2=float(1-np.sum((pred-y)**2)/np.sum((y-y.mean())**2)),
                train_alpha=float(pt[0]),train_frequency_hz=float(pt[1]),
                heldout_rmse_deg=float(np.sqrt(np.mean((predt[~train]-y[~train])**2))),
                heldout_std_deg=float(y[~train].std()))


def main():
    result={}; datasets={}; spectra={}
    for path in sorted((ROOT/'experiments/balance_legacy/raw').glob('run_test_*.csv'),key=lambda p:int(p.stem.split('_')[-1])):
        if path.name == 'run_test_0013.csv':
            continue  # User excluded this externally disturbed/invalid trial.
        s,d,q=read_run(path); datasets[path.name]=d
        dt=s.divider*s.period_ms/1000; parts=prepare(d,s.divider,dt)
        tuning={k:float(v) for k,v in s.config['tuning'].items()}
        K=tuning['rate_kp']*tuning['roll_kp']; D=tuning['rate_kp']; Kw=K*tuning['speed_kp']
        omega=d['wheel_rpm']*np.pi/30+d['rate_rad_s']
        u_pred=D*d['rate_rad_s']+K*(d['roll_rad']-tuning['upright_rad'])+Kw*omega
        # No limits or integrator in the rank audit: only rows matching P-only law.
        eligible=(abs(d['torque_cmd_nm'])<1.5)&(abs(u_pred-d['torque_cmd_nm'])<2e-6)
        rankaudit=None
        if eligible.sum()>100 and tuning['speed_ki']==0:
            X=np.c_[d['roll_rad'],d['rate_rad_s'],omega,d['torque_cmd_nm']][eligible]
            X-=X.mean(axis=0); X/=np.linalg.norm(X,axis=0)
            sv=np.linalg.svd(X,compute_uv=False)
            rankaudit=dict(singular_values=sv.tolist(),condition=float(sv[0]/sv[-1]),
                           reconstruction_max_nm=float(max(abs(u_pred[eligible]-d['torque_cmd_nm'][eligible]))))
        power,sp=psd(d,s.divider,dt); spectra[path.name]=sp
        r=dict(source=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
               quality=q,tuning=tuning,effective_gains=dict(K=K,D=D,Kw=Kw),
               active_duration_s=float(d['t'][-1]),stats=metrics(d,d['t']>=0),
               first60=metrics(d,d['t']<60),saturated_samples=int(np.sum(abs(d['torque_cmd_nm'])>=1.59999)),
               psd=power,feedback_rank=rankaudit,identification=identification(parts,dt))
        result[path.name]=r
        print(path.name,'done',flush=True)
    windows={'run_test_009.csv':[(37,48),(38,47)],'run_test_0010.csv':[(21,31),(22,30),(62,73)],
             'run_test_0011.csv':[(54,65),(55,64)]}
    for name,ws in windows.items():
        result[name]['descriptive_decay']=[decay_fit(datasets[name],a,b) for a,b in ws]
    (OUT/'identification.json').write_text(json.dumps(dict(constants=dict(mass=15.8,g=9.7949,J_flywheel=JW,mg=MG),excluded={'run_test_0013.csv':'Explicit user exclusion: external disturbance / invalid trial'},runs=result),indent=2),encoding='utf-8')
    fields=['file','rate_P','angle_P','speed_I','duration','roll_std_deg','rate_std_deg_s','u_rms_Nm','max_abs_rpm','saturation','lost']
    with (OUT/'metrics.csv').open('w',newline='',encoding='utf-8') as file:
        w=csv.writer(file); w.writerow(fields)
        for name,r in result.items():
            st=r['stats']; w.writerow([name,r['tuning']['rate_kp'],r['tuning']['roll_kp'],r['tuning']['speed_ki'],r['active_duration_s'],st['roll_deg']['std'],st['rate_deg_s']['std'],st['torque_cmd_nm']['rms'],max(abs(st['wheel_rpm']['min']),abs(st['wheel_rpm']['max'])),r['saturated_samples'],r['quality']['unavailable']])
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for name in ('run_test_0010.csv','run_test_0012.csv'):
        d=datasets[name]
        for ax,key in zip(axes,('roll_deg','wheel_rpm','torque_cmd_nm')):
            for i,(a,b) in enumerate(segments(d,2,.004)):
                ax.plot(d['t'][a:b],d[key][a:b],lw=.7,label=name if i==0 else None,color={'run_test_0010.csv':'#2368ae','run_test_0012.csv':'#d18313'}[name])
    for ax,ylabel in zip(axes,('Sensor angle (deg)','Wheel speed (rpm)','Torque command (Nm)')):
        ax.set_ylabel(ylabel);ax.grid(alpha=.2);ax.legend(loc='upper left')
    axes[-1].set_xlabel('Time since recording started (s)')
    fig.suptitle('Recorded P-angle=13 versus P-angle=12; different disturbances, not paired trials')
    fig.tight_layout();fig.savefig(OUT/'angle12_vs13.png',dpi=160)
    fig,axes=plt.subplots(1,2,figsize=(12,4))
    for name in ('run_test_006.csv','run_test_007.csv','run_test_008.csv','run_test_009.csv','run_test_0010.csv','run_test_0011.csv'):
        sp=spectra[name]
        if sp is None:continue
        f,p=sp
        for ax,key in zip(axes,('roll_deg','rate_deg_s')):
            ax.semilogy(f[1:],p[key][1:],label=name,lw=.9)
            ax.set(xlim=(0,30),xlabel='Frequency (Hz)',ylabel=key+' PSD (unit^2 / Hz)');ax.grid(alpha=.2)
    axes[0].set_xlim(0,2);axes[1].set_xlim(18,28);axes[1].legend(fontsize=8)
    fig.suptitle('Low-frequency angle and high-frequency gyro components (aliasing possible)')
    fig.tight_layout();fig.savefig(OUT/'spectra.png',dpi=160)
    print('Saved',OUT)


if __name__=='__main__':main()
