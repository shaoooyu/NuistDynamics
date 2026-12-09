"""Conditional autonomous rollouts; no future measured signal enters the model.

Input NPZ files are previously audited immutable capture derivatives. The old
0.55/0.70 Hz ensemble is frozen. All torques/plant constants are command-equivalent.
An unknown equilibrium is initialized using pre-impact data only. Episode 7 is
excluded. This is not an identification of hand force or a capture-region proof.
"""
from pathlib import Path
import sys, json, hashlib
import numpy as np
OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[3]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.signal import lfilter
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DT = .002
DEG = 180/np.pi

def read(p): return json.loads(p.read_text(encoding='utf8'))
def span(v): return np.quantile(v, [0, .5, 1]).tolist()
def lp(fc):
    t = np.tan(np.pi*fc*DT)
    return t/(1+t), (1-t)/(1+t)
def clip(x, lim): return np.clip(x, -lim, lim)
def load_records():
    paths = [ROOT/'experiments/2026-11-9_damping_next/analysis', OUT.parent]
    records = []
    for label, path, prefix in zip(['small', 'graded'], paths, ['1_', '']):
        result = read(path/'results.json')
        if label == 'small': result = result['records'][1]
        z = np.load(path/'audited_arrays.npz')
        d = {k[len(prefix):]: z[k] for k in z.files if k.startswith(prefix)}
        c = result['config']
        d['omega'] = np.r_[d['wheel_rpm'][0], d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
        d['slow'] = d['dynamic_roll_ref_rad']-np.deg2rad(c['reference.trim_deg'])+c['dynamic.w']/c['dynamic.k']*d['omega']
        records.append(dict(label=label, d=d, c=c, events=result['events'], source=path))
    return records

def replay_audit(r):
    d,c=r['d'],r['c']; m=d['valid']&np.r_[False,np.diff(d['tick'])==1]
    m &= np.r_[False,d['valid'][:-1]]
    def maximum(x): return float(np.max(np.abs(x[m])))
    b,a=lp(c['filter.rate.cutoff_hz'])
    q=d['rate_rad_s'];qf=d['rate_filtered_rad_s'];qs=d['rate_slow_rad_s']
    qfhat=b*(q+np.r_[q[0],q[:-1]])+a*np.r_[qf[0],qf[:-1]]
    b,a=lp(c['dynamic.cutoff_hz'])
    qshat=b*(qf+np.r_[qf[0],qf[:-1]])+a*np.r_[qs[0],qs[:-1]]
    rr=clip(c['dynamic.k']/c['dynamic.rate_high']*(d['dynamic_roll_ref_rad']-d['observer_estimate_rad']), c['limit.rate_ref_rad_s'])
    ur=c['dynamic.rate_high']*(qf-rr)+(c['dynamic.rate_low']-c['dynamic.rate_high'])*qs
    pred=np.r_[d['observer_estimate_rad'][0],d['observer_estimate_rad'][:-1]]+(q-d['observer_bias_rad_s'])*DT
    updated=(d['imu_seq']!=np.r_[d['imu_seq'][0],d['imu_seq'][:-1]])&(d['roll_rad']!=np.r_[d['roll_rad'][0],d['roll_rad'][:-1]])
    correction=clip((-np.expm1(-2*np.pi*c['observer.cutoff_hz']*DT))*clip(d['roll_rad']-pred,c['observer.limit_deg']/DEG),c['observer.slew_deg_s']/DEG*DT)*updated
    flags=d['dynamic_flags'].astype(int)
    gate=(abs(qf)*DEG>c['slow.rate_gate_deg_s'])|(abs(d['observer_estimate_rad']-d['dynamic_roll_ref_rad'])*DEG>c['slow.angle_gate_deg'])|((flags&62)!=0)
    frozen=m&np.r_[False,m[:-1]]&np.r_[False,gate[:-1]]&((flags&6)==0)&np.r_[False,(flags[:-1]&6)==0]
    ans=dict(samples=int(m.sum()), filter_one_step_max_rad_s=maximum(qfhat-qf), shelf_one_step_max_rad_s=maximum(qshat-qs),
             reference_max_rad_s=maximum(rr-d['dynamic_rate_ref_rad_s']), torque_max_nominal_nm=maximum(clip(ur,c['limit.torque_nm'])-d['base_nm']),
             observer_prediction_max_deg=maximum(pred-d['observer_predicted_rad'])*DEG,
             observer_correction_max_deg=maximum(correction-d['observer_correction_rad'])*DEG,
             slow_freeze_max_step_deg=float(np.max(abs(np.r_[0,np.diff(d['slow'])][frozen]))*DEG))
    assert ans['torque_max_nominal_nm']<1e-6
    assert ans['filter_one_step_max_rad_s']<1e-6
    assert ans['shelf_one_step_max_rad_s']<1e-6
    assert ans['observer_prediction_max_deg']<1e-5
    assert ans['observer_correction_max_deg']<1e-5
    assert ans['slow_freeze_max_step_deg']<2e-7
    return ans

def initialize(r,e,offset,models,pre_window=(-3,-1)):
    d,c=r['d'],r['c'];t=d['t'];n=int(np.searchsorted(t,e['anchor_s']+offset))
    assert d['valid'][n] and d['tick'][n]-d['tick'][n-1]==1
    m=d['valid']&(t>=e['anchor_s']+pre_window[0])&(t<e['anchor_s']+pre_window[1])
    pretheta=float(np.median(d['observer_estimate_rad'][m]));preu=float(np.mean(d['torque_cmd_nm'][m]))
    M=len(models); x=np.zeros((M,6))
    # theta, true q, absolute Omega, effective body torque, effective wheel torque, Euler sensor
    x[:,0]=d['observer_estimate_rad'][n];x[:,1]=d['rate_rad_s'][n]
    x[:,2]=d['wheel_rpm'][n]*np.pi/30+x[:,1]
    # Initialize lags using commands strictly BEFORE start; previous 0.5 s.
    begin=int(np.searchsorted(t,t[n]-.5));grid=np.arange(t[begin],t[n]-DT/2,DT)
    idx=np.searchsorted(t,grid,side='right')-1
    lag=np.full((M,2),d['torque_cmd_nm'][begin]);dec=np.exp(-DT/models[:,[3,4]])
    for u in d['torque_cmd_nm'][idx]: lag=dec*lag+(1-dec)*u
    x[:,3:5]=lag;x[:,5]=d['roll_rad'][n]
    state=dict(x=x, estimate=np.full(M,d['observer_estimate_rad'][n]), qf=np.full(M,d['rate_filtered_rad_s'][n]),
               qs=np.full(M,d['rate_slow_rad_s'][n]), omega_used=np.full(M,d['omega'][n]),
               slow=np.full(M,d['slow'][n]), slow_wheel=np.full(M,d['omega'][n]), quiet=np.zeros(M), slow_init=np.zeros(M,bool),
               previous_clip=np.zeros(M,bool), thetaeq=pretheta-preu/models[:,0], pretheta=pretheta,
               prerpm=e['pre_rpm'], start=t[n], index=n, raw_previous=np.full(M,d['roll_rad'][n]), gate=np.zeros(M))
    return state

def controller(c,s,params):
    K=params.get('K',c['dynamic.k']);W=params.get('W',c['dynamic.w'])
    Rh=c['dynamic.rate_high'];Rl=params.get('Rl',c['dynamic.rate_low'])
    trimraw=-W/K*s['omega_used']; trim=clip(trimraw,c['limit.speed_trim_rad'])
    refraw=c['reference.trim_deg']/DEG+s['slow']+trim
    ref=clip(refraw,c['limit.roll_ref_rad'])
    rrraw=K/Rh*(ref-s['estimate']);rr=clip(rrraw,c['limit.rate_ref_rad_s'])
    # Candidate gain acts only on the existing low-passed rate branch.
    error=s['estimate']-ref
    gate_error=error if params.get('return_reference','dynamic')=='dynamic' else s['estimate']-c['reference.trim_deg']/DEG-s['slow']
    amp=clip((abs(gate_error)*DEG-params.get('gate_start_deg',.25))/params.get('gate_width_deg',.5),1);amp=np.maximum(amp,0)
    returning=(gate_error*s['qf']<0)
    target=amp*returning
    s['gate']+=(-np.expm1(-DT/.03))*(target-s['gate'])
    boost=params.get('return_boost',0)*s['gate']
    ur=Rh*(s['qf']-rr)+(Rl-Rh+boost)*s['qs']
    u=clip(ur,c['limit.torque_nm'])
    nomref=clip(c['reference.trim_deg']/DEG+clip(-c['pid.speed.kp']*s['omega_used'],c['limit.speed_trim_rad']),c['limit.roll_ref_rad'])
    nomrr=clip(c['pid.angle.kp']*(nomref-s['estimate']),c['limit.rate_ref_rad_s'])
    nomu=c['pid.rate.kp']*(s['qf']-nomrr)
    clipped=(ur!=u)|(abs(nomu)>c['limit.torque_nm'])|(trimraw!=trim)|(refraw!=ref)|(rrraw!=rr)
    gate=(abs(s['qf'])*DEG>c['slow.rate_gate_deg_s'])|(abs(error)*DEG>c['slow.angle_gate_deg'])|clipped|s['previous_clip']
    s['slow_wheel']=np.where(gate|~s['slow_init'],s['omega_used'],s['slow_wheel']+(-np.expm1(-2*np.pi*c['slow.cutoff_hz']*DT))*(s['omega_used']-s['slow_wheel']))
    s['quiet']=np.where(gate,0,np.minimum(s['quiet']+DT,c['slow.quiet_ms']/1000))
    s['slow_init']=~gate
    dv=clip(-c['slow.ki']*s['slow_wheel'],c['slow.slew_deg_s']/DEG)*DT
    lo=max(-c['slow.limit_deg']/DEG,-c['limit.roll_ref_rad']-c['reference.trim_deg']/DEG)
    hi=min(c['slow.limit_deg']/DEG,c['limit.roll_ref_rad']-c['reference.trim_deg']/DEG)
    s['slow']=np.where((~gate)&(s['quiet']>=c['slow.quiet_ms']/1000),np.clip(s['slow']+dv,lo,hi),s['slow'])
    s['previous_clip']=ur!=u
    return u,ur,rrraw

def simulate(r,e,offset,models,params=None,sensor='gyro',pre_window=(-3,-1),horizon=2.,plant_step=DT):
    c=r['c'];s=initialize(r,e,offset,models,pre_window);M=len(models);params=params or {}
    G,J,Jw,tq,tw,a,tz,tp=models.T
    assert np.all(tz==0)
    b8,a8=lp(c['filter.rate.cutoff_hz']);bs,ass=lp(c['dynamic.cutoff_hz'])
    alpha=-np.expm1(-2*np.pi*c['observer.cutoff_hz']*DT)
    thetaeq=s['thetaeq'];pretheta=s['pretheta'];initial_raw=s['x'][:,5].copy();initial_theta=s['x'][:,0].copy()
    def rhs(x,u):
        out=np.empty_like(x)
        out[:,0]=x[:,1];out[:,1]=(G*np.sin(x[:,0]-thetaeq)-x[:,3])/J
        out[:,2]=x[:,4]/Jw;out[:,3]=(u-x[:,3])/tq;out[:,4]=(u-x[:,4])/tw
        out[:,5]=(initial_raw+a*(x[:,0]-initial_theta)-x[:,5])/tp
        return out
    steps=round(horizon/DT)+1;ys=np.empty((steps,M,7))
    for i in range(steps):
        u,ur,rrraw=controller(c,s,params);x=s['x']
        ys[i]=np.column_stack([s['estimate'],s['qf'],(x[:,2]-x[:,1])*30/np.pi,u,ur,rrraw,s['slow']])
        oldq=x[:,1].copy();oldrel=x[:,2]-oldq;oldf=s['qf'].copy()
        for _ in range(round(DT/plant_step)):
            h=plant_step;k1=rhs(x,u);k2=rhs(x+h*k1/2,u);k3=rhs(x+h*k2/2,u);k4=rhs(x+h*k3,u)
            x=x+h/6*(k1+2*k2+2*k3+k4)
        s['x']=x;s['estimate']+=x[:,1]*DT
        if sensor=='euler':
            # Synthetic Euler only. No future measured Euler or update mask.
            raw=x[:,5];cor=clip(alpha*clip(raw-s['estimate'],c['observer.limit_deg']/DEG),c['observer.slew_deg_s']/DEG*DT)
            s['estimate']+=cor
        s['qf']=b8*(x[:,1]+oldq)+a8*oldf
        s['qs']=bs*(s['qf']+oldf)+ass*s['qs']
        s['omega_used']=oldrel+x[:,1]
    return s['start']+np.arange(steps)*DT,ys,dict(pretheta=pretheta,prerpm=s['prerpm'],thetaeq=thetaeq.tolist())

def measured_at(r,t):
    d=r['d'];return np.column_stack([np.interp(t,d['t'],d[k]) for k in ['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm']])

def errors(r,e,t,y):
    actual=measured_at(r,t);rmse=np.sqrt(np.mean((y[:,:,:4]-actual[:,None,:])**2,axis=0))
    return dict(angle_rmse_deg=span(rmse[:,0]*DEG),rate_rmse_deg_s=span(rmse[:,1]*DEG),
                rate_rmse_over_initial=span(rmse[:,1]*DEG/e['q_initial_deg_s']),wheel_rmse_rpm=span(rmse[:,2]),
                torque_rmse_nm=span(rmse[:,3]),actual_remaining_clip_s=float(np.sum(abs(actual[:,3])>=1.59999)*DT),
                predicted_remaining_clip_s=span(np.sum(abs(y[:,:,4])>r['c']['limit.torque_nm'],axis=0)*DT),
                pointwise_envelope_coverage={k:float(np.mean((actual[:,j]>=y[:,:,j].min(axis=1))&(actual[:,j]<=y[:,:,j].max(axis=1)))) for j,k in enumerate(['angle','q','wheel','u'])})

def main():
    OUT.mkdir(exist_ok=True);records=load_records();z=np.load(ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz')
    models=np.vstack([z['center'],z['members']]);res=dict(replay={r['label']:replay_audit(r) for r in records},frozen_models=models.tolist(),rollouts=[])
    fig,axs=plt.subplots(3,2,figsize=(13,10),layout='constrained')
    for r in records:
        for e in r['events']:
            for offset in [.15,.3,.6]:
                t,y,init=simulate(r,e,offset,models)
                res['rollouts'].append(dict(dataset=r['label'],event=e['number'],offset_s=offset,sensor='gyro',pre_window=[-3,-1],**errors(r,e,t,y)))
                if r['label']=='graded' and e['number'] in [2,6] and offset==.15:
                    col=0 if e['number']==2 else 1;actual=measured_at(r,t)
                    for j in range(3):
                        factor=DEG if j<2 else 1;ax=axs[j,col]
                        ax.fill_between(t-e['anchor_s'],y[:,:,j].min(axis=1)*factor,y[:,:,j].max(axis=1)*factor,alpha=.22,label='Frozen ensemble')
                        ax.plot(t-e['anchor_s'],y[:,0,j]*factor,label='Frozen center',lw=1)
                        ax.plot(t-e['anchor_s'],actual[:,j]*factor,label='Measured',color='black',lw=1)
                        ax.grid(alpha=.2)
                    axs[0,col].set_title(f'Graded push {e["number"]}, autonomous prediction from +0.15 s')
            # Assumption sensitivity kept separate from parameter ensemble.
            for sensor,window in [('euler',(-3,-1)),('gyro',(-5,-2)),('gyro',(-2,-.5))]:
                t,y,init=simulate(r,e,.3,models,sensor=sensor,pre_window=window)
                res['rollouts'].append(dict(dataset=r['label'],event=e['number'],offset_s=.3,sensor=sensor,pre_window=list(window),**errors(r,e,t,y)))
            print(r['label'],e['number'],flush=True)
    for ax,lab in zip(axs[:,0],['Observer angle (deg)','LP8 rate (deg/s)','Relative wheel speed (rpm)']):ax.set_ylabel(lab)
    for ax in axs[-1]:ax.set_xlabel('Seconds after initial LP8 rate peak')
    axs[0,0].legend(fontsize=8);fig.savefig(OUT/'frozen_rollout.png',dpi=150);plt.close(fig)
    r=records[1];e=r['events'][5];t,y,_=simulate(r,e,.15,models[:1]);_,yhalf,_=simulate(r,e,.15,models[:1],plant_step=DT/2)
    res['numerical_half_step_max_difference']=dict(angle_deg=float(np.max(abs(y[:,:,0]-yhalf[:,:,0]))*DEG),q_deg_s=float(np.max(abs(y[:,:,1]-yhalf[:,:,1]))*DEG),rpm=float(np.max(abs(y[:,:,2]-yhalf[:,:,2]))))
    res['hashes']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*(r['source']/'audited_arrays.npz' for r in records),ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz',ROOT/'User/app_balance.c',ROOT/'User/app_observer.c']}
    (OUT/'frozen_validation.json').write_text(json.dumps(res,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(res['replay'],indent=2))
    for name in ['small','graded']:
        for off in [.15,.3,.6]:
            rr=[v for v in res['rollouts'] if v['dataset']==name and v['offset_s']==off and v['sensor']=='gyro' and v['pre_window']==[-3,-1]]
            print(name,off,'q percent',span([100*v['rate_rmse_over_initial'][1] for v in rr]),'angle',span([v['angle_rmse_deg'][1] for v in rr]),'rpm',span([v['wheel_rmse_rpm'][1] for v in rr]))

if __name__=='__main__':main()
