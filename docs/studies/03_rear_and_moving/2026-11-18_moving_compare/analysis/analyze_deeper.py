"""Order persistence, kinematic consistency, actuator constraint and gate budget.

No raw modifications; counterfactual gate duty keeps the observed trajectory.
Actuator estimates are frequency-local ratios, not physical torque calibration.
"""
import json
import numpy as np
import analyze_compare as a
from analyze_order_and_state import linear_fit
import matplotlib.pyplot as plt


def design(tt,phase,orders):
    cols=[np.ones(len(tt)),tt-tt.mean()]
    for o in orders:cols.extend([np.cos(o*phase),np.sin(o*phase)])
    return np.column_stack(cols)


def holdout(tt,yy,phase,orders,cut):
    X=design(tt,phase,orders);train=tt<cut;test=~train
    c=np.linalg.lstsq(X[train],yy[train],rcond=None)[0];pred=X[test]@c
    trend=np.column_stack([np.ones(test.sum()),tt[test]-tt[test].mean()])
    detrend=lambda x:x-trend@np.linalg.lstsq(trend,x,rcond=None)[0]
    y=detrend(yy[test]);p=detrend(pred)
    return (1-np.sum((y-p)**2,axis=0)/np.sum(y*y,axis=0)).tolist()


def main():
    src=a.read(a.OUT/'results.json');prev=a.read(a.OUT/'order_and_state.json');z=np.load(a.OUT/'audited_arrays.npz')
    out=[];fig,axs=plt.subplots(1,2,figsize=(11,4),layout='constrained')
    for i,(r,pr) in enumerate(zip(src['records'],prev['records'])):
        name=r['name'];d={k[len(name)+1:]:z[k] for k in z.files if k.startswith(name+'_')}
        c=r['config'];lo=r['rear_on_s']+5;hi=lo+30
        mt=d['motion_t'];mr=d['motion_rear_actual_rpm'];mf=d['motion_flags'].astype(int)
        fresh=((mf&67)==67)&np.isfinite(mr);mt=mt[fresh];mr=mr[fresh]
        phase=np.r_[0,np.cumsum(.5*(mr[1:]+mr[:-1])*np.diff(mt)*2*np.pi/60)]
        ys=[d['observer_estimate_rad']*a.DEG,d['rate_rad_s']*a.DEG,d['torque_cmd_nm'],d['omega'],d['observer_correction_rad']/.002*a.DEG]
        row=dict(name=name,segments=[])
        for sl,sh in [(lo,hi),(lo,lo+15),(lo+15,hi),(lo,r['rear_disabled_s']-2)]:
            mask=d['valid']&(d['t']>=sl)&(d['t']<sh)
            tt,yy=a.feedback.bin_data(d,mask,ys);ip=np.interp(tt,mt,phase)
            cf,pf,vf=linear_fit(tt,yy,ip,[.5,1,1.5,2])
            ci,pi,vi=linear_fit(tt,yy,ip,[1,2,3,4])
            row['segments'].append(dict(start_s=sl,end_s=sh,half_integer_order_explained=vf[:3].tolist(),integer_order_explained=vi[:3].tolist(),
                half_order_angle_amplitude_deg=float(np.hypot(cf[2,0],cf[3,0])),one_order_angle_amplitude_deg=float(np.hypot(cf[4,0],cf[5,0]))))
            if sl==lo and sh==hi:
                row['half_order_holdout']=holdout(tt,yy,ip,[.5,1,1.5,2],lo+15)[:3]
                row['integer_order_holdout']=holdout(tt,yy,ip,[1,2,3,4],lo+15)[:3]
                row['phase_order_amplitudes']={str(order):dict(angle_deg=float(np.hypot(cf[2+2*j,0],cf[3+2*j,0])),raw_rate_deg_s=float(np.hypot(cf[2+2*j,1],cf[3+2*j,1])),torque_nominal_nm=float(np.hypot(cf[2+2*j,2],cf[3+2*j,2]))) for j,order in enumerate([.5,1,1.5,2])}
        # Fixed time harmonics give a directly interpretable local derivative ratio.
        mask=d['valid']&(d['t']>=lo)&(d['t']<hi)
        tt,yy=a.feedback.bin_data(d,mask,ys);f=pr['time_harmonic_base_hz']
        co,pred,vf=linear_fit(tt,yy,2*np.pi*f*(tt-tt[0]),[1,2,3,4]);loc=[]
        for j in range(4):
            h=co[2+2*j]-1j*co[3+2*j];om=2*np.pi*f*(j+1)
            qratio=h[1]/(1j*om*h[0]);beta=1j*om*h[3]/h[2]
            loc.append(dict(frequency_hz=f*(j+1),angle_amp_deg=float(abs(h[0])),torque_amp_nominal_nm=float(abs(h[2])),
                raw_rate_over_angle_derivative_amp=float(abs(qratio)),raw_rate_over_angle_derivative_phase_deg=float(np.angle(qratio)*a.DEG),
                correction_rate_over_angle_derivative_amp=float(abs(h[4]/(1j*om*h[0]))),
                wheel_accel_over_command_abs=float(abs(beta)),wheel_accel_over_command_phase_deg=float(np.angle(beta)*a.DEG)))
        row['kinematic_and_actuator_harmonics']=loc
        st=d['slow_t'];sf=d['slow_slow_flags'].astype(int);sq=d['slow_slow_quiet_ms']
        sm=(st>=lo)&(st<hi)&((sf&1)!=0);eligible=(sf&(8|16|32))==0
        duty={str(ms):float(np.mean(eligible[sm]&(sq[sm]>=ms))) for ms in [500,1000,1500,2000]}
        observed=float(np.mean((sf[sm]&4)!=0))
        row['slow_gate_budget']=dict(observed_update_fraction=observed,fixed_trajectory_quiet_threshold_eligible_fraction=duty,
            maximum_mean_slow_rate_deg_s=c['slow.slew_deg_s']*observed,
            time_to_correct_0p15deg_at_observed_duty_min_s=.15/(c['slow.slew_deg_s']*observed),
            equivalent_wheel_rpm_per_0p01deg=c['dynamic.k']/c['dynamic.w']*.01/6,
            caveat='Gate snapshots are 10 Hz; changed threshold would change actual trajectory. The time bound assumes observed duty persists.')
        axs[i].bar([0,1],[row['half_order_holdout'][0],row['integer_order_holdout'][0]],color=['#2271a5','#b7c3ce'])
        axs[i].set_xticks([0,1],['0.5, 1, 1.5, 2 orders','1, 2, 3, 4 orders']);axs[i].set_title(f'{name}: first 15 s train, last 15 s check');axs[i].set_ylabel('Detrended angle variance explained');axs[i].set_ylim(min(-.1,row['integer_order_holdout'][0]-.05),1.05);axs[i].grid(axis='y',alpha=.2)
        for j,v in enumerate([row['half_order_holdout'][0],row['integer_order_holdout'][0]]):axs[i].text(j,v+.02,f'{100*v:.1f}%',ha='center')
        out.append(row)
    fig.savefig(a.OUT/'order_model_validation.png',dpi=160);plt.close(fig)
    payload=dict(records=out,source_hashes={p.name:a.digest(p) for p in [a.OUT/'results.json',a.OUT/'order_and_state.json',a.OUT/'audited_arrays.npz']},
        method='20 ms received-observation means; only rear-speed phase interpolated. Same parameter count for half-integer and integer-only order models. No physical COM or torque calibration inferred.')
    (a.OUT/'deeper_results.json').write_text(json.dumps(payload,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(payload['records'],indent=2))

if __name__=='__main__':main()
