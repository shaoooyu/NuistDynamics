"""Settled-window checks following user-confirmed 30 rpm chain sticking.

Read immutable audited arrays. Window ranges are sensitivity, not confidence
intervals. Fits describe measured closed-loop outputs, not physical roll truth.
"""
import json
import numpy as np
import matplotlib.pyplot as plt
import analyze_compare as a
from analyze_speed30_40 import order_analysis
from analyze_order_and_state import linear_fit


def main():
    src=a.read(a.OUT/'speed30_40_results.json')
    z=np.load(a.OUT/'speed30_40_arrays.npz')
    out={'user_note':'30 rpm early anomaly confirmed as chain sticking; no recurrence later. 40 rpm disconnected after protocol completed.', 'records':[]}
    fig,axs=plt.subplots(3,2,figsize=(13,9),layout='constrained')
    for col,r in enumerate(src['records']):
        n=r['name'];pre=n+'_'
        d={k[len(pre):]:z[k] for k in z.files if k.startswith(pre)}
        m={k[len(pre)+7:]:z[k] for k in z.files if k.startswith(pre+'motion_')}
        s={k[len(pre)+5:]:z[k] for k in z.files if k.startswith(pre+'slow_')}
        on=r['rear_on_s'];off=r['rear_disabled_s']
        # A30 +15..30 is after chain sticking and subsequent speed recovery.
        lo=on+(15 if n=='A30' else 5);hi=lo+15
        w=a.summarize(d,m,s,r['config'],lo,hi)
        order,(tt,yy,pred)=order_analysis(d,m,lo,hi)
        scans=[]
        for f in np.arange(.12,.401,.0005):
            co,pp,v=linear_fit(tt,yy,2*np.pi*f*(tt-tt[0]),[1,2,3,4])
            scans.append((float(v[0]),float(f)))
        best=max(scans)
        phases={}
        for label,st,en in [('early',on,on+10),('settled',lo,hi),('post',off+10,off+25)]:
            ix=(m['t']>=st)&(m['t']<en)&((m['flags'].astype(int)&67)==67)
            phases[label]={'age_range_ms':m['rear_age_ms'][ix][[np.argmin(m['rear_age_ms'][ix]),np.argmax(m['rear_age_ms'][ix])]].tolist(),
                           'rear_rpm_range':[float(np.min(m['rear_actual_rpm'][ix])),float(np.max(m['rear_actual_rpm'][ix]))],
                           'steer_actual_finite_fraction':float(np.mean(np.isfinite(m['steer_actual_rad'][ix])))}
        si=(s['t']>=lo)&(s['t']<hi)
        quiet=s['slow_quiet_ms'][si]
        sensitivities=[]
        for shift in ([15,20,24] if n=='A30' else [3,5,7]):
            ww=a.summarize(d,m,s,r['config'],on+shift,on+shift+15)
            oo,_=order_analysis(d,m,on+shift,on+shift+15)
            sensitivities.append({'shift_s':shift,**{k:ww[k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','rear_actual_rpm']},
                                  'order_variance':oo['half_order_variance_fraction'], 'half_angle_amp_deg':oo['amplitudes']['0.5']['angle_deg'],
                                  'peak_hz':a.periodic(d,on+shift,on+shift+15)['peak_hz']})
        row={'name':n,'settled':w,'order':order,'periodic':a.periodic(d,lo,hi),
             'time_four_harmonic_best_hz':best[1],'time_four_harmonic_best_angle_variance':best[0],
             'quiet_max_ms':float(np.max(quiet)),'quiet_quantiles_ms':np.percentile(quiet,[0,50,95,100]).tolist(),
             'phases':phases,'sensitivity':sensitivities}
        out['records'].append(row)
        for j,label in enumerate(['Observer angle (deg)','LP8 rate (deg/s)']):
            axs[j,col].plot(tt-on,yy[:,j],lw=.8,label='Measured')
            axs[j,col].plot(tt-on,pred[:,j],lw=1,label='Rear-speed orders 0.5, 1, 1.5, 2')
            axs[j,col].set_ylabel(label);axs[j,col].grid(alpha=.25)
        axs[0,col].set_title(n+' settled interval');axs[0,col].legend(fontsize=8)
        mi=(m['t']>=on)&(m['t']<off)
        axs[2,col].plot(m['t'][mi]-on,m['rear_actual_rpm'][mi],lw=.8)
        axs[2,col].axvspan(lo-on,hi-on,color='green',alpha=.12)
        axs[2,col].set_ylabel('Rear shaft rpm');axs[2,col].grid(alpha=.25)
        axs[2,col].set_xlabel('Seconds after rear enabled')
    fig.savefig(a.OUT/'speed30_40_settled.png',dpi=140);plt.close(fig)
    # Verify archived source hashes; do not rewrite any capture.
    for r in src['records']+src['excluded']:
        for name,h in r['hashes'].items():assert a.digest(a.EXP/name)==h,name
    for name,h in src['source_hashes'].items():assert a.digest(a.OUT/name)==h,name
    out['hashes_verified']=True
    out['source_hashes']={name:a.digest(a.OUT/name) for name in ['speed30_40_results.json','speed30_40_arrays.npz']}
    (a.OUT/'speed30_40_followup_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    for r in out['records']:
        print(r['name'])
        print(json.dumps({k:v for k,v in r.items() if k not in ['settled','order','sensitivity']},indent=2))
        print('SETTLED',json.dumps({k:r['settled'][k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','wheel_abs_p95_rpm','rear_actual_rpm','slow_direct']}))
        print('ORDER',json.dumps(r['order']))
        print('SENSITIVITY',json.dumps(r['sensitivity']))


if __name__=='__main__':main()
