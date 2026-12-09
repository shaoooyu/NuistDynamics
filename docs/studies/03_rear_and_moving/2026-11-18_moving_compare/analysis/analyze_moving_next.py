"""Causal bias-estimator diagnostics and transition costs; no firmware changes.

This is measured-input replay, not a closed-loop counterfactual simulation.
Two-turn average is a trailing time mean over 4*pi measured shaft phase.
"""
import json
import numpy as np
import matplotlib.pyplot as plt
import analyze_compare as a
from analyze_order_and_state import linear_fit


def datasets():
    base=a.read(a.OUT/'results.json');rep=a.read(a.OUT/'A_repeat_results.json')
    new=a.read(a.OUT/'speed30_40_results.json')
    for n,path,prefix,r in [('A20_first','audited_arrays.npz','A_',base['records'][0]),
                           ('A20_repeat','A_repeat_arrays.npz','',rep['record']),
                           ('A30','speed30_40_arrays.npz','A30_',new['records'][0]),
                           ('A40','speed30_40_arrays.npz','A40_',new['records'][1])]:
        z=np.load(a.OUT/path)
        d={k[len(prefix):]:z[k] for k in z.files if k.startswith(prefix)}
        m={k[7:]:v for k,v in d.items() if k.startswith('motion_')}
        s={k[5:]:v for k,v in d.items() if k.startswith('slow_') and k not in ['slow_deg','slow_usable','slow_step_deg','slow_pairs']}
        yield n,d,m,s,r


def meanfit(t,y,phase):
    co,pred,var=linear_fit(t,y,phase,[.5,1,1.5,2])
    out={'detrended_rms':float(np.std(y-np.polyval(np.polyfit(t-t[0],y,1),t-t[0]))),
         'mean':float(np.mean(y)), 'half_order_amplitude':float(np.hypot(co[2],co[3])),
         'order_amplitudes':[float(np.hypot(co[2+2*j],co[3+2*j])) for j in range(4)]}
    out['harmonic_norm']=float(np.sqrt(sum(x*x for x in out['order_amplitudes'])/2))
    return out


def main():
    rows=[];fig,axs=plt.subplots(3,4,figsize=(18,10),layout='constrained')
    for col,(n,d,m,s,r) in enumerate(datasets()):
        on=r['rear_on_s'];off=r['rear_disabled_s'];c=r['config']
        sl=on+(18 if n=='A30' else 9 if n=='A40' else 12)
        sh=on+(38 if n=='A30' else 21 if n=='A40' else 35)
        # Bin observed valid samples; never fabricate missing primary rows.
        tt,ys=a.feedback.bin_data(d,d['valid'],[d['wheel_rpm'],d['rate_filtered_rad_s']*a.DEG])
        wheel=ys[:,0];lp=np.empty(len(tt));lp[0]=wheel[0]
        for i in range(1,len(tt)):
            dt=tt[i]-tt[i-1]
            lp[i]=wheel[i] if dt>.1 else lp[i-1]+(1-np.exp(-2*np.pi*.1*dt))*(wheel[i]-lp[i-1])
        # Positive contiguous speed segment only. A30 resets after chain event.
        fresh=(m['flags'].astype(int)&67)==67
        mt=m['t'][fresh];mr=m['rear_actual_rpm'][fresh]
        start=on+(12 if n=='A30' else 5)
        mi=(mt>=start)&(mt<off)
        assert np.all(mr[mi]>0)
        mt=mt[mi];mr=mr[mi];ph=np.r_[0,np.cumsum((mr[1:]+mr[:-1])*.5*np.diff(mt)*2*np.pi/60)]
        ip=np.interp(tt,mt,ph,left=np.nan,right=np.nan)
        cumulative=np.r_[0,np.cumsum((wheel[1:]+wheel[:-1])*.5*np.diff(tt))]
        avg=np.full(len(tt),np.nan);back=np.full(len(tt),np.nan)
        ii=np.flatnonzero(np.isfinite(ip)&(ip>=4*np.pi))
        back[ii]=np.interp(ip[ii]-4*np.pi,ph,mt)
        avg[ii]=(cumulative[ii]-np.interp(back[ii],tt,cumulative))/(tt[ii]-back[ii])
        mask=(tt>=sl)&(tt<sh)&np.isfinite(avg)
        assert mask.sum()>300
        # Current resettable filter is directly measured at 10 Hz. Interpolation
        # is only for a diagnostic overlay, not rebuilding control samples.
        actual=np.interp(tt,s['t'],s['slow_wheel_rad_s']*30/np.pi)
        variants={k:meanfit(tt[mask],v[mask],ip[mask]) for k,v in [('raw',wheel),('current_reset_LP',actual),('continuous_LP_0p1',lp),('two_turn_time_mean',avg)]}
        ss=(s['t']>=sl)&(s['t']<sh);sf=s['slow_flags'][ss].astype(int);sq=s['slow_quiet_ms'][ss]
        admitted=(sf&1)!=0;admitted&=(sf&(8|16|32))==0
        occupancy={str(q):float(np.mean(admitted&(sq>=q))) for q in [500,1000,1500,2000]}
        st=s['t'][ss]
        av_at_s=np.interp(st,tt[mask],avg[mask])
        rv=np.clip(-c['slow.ki']*av_at_s*6,-c['slow.slew_deg_s'],c['slow.slew_deg_s'])
        # Left-held auxiliary replay; report 10 Hz discretization explicitly.
        # Ignore missing auxiliary spans >0.15 s rather than extrapolating gates.
        step=np.diff(st);covered=step<=.15
        gated_proposals={str(q):float(np.sum(rv[:-1]*(admitted&(sq>=q))[:-1]*step*covered)) for q in [500,1000,1500,2000]}
        updating=(sf&4)!=0;sw=s['slow_wheel_rad_s'][ss]*30/np.pi
        selection={'updating_filter_mean_rpm':float(np.mean(sw[updating])) if updating.any() else None,
                   'updating_fraction':float(np.mean(updating)), 'raw_mean_rpm':variants['raw']['mean'],
                   'actual_slow_change_deg':float(np.diff(s['slow_applied_rad'][ss][[0,-1]])[0]*a.DEG)}
        # Exact derivative proposal from supplied measured speed, no applied
        # feedback change. Integrate only eligible moving evaluation interval.
        vel=np.clip(-c['slow.ki']*avg[mask]*6,-c['slow.slew_deg_s'],c['slow.slew_deg_s'])
        proposal=float(np.trapezoid(vel,tt[mask]))
        transitions={}
        for label,edge in [('start',on),('stop',off)]:
            ix=d['valid']&(d['t']>=edge)&(d['t']<edge+5)
            transitions[label]={'q_abs_peak_deg_s':float(np.max(abs(d['rate_filtered_rad_s'][ix]))*a.DEG),
                                'u_abs_peak_nominal_nm':float(np.max(abs(d['torque_cmd_nm'][ix]))),
                                'wheel_abs_peak_rpm':float(np.max(abs(d['wheel_rpm'][ix])))}
        row={'name':n,'window_s':[sl,sh],'effective_start_s':float(tt[mask][0]),'effective_end_s':float(tt[mask][-1]),
             'max_binned_gap_s':float(np.max(np.diff(tt))), 'variants':variants,'quiet_admission_fraction':occupancy,
             'gate_selection':selection,'two_turn_window_seconds_percentiles':np.percentile(tt[mask]-back[mask],[0,50,100]).tolist(),
             'gated_two_turn_proposals_deg_10hz':gated_proposals,
             'unapplied_two_turn_proposal_deg':proposal,'proposal_peak_deg_s':float(np.max(abs(vel))),
             'proposal_slew_fraction':float(np.mean(abs(vel)>=c['slow.slew_deg_s'])), 'transitions':transitions}
        rows.append(row)
        visible=(tt>=on-5)&(tt<off+10)
        for lab,v in [('raw',wheel),('continuous LP 0.1 Hz',lp),('two-turn mean',avg)]:axs[0,col].plot(tt[visible]-on,v[visible],lw=.8,label=lab)
        ss=(s['t']>=on-5)&(s['t']<off+10)
        axs[1,col].plot(s['t'][ss]-on,s['slow_wheel_rad_s'][ss]*30/np.pi,lw=.8,label='Current reset LP')
        axs[1,col].plot(tt[visible]-on,lp[visible],lw=.8,label='Continuous LP')
        axs[2,col].plot(s['t'][ss]-on,s['slow_quiet_ms'][ss],lw=.8)
        for ax in axs[:,col]:ax.axvspan(sl-on,sh-on,color='green',alpha=.08);ax.axvline(off-on,c='orange',ls='--');ax.grid(alpha=.2);ax.set_xlabel('Seconds after rear enabled')
        axs[0,col].set_title(n)
    for ax,label in zip(axs[:,0],['Flywheel and bias estimates (rpm)','Reset vs continuous estimate (rpm)','Quiet timer (ms)']):ax.set_ylabel(label)
    axs[0,0].legend(fontsize=7);axs[1,0].legend(fontsize=7)
    fig.savefig(a.OUT/'moving_bias_diagnostics.png',dpi=130);plt.close(fig)
    paths=[a.OUT/n for n in ['audited_arrays.npz','A_repeat_arrays.npz','speed30_40_arrays.npz','results.json','A_repeat_results.json','speed30_40_results.json']]
    out={'records':rows,'method':'Measured-input causal signal replay only; no predicted closed-loop trajectories. Quiet threshold comparison uses actual recorded timer; no relaxed angle/rate protection. Raw 500 Hz samples binned at 50 Hz; auxiliary filter linearly interpolated for fit only. Cycle mean uses trailing time integration over two shaft revolutions; not absolute encoder phase.',
         'hashes':{p.name:a.digest(p) for p in paths}, 'firmware_read_sha256':a.digest(a.ROOT/'User/app_balance.c')}
    (a.OUT/'moving_next_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    for r in rows: print(json.dumps(r,indent=2))


if __name__=='__main__':main()
