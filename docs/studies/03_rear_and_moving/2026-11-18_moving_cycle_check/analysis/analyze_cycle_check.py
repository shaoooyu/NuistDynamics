"""Audit actual 20->30 rpm sequence; no return-to-20 interval assumed."""
from pathlib import Path
import sys,json
import numpy as np
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent;EXP=OUT.parent
PREV=EXP.parent/'2026-11-18_moving_compare/analysis'
sys.path.insert(0,str(PREV))
import analyze_compare as a
from analyze_speed30_40 import load_audited_new,order_analysis
from analyze_order_and_state import linear_fit
from analyze_moving_next import meanfit


def main():
    paths=sorted(EXP.glob('*.quality.json'));excluded=[];sources=[]
    for qp in paths:
        p=qp.with_name(qp.name.replace('.quality.json','.csv'));q=a.read(qp)
        hashes={x.name:a.digest(x) for x in EXP.glob(p.stem+'.*') if x.is_file()}
        if q['received_samples']<20000:
            excluded.append({'file':p.name,'quality':q,'hashes':hashes,'reason':'Short setup capture, not the completed moving sequence'});continue
        sources.append((p,hashes))
    assert len(sources)==1
    p,hashes=sources[0]
    d,(m,s,e),meta,q,end,audit=load_audited_new(p);c=meta.values
    fresh=(m['flags'].astype(int)&67)==67;en=(m['flags'].astype(int)&8)!=0
    ev=[dict(t=float(t),event=int(v),a=int(aa),b=int(bb),c=int(cc)) for t,v,aa,bb,cc in zip(e['t'],e['event'],e['a'],e['b'],e['c']) if v in [1,2,4,6]]
    on=next(x['t'] for x in ev if x['event']==1 and x['b']&8)
    transition=next(x['t'] for x in ev if x['event']==1 and x['t']>on and x['b']&8)
    j=np.flatnonzero((m['t']>transition)&~en)[0];off=float(m['t'][j]);off_bounds=m['t'][[j-1,j]].tolist()
    assert np.all(m['rear_target_rpm'][en&(m['t']<transition)]==20)
    assert np.all(m['rear_target_rpm'][en&(m['t']>transition)]==30)
    blast=float(d['t'][d['valid']][-1])
    windows={'pre':(on-25,on-10),'rpm20':(on+5,on+20),'rpm30':(transition+5,transition+20),'post':(off+10,off+25)}
    results={k:a.summarize(d,m,s,c,*v) for k,v in windows.items()}
    orders={};periods={};sens={};bias={}
    for name,edge in [('rpm20',on),('rpm30',transition)]:
        lo,hi=windows[name];orders[name],_=order_analysis(d,m,lo,hi);periods[name]=a.periodic(d,lo,hi)
        sens[name]=[{**{'shift_s':shift},**{k:ww[k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','slow_direct']}}
                    for shift in [3,5,7] for ww in [a.summarize(d,m,s,c,edge+shift,edge+shift+15)]]
    # On this independently collected run, test two-turn bias estimation using
    # positive measured speed history across the 20->30 transition.
    mt=m['t'][fresh&en&(m['t']>=on+5)];mr=m['rear_actual_rpm'][fresh&en&(m['t']>=on+5)]
    assert np.all(mr>0)
    phase=np.r_[0,np.cumsum((mr[1:]+mr[:-1])*.5*np.diff(mt)*2*np.pi/60)]
    tt,ys=a.feedback.bin_data(d,d['valid'],[d['wheel_rpm']]);wheel=ys[:,0]
    ph=np.interp(tt,mt,phase,left=np.nan,right=np.nan);integ=np.r_[0,np.cumsum((wheel[1:]+wheel[:-1])*.5*np.diff(tt))]
    avg=np.full(len(tt),np.nan);ii=np.flatnonzero(np.isfinite(ph)&(ph>=4*np.pi));back=np.interp(ph[ii]-4*np.pi,phase,mt)
    avg[ii]=(integ[ii]-np.interp(back,tt,integ))/(tt[ii]-back)
    for name,edge in [('rpm20',on),('rpm30',transition)]:
        ix=(tt>=edge+12)&(tt<edge+24)&np.isfinite(avg)
        raw=meanfit(tt[ix],wheel[ix],ph[ix]);smooth=meanfit(tt[ix],avg[ix],ph[ix])
        bias[name]={'window_s':[edge+12,edge+24],'raw':raw,'two_turn':smooth,'half_order_reduction':1-smooth['half_order_amplitude']/raw['half_order_amplitude']}
    trans={}
    for label,edge in [('rear_start',on),('20_to_30',transition),('rear_disable',off)]:
        ix=d['valid']&(d['t']>=edge)&(d['t']<edge+5)
        mi=fresh&(m['t']>=edge)&(m['t']<edge+5)
        trans[label]={'q_abs_peak_deg_s':float(np.max(abs(d['rate_filtered_rad_s'][ix]))*a.DEG),
                      'u_abs_peak_nominal_nm':float(np.max(abs(d['torque_cmd_nm'][ix]))),'wheel_abs_peak_rpm':float(np.max(abs(d['wheel_rpm'][ix]))),
                      'rear_min_max_rpm':[float(np.min(m['rear_actual_rpm'][mi])),float(np.max(m['rear_actual_rpm'][mi]))]}
    old=a.read(PREV/'speed30_40_results.json')['records'][0]['config']
    out={'file':p.name,'hashes':hashes,'excluded':excluded,'quality':q,'end':end,'audit':audit,'config':c,
         'config_differences_vs_previous_A':{k:[old[k],v] for k,v in c.items() if old[k]!=v},
         'events':ev,'rear_on_s':on,'transition_s':transition,'rear_off_snapshot_s':off,'rear_off_bounds_s':off_bounds,'balance_last_s':blast,
         'windows':results,'periodic':periods,'orders':orders,'window_sensitivity':sens,'bias_validation':bias,'transitions':trans,
         'full_valid':a.summarize(d,m,s,c,float(d['t'][d['valid']][0]),blast+.001),
         'missing_pct':q['unavailable_transmitted']/end['samples']*100,'fault_values':np.unique(d['faults']).tolist(),
         'commands':[json.loads(x) for x in p.with_suffix('.commands.jsonl').read_text(encoding='utf8').splitlines() if x]}
    arrays={**d,**{'motion_'+k:v for k,v in m.items()},**{'slow_'+k:v for k,v in s.items()},**{'event_'+k:v for k,v in e.items()}}
    np.savez_compressed(OUT/'cycle_arrays.npz',**arrays)
    fig,axs=plt.subplots(6,1,figsize=(13,13),sharex=True,layout='constrained')
    ids=np.flatnonzero(d['valid'])[::4]
    for ax,key,unit in zip(axs[:3],['observer_estimate_rad','rate_filtered_rad_s','torque_cmd_nm'],[a.DEG,a.DEG,1]):ax.plot(d['t'][ids],d[key][ids]*unit,lw=.7)
    axs[3].plot(tt,wheel,lw=.7,label='Flywheel');axs[3].plot(tt,avg,lw=1.2,label='Trailing two-turn mean');axs[3].legend()
    axs[4].plot(m['t'][fresh],m['rear_actual_rpm'][fresh],lw=.7,label='Actual');axs[4].plot(m['t'],np.where(en,m['rear_target_rpm'],0),ls='--',lw=.8,label='Enabled target; zero marks disabled');axs[4].legend()
    si=(s['slow_flags'].astype(int)&1)!=0;axs[5].plot(s['t'][si],s['slow_applied_rad'][si]*a.DEG,lw=.8)
    for ax,lab in zip(axs,['Observer (deg)','LP8 rate (deg/s)','Command (nominal Nm)','Flywheel (rpm)','Rear shaft (rpm)','Slow reference (deg)']):
        ax.set_ylabel(lab);ax.grid(alpha=.25)
        for t in [on,transition,off]:ax.axvline(t,c='gray',ls='--',lw=.7)
        for key in ['rpm20','rpm30']:ax.axvspan(*windows[key],color='green',alpha=.08)
        ax.set_xlim(0,blast)
    axs[0].set_title('Actual sequence: stationary -> 20 rpm -> 30 rpm -> rear disabled');axs[-1].set_xlabel('Capture time (s)')
    fig.savefig(OUT/'cycle_overview.png',dpi=135);plt.close(fig)
    for name,h in hashes.items():assert a.digest(EXP/name)==h,name
    (OUT/'cycle_results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps({k:out[k] for k in ['rear_on_s','transition_s','rear_off_bounds_s','balance_last_s','config_differences_vs_previous_A','missing_pct','transitions','bias_validation']},indent=2))
    for name,w in results.items():
        print(name,json.dumps({k:w[k] for k in ['qf_rms_deg_s','roll_detrended_rms_deg','torque_rms_nominal_nm','wheel_abs_p95_rpm','wheel_mean_rpm','slow_direct','rear_actual_rpm']}))
    print('PERIODS',json.dumps(periods));print('ORDERS',json.dumps(orders))


if __name__=='__main__':main()
