"""Retrospective model compatibility and conditional controller design.

Keep old pool immutable. Bounds are explicitly chosen engineering scenarios,
not confidence regions. Continuous poles approximate sampled control; exact
bilinear gyro response used for measured-frequency feedback transformations.
"""
from pathlib import Path
import json
import itertools
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
OLD=ROOT/'experiments/2026-11-2_rate_filter/analysis'
NEW=ROOT/'experiments/2026-11-3_phase_blocks/analysis'
K0=104.04
R0=9.
V=.00005
W0=K0*V
WC=1000*np.tan(np.pi*8*.002)


def filt(f):
    z=np.exp(-2j*np.pi*np.asarray(f)*.002)
    return .04789820313*(1+z)/(1-.90420359374*z)


def components(p,f):
    p=np.atleast_2d(p);s=2j*np.pi*np.asarray(f)[None,:]
    g,j,jw,tq,tw,a,tz,tp=[p[:,i,None] for i in range(8)]
    q=s/((g-j*s*s)*(1+tq*s));w=1/(jw*s*(1+tw*s))
    th=q/s*a*(1+tz*s)/(1+tp*s)
    return q,w,th


def response(p,f,K=K0,R=R0,digital=True):
    q,w,th=components(p,f);s=2j*np.pi*np.asarray(f)
    F=filt(f) if digital else WC/(s+WC)
    D=1-K*th-R*F*q-K*V*w
    return dict(q=q/D,w=w/D,u=1/D,external_q=-q*(1-K*V*w)/D,
                external_theta=-q*(1-K*V*w)/(s*D),
                external_w=-w*(K*th+R*F*q)/D,D=D)


def polys(p,K,R,filtered=True):
    g,j,jw,tq,tw,a,tz,tp=p
    b=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
    w=np.polymul([jw,0],[tw,1]);th=a*np.array([tz,1]);q=np.polymul([1,0],[tp,1])
    n,d=([WC],[1,WC]) if filtered else ([1],[1])
    out=np.polymul(np.polymul(b,w),d)
    out=np.polyadd(out,-K*np.polymul(np.polymul(th,w),d))
    out=np.polyadd(out,-R*np.polymul(np.polymul(q,w),n))
    out=np.polyadd(out,-K*V*np.polymul(b,d))
    return np.trim_zeros(out,'f'),b,w,np.array(n),np.array(d)


def decay(p,K,R):
    return float(-max(np.roots(polys(p,K,R)[0]).real))


def measured_points():
    points=[]
    for folder in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        for r in json.loads((OLD/folder/'summary.json').read_text())['records']:
            for i,q in enumerate(r['fourier']['rate_rad_s']):
                points.append(point(r,q['frequency_hz'],{k:v[i] for k,v in r['fourier'].items()},False))
    for r in json.loads((NEW/'phase_blocks_summary.json').read_text()):
        points.append(point(r,r['schedule']['frequency_hz'],r['fourier'],True))
    return points


def point(r,f,channels,new):
    def h(k):
        v=channels[k];return complex(v['h_real'],v['h_imag'])
    def periods(k):
        v=channels[k];return np.array(v['period_h_real'])+1j*np.array(v['period_h_imag'])
    q=h('rate_rad_s')*np.pi/180;u=h('torque_cmd_nm');th=h('roll_rad')*np.pi/180
    w=h('wheel_rpm')*np.pi/30+q
    qp=periods('rate_rad_s')*np.pi/180;wp=periods('wheel_rpm')*np.pi/30+qp
    return dict(name=r['name'],f=f,Hq=q,Hw=w,Ht=th,Hu=u,Pq=q/u,Pw=w/u,
                qp=qp,wp=wp,tp=periods('roll_rad')*np.pi/180,
                scatter=channels['rate_rad_s']['relative_period_scatter'],new=new)


def empirical(candidate,points):
    K,R=candidate; rows=[]
    for p in points:
        den=1-(K-K0)*p['tp']-(R-R0)*filt(p['f'])*p['qp']-(K-K0)*V*p['wp']
        mean_den=1-(K-K0)*p['Ht']-(R-R0)*filt(p['f'])*p['Hq']-(K-K0)*V*p['Hw']
        rr=1/abs(den)
        rows.append(dict(name=p['name'],frequency_hz=p['f'],mean_ratio=float(1/abs(mean_den)),
                         period_ratios=rr.tolist(),min_ratio=float(rr.min()),max_ratio=float(rr.max()),
                         baseline_scatter=p['scatter']))
    return rows


def stress_pole(p,K,R,sc,filtered=True):
    amp,zeta,lag,fr,beta,eta=sc
    base,b,w,n,d=polys(p,K,R,filtered)
    wr=2*np.pi*fr;c=amp*2*zeta*wr
    ed=np.polymul([1,2*zeta*wr,wr*wr],[lag,1])
    fb=np.polyadd(R*np.polymul([1,0],n),np.polymul([eta*K*V,beta*K],d))
    poly=np.polyadd(np.polymul(base,ed),-c*np.polymul(np.polymul(b,w),fb))
    return float(-max(np.roots(np.trim_zeros(poly,'f')).real))


def main():
    points=measured_points()
    pool=np.load(OUT.parent/'model_ensemble_20261102/model_members.npz')['relaxed']
    # Strong H at .55 from both new phase orders, existing mid-band H; retain
    # uncertain .7 and 3Hz as diagnostics, never narrow constraints.
    constraints=[p for p in points if (p['new'] and p['f']==.55) or 1<p['f']<3]
    errors=[];tol=[];details=[]
    for p in constraints:
        q,w,t=components(pool,[p['f']]);hh=response(pool,[p['f']])['q'][:,0]
        hs=max(.20,p['scatter']) if p['new'] else max(.35,p['scatter'])
        # Empirical floors include mismatch beyond nominal fit sensitivity.
        body_tol=.20 if p['new'] else .30
        wheel_tol=.10
        ee=np.column_stack([abs(hh/p['Hq']-1),abs(q[:,0]/p['Pq']-1),abs(w[:,0]/p['Pw']-1)])
        errors.append(ee);tol.append([hs,body_tol,wheel_tol])
        details.append(dict(name=p['name'],f=p['f'],Hq_tol=hs,Pq_tol=body_tol,Pw_tol=wheel_tol))
    errors=np.concatenate(errors,axis=1);tol=np.concatenate(tol)
    normalized=np.max(errors/tol,axis=1)
    margins=np.array([decay(p,K0,R0) for p in pool])
    counts={str(factor):int(np.sum((normalized<=factor)&(margins>0))) for factor in [0.75,1.,1.25,1.5]}
    keep=(normalized<=1)&(margins>0);members=pool[keep]
    if not len(members):raise RuntimeError('No compatible old members; do not widen silently')
    np.savez(OUT/'compatible_models.npz',members=members,old_pool_indices=np.flatnonzero(keep))
    print('Compatibility',counts,'kept',len(members),flush=True)
    # Verify symbolic denominator at ordinary and high frequency; distinct from
    # checking stability. Exact sampled gyro response used separately above.
    for p in members[::max(1,len(members)//6)]:
        for K,R in [(K0,R0),(110,9.5)]:
            poly,b,w,n,d=polys(p,K,R)
            for f in [.55,2.2,23.4]:
                s=2j*np.pi*f
                assert np.allclose(np.polyval(poly,s)/(np.polyval(b,s)*np.polyval(w,s)*np.polyval(d,s)),response(p,[f],K,R,False)['D'][0,0])
    freq=np.unique(np.r_[np.geomspace(.15,3,320),.55,.7,1.6,2.2,3])
    base=response(members,freq)
    base_peaks={k:np.max(abs(base[k]),axis=1) for k in ['q','external_q','external_theta','w','external_w','u']}
    grid=[]
    for K,R in itertools.product(sorted(set(np.arange(90,121,2).tolist()+[K0])),np.arange(8,10.001,.25)):
        rr=response(members,freq,K,R)
        mm=np.array([decay(p,K,R) for p in members])
        metrics={k:(np.max(abs(rr[k]),axis=1)/base_peaks[k]) for k in base_peaks}
        row=dict(K=float(K),R=float(R),roll_P=float(K/R),speed_P=V,
            stable_count=int(sum(mm>0)),count=len(mm),min_decay=float(mm.min()),
            min_decay_ratio=float(np.min(mm/margins[keep])),
            high_rate_feedback_ratio=float(R/R0),
            ratios={k:[float(v.min()),float(np.median(v)),float(v.max())] for k,v in metrics.items()})
        row['worst_motion_score']=max(row['ratios'][k][-1] for k in ['q','external_q','external_theta'])
        grid.append(row)
    selected=[('A',K0,9),('D_half',K0,9.5),('D_one',K0,10),
              ('K_up',110,9),('K_down',100,9),('mixed',110,9.5),('soft_damped',96,10)]
    candidates=[]
    # Three representatives span feasible model scores/parameter directions.
    scale=np.std(members,axis=0);scale[scale<1e-12]=1
    center=int(np.argmin(np.sum(((members-np.median(members,axis=0))/scale)**2,axis=1)))
    repids=list(dict.fromkeys([center,int(np.argmin(members[:,1])),int(np.argmax(members[:,1]))]))
    scenarios=[]
    for ri in repids:
        p=members[ri];ql,wl,tl=components(p,[.55,.7]);sl=2j*np.pi*np.array([.55,.7])
        h0=response(p,[.55,.7])['q']
        for sc in itertools.product([.06,.10,.16,.24],[.02,.05,.10],[0,.002,.005],[22.,23.5,25.],[0.,1.],[0.,1.]):
            amp,zz,lag,fr,beta,eta=sc;wr=2*np.pi*fr
            delta=amp*2*zz*wr*sl/((sl*sl+2*zz*wr*sl+wr*wr)*(1+lag*sl))
            h=(ql+delta)/(1-K0*(tl+beta*delta/sl)-9*filt([.55,.7])*(ql+delta)-W0*(wl+eta*delta))
            if np.max(abs(h/h0-1))>.10:continue
            # Conditional stress family matches stable baseline hypothesis and
            # raw R11 instability direction. This is NOT fitting the HF plant.
            dbase=stress_pole(p,K0,9,sc)
            if dbase<=0 or stress_pole(p,K0,9,sc,False)<=0 or stress_pole(p,K0,11,sc,False)>=0:continue
            scenarios.append((ri,sc))
    print('HF conditional scenarios',len(scenarios),flush=True)
    for name,K,R in selected:
        rr=response(members,freq,K,R)
        baseq=abs(base['q']);newq=abs(rr['q'])
        row=next(g.copy() for g in grid if g['K']==K and g['R']==R)
        row.update(name=name,empirical=empirical((K,R),points),
            low_peak_frequency_range=[float(freq[np.argmax(newq,axis=1)].min()),float(freq[np.argmax(newq,axis=1)].max())],
            high_stress_total=len(scenarios),high_stress_stable=sum(stress_pole(members[ri],K,R,sc)>0 for ri,sc in scenarios))
        # Do not let a threshold-sensitive 24-member screen manufacture robust
        # performance. Repeat named candidates on broader pools, without refit.
        row['pool_sensitivity']={}
        for label,mask in [('1.25x',(normalized<=1.25)&(margins>0)),
                           ('1.5x',(normalized<=1.5)&(margins>0)),
                           ('all_old',margins>0)]:
            ps=pool[mask];bb=response(ps,freq);cc=response(ps,freq,K,R)
            mm=np.array([decay(p,K,R) for p in ps])
            row['pool_sensitivity'][label]=dict(count=len(ps),stable_count=int(sum(mm>0)),min_decay=float(mm.min()),
                peak_ratios={k:[float(v) for v in (np.min(vv),np.max(vv))]
                    for k in base_peaks for vv in [np.max(abs(cc[k]),axis=1)/np.max(abs(bb[k]),axis=1)]})
        mode=[]
        for p in members:
            roots=np.roots(polys(p,K,R)[0])
            pairs=[v for v in roots if 1<v.imag<15]
            if pairs:
                v=max(pairs,key=lambda v:v.real)
                mode.append([-v.real,v.imag/(2*np.pi),-v.real/abs(v)])
        row['low_mode_decay_frequency_damping_ranges']=[np.min(mode,axis=0).tolist(),np.max(mode,axis=0).tolist()] if mode else None
        candidates.append(row)
        print(name,'score',row['worst_motion_score'],'peak band',row['low_peak_frequency_range'],
              'HF',row['high_stress_stable'],'/',row['high_stress_total'],flush=True)
    best=sorted([r for r in grid if r['stable_count']==r['count'] and r['R']<=9.5
                 and r['ratios']['w'][-1]<=1.1 and r['ratios']['external_w'][-1]<=1.1
                 and r['ratios']['u'][-1]<=1.1 and r['min_decay_ratio']>=.9],
                key=lambda r:r['worst_motion_score'])[:10]
    result=dict(method='Old frozen 524-model pool checked against LP8 measurements; empirical floors are design choices, not confidence regions.',
        constraints=details,compatibility_counts=counts,total_old=len(pool),kept=len(members),
        retained_parameter_min=members.min(axis=0).tolist(),retained_parameter_max=members.max(axis=0).tolist(),
        representatives=[dict(index=ri,parameters=members[ri].tolist()) for ri in repids],
        hf_scenarios=[dict(representative=ri,amplitude=sc[0],zeta=sc[1],lag_s=sc[2],frequency_hz=sc[3],beta=sc[4],eta=sc[5]) for ri,sc in scenarios],
        candidates=candidates,grid=grid,restricted_shortlist=best,
        caveats=['Finite assumed families; empirical compatibility is not identified robust uncertainty or statistical confidence.',
                 'Raw R11 failure constrains direction only; stress scenarios are hypothetical, not identified modes.',
                 'Pole checks use continuous prototype and no whole-loop delay; no sampled-data/hardware stability guarantee.',
                 'Every high-frequency stress scenario is conditioned on assumed baseline stability; stable count not probability.',
                 'Weak .7 and 3Hz observations retained as diagnostics, not deleted or used as precise constraints.',
                 'External-body disturbance channels assume ideal reaction torque topology with equivalent dynamics; they have not been experimentally identified.',
                 'Constant sensor/reference offset affects wheel operating point; speed P held fixed, no new momentum management.',
                 'No saturation, deadzone, friction or autonomous-oscillation model; amplitude dependence unverified.'])
    background=json.loads((NEW/'review/model_and_background_check.json').read_text())['records']
    result['background_band_diagnostic']=[]
    for r in background:
        windows=[dict(label=v['label'],start_s=v['start_s'],
                     fourier_band_rms_03_1_deg_s=float(np.sqrt(np.sum(np.array(v['amplitudes_deg_s'])**2)/2)))
                 for v in r['spectral_windows']]
        result['background_band_diagnostic'].append(dict(name=r['name'],windows=windows))
    # Closed-loop algebra is a data-audit identity, not independent plant proof.
    result['controller_closure']=[dict(name=p['name'],f=p['f'],
        relative_error=float(abs((1+K0*p['Ht']+R0*filt(p['f'])*p['Hq']+W0*p['Hw'])/p['Hu']-1))) for p in points]
    (OUT/'design_results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(2,2,figsize=(13,9),layout='constrained')
    for name,K,R in selected[:6]:
        rr=response(members,freq,K,R)
        axes[0,0].plot(freq,np.median(abs(rr['q']),axis=0)*180/np.pi,label=name)
        axes[0,1].plot(freq,np.median(abs(rr['q'])/abs(base['q']),axis=0),label=name)
    axes[0,0].set_ylabel('Gyro / motor injection (deg/s)/Nm');axes[0,1].set_ylabel('Median member ratio to A')
    for ax in axes[0]:ax.set_xlabel('Hz');ax.legend(fontsize=8);ax.grid(alpha=.25)
    for name,K,R in selected[1:6]:
        e=empirical((K,R),points)
        strong=[v for v in e if v['name'] in ('A_lp8_p17','A_lp8_p19')]
        weak=[v for v in e if v['name'] in ('A_lp8_p18','A_lp8_p20')]
        for ax,rows in zip(axes[1],[strong,weak]):
            vals=np.concatenate([v['period_ratios'] for v in rows])
            color=plt.rcParams['axes.prop_cycle'].by_key()['color'][[s[0] for s in selected].index(name)]
            ax.plot([name]*len(vals),vals,'o',alpha=.6,color=color)
    axes[1,0].set_title('Measured .55 Hz: eight periods');axes[1,1].set_title('Weak .70 Hz: eight periods, diagnostics only')
    for ax in axes[1]:ax.axhline(1,color='gray',ls='--');ax.set_ylabel('Conditional new/A response');ax.grid(alpha=.25)
    fig.suptitle('Conditional design comparisons: assumed models and measured-frequency identities')
    fig.savefig(OUT/'design_comparison.png',dpi=150);plt.close(fig)
    print('Shortlist',[(x['K'],x['R'],round(x['worst_motion_score'],3)) for x in best],flush=True)


if __name__=='__main__':main()
