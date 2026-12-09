"""Conditional two-frequency model update and held-out impact validation."""
import analyze_ident_bridge as a
import analyze_bridge as b
import numpy as np
from scipy.optimize import least_squares
import itertools
F=np.array([.55,.7]);S=2j*np.pi*F

def components(m):
    G,J,Jw,tq,tw=m[:5]
    return np.vstack([S/(G-J*S*S)/(1+tq*S),1/(Jw*S*(1+tw*S))])

def fit(target):
    aa=-S.imag*(1/target[0]).imag;j=(aa[1]-aa[0])/(S[1].imag**2-S[0].imag**2);g=aa[0]-S[0].imag**2*j
    init=[np.clip(g,1,150),np.clip(j,.2,15),.0085,.005,.018]
    def res(v):
        e=(components(v)-target)/abs(target)
        return np.r_[e.real.ravel(),e.imag.ravel()]
    r=least_squares(res,init,bounds=([1,.2,.003,.001,.001],[150,15,.02,.08,.08]),x_scale='jac',ftol=1e-12,xtol=1e-12,gtol=1e-12)
    assert r.success
    m=np.r_[r.x,1,0,.00280706549]
    return m,abs(components(m)/target-1)

def points(r,phase=None,amp=.018):
    pp=[p for p in r['periods'] if p['amp']==amp and (phase is None or p['phase']==phase)]
    # Ratio of reference-normalized means, not average of noisy Y/U ratios.
    u=np.mean([a.unpack(p['h']['torque_cmd_nm']) for p in pp]);q=np.mean([a.unpack(p['h']['rate_rad_s']) for p in pp]);w=np.mean([a.unpack(p['h']['wheel_rpm'])*np.pi/30 for p in pp])
    return np.array([q/u,(w+q)/u])

def main():
    records=[a.read(a.OUT/f'p{k}_frequency.json') for k in [21,22]]
    target=np.column_stack([points(r) for r in records]);center,error=fit(target)
    periods=[[p for p in r['periods'] if p['amp']==.018] for r in records]
    models=[];errors=[];algebra=[]
    for p,q in itertools.product(*periods):
        tar=np.array([[a.unpack(z['plant'][key]) for z in [p,q]] for key in ['q','omega']]);m,e=fit(tar);models.append(m);errors.append(e)
        aa=-S.imag*(1/tar[0]).imag;j=(aa[1]-aa[0])/(S[1].imag**2-S[0].imag**2);g=aa[0]-S[0].imag**2*j
        algebra.append([g,j])
    models=np.array(models);errors=np.array(errors)
    old=b.read(b.sim.OUT/'frozen_validation.json');rev=b.read(b.sim.OUT/'refined_validation.json')
    oldmodels=np.unique(np.vstack([old['frozen_models'],rev['revised_models']]),axis=0)
    olderrors=np.array([abs(components(m)/target-1) for m in oldmodels])
    checks=[]
    for phases in itertools.product(['A','B'],repeat=2):
        train=np.column_stack([points(r,p) for r,p in zip(records,phases)]);held=np.column_stack([points(r,'B' if p=='A' else 'A') for r,p in zip(records,phases)])
        m,_=fit(train);err=abs(components(m)/held-1)
        checks.append(dict(train=list(phases),model=m.tolist(),held_errors=err.tolist()))
    # Sensitivity to unmodelled damping: at only two frequencies D and delay
    # can trade off. Fit D>=0 with fixed delays instead of calling it identified.
    alternatives=[]
    for tq in [.001,.005,.01,.02,.03,.04]:
        def res(x):
            g,j,damp=x;pred=S/(g-j*S*S-damp*S)/(1+tq*S);e=pred/target[0]-1
            return np.r_[e.real,e.imag]
        r=least_squares(res,[center[0],center[1],1],bounds=([1,.2,0],[150,15,20]),x_scale='jac')
        alternatives.append(dict(tq=tq,G=float(r.x[0]),J=float(r.x[1]),D=float(r.x[2]),relative_errors=abs((S/(r.x[0]-r.x[1]*S*S-r.x[2]*S)/(1+tq*S))/target[0]-1).tolist()))
    # Conditional algebraic sensitivity budgets; not confidence intervals.
    aa=[-om*(1/a.unpack(p['plant']['q'])).imag for om,pp in zip(S.imag,periods) for p in pp]
    a0=np.array(aa[:4]);a1=np.array(aa[4:]);stress={}
    for eta in [.02,.05]:
        js=[];gs=[]
        for v0,v1 in itertools.product([a0.min()*(1-eta),a0.max()*(1+eta)],[a1.min()*(1-eta),a1.max()*(1+eta)]):
            j=(v1-v0)/(S[1].imag**2-S[0].imag**2);js.append(j);gs.append(v0-j*S[0].imag**2)
        stress[str(eta)]=dict(G=[min(gs),max(gs)],J=[min(js),max(js)])
    result=dict(center=center.tolist(),center_fit_error=error.tolist(),parameters=['Ge','Je','Jwe','tau_body','tau_wheel','angle_scale_placeholder','zero','angle_lag_placeholder'],
        members=models.tolist(),member_ranges=[a.span(models[:,i]) for i in range(8)],member_fit_max_errors=a.span(errors.max(axis=(1,2))),
        algebraic_ranges=[a.span(np.array(algebra)[:,i]) for i in range(2)],assumed_additional_A_error=stress,
        target=[[a.pack(z) for z in row] for row in target],held_phase=checks,damping_delay_sensitivity=alternatives,
        old_center_error=abs(components(old['frozen_models'][0])/target-1).tolist(),old_ensemble_best_max_error=float(olderrors.max(axis=(1,2)).min()),
        old_ensemble_under_10pct=int(sum(olderrors.max(axis=(1,2))<=.1)),
        assumptions='Equivalent command-unit model; high amplitude only; 16 window pairs not independent trials. Angle channel not fitted. tau_body lower bound 1ms is numerical/modeling choice, not measured latency. No physical COM identification.')
    np.savez_compressed(a.OUT/'identified_models.npz',center=center,members=models)
    a.write('identified_models.json',result)
    print('CENTER',center,'ERROR',error,'RANGES',result['member_ranges'],'OLD',result['old_center_error'],flush=True)
    print('HELD',checks,'DAMPING',alternatives,flush=True)
    # Independent six-push record: fitted ONLY to new p21/p22.
    d=dict(np.load(a.OUT/'bridge_arrays.npz'));r=dict(d=d,c=records[0]['config']);events=a.read(a.OUT/'bridge_results.json')['events']
    pool=np.vstack([center,models]);rows=[]
    fig,axs=a.plt.subplots(3,2,figsize=(13,10),layout='constrained')
    for e in events:
        for off in [.15,.3,.6]:
            ts,y,init=b.sim.simulate(r,e,off,pool,plant_step=.0005)
            mask=d['valid']&(d['t']>=ts[0])&(d['t']<=ts[-1]);actual=np.column_stack([d[k][mask] for k in ['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm']])
            pred=np.stack([np.column_stack([np.interp(d['t'][mask],ts,y[:,j,k]) for k in range(4)]) for j in range(len(pool))],axis=1)
            er=np.sqrt(np.mean((pred-actual[:,None,:])**2,axis=0));rows.append(dict(event=e['number'],offset=off,rate_nrmse=a.span(er[:,1]*b.DEG/e['q_initial_deg_s']),angle_rmse_deg=a.span(er[:,0]*b.DEG),wheel_rmse_rpm=a.span(er[:,2])))
            if off==.3 and e['number'] in [3,4]:
                col=e['number']-3
                for k in range(3):
                    shift=init['pretheta'] if k==0 else e['pre_rpm'] if k==2 else 0;scale=b.DEG if k<2 else 1;ax=axs[k,col]
                    ax.fill_between(ts-e['anchor_s'],(y[:,:,k].min(axis=1)-shift)*scale,(y[:,:,k].max(axis=1)-shift)*scale,alpha=.25,label='New two-frequency envelope')
                    ax.plot(d['t'][mask]-e['anchor_s'],(actual[:,k]-shift)*scale,color='black',label='Held-out measured push')
                    ax.plot(ts-e['anchor_s'],(y[:,0,k]-shift)*scale,label='New center');ax.grid(alpha=.2);ax.set_title(f'Push {e["number"]}')
        print('New model push',e['number'],flush=True)
    for ax,lab in zip(axs[:,0],['Angle from pre-push (deg)','LP8 rate (deg/s)','Wheel change (rpm)']):ax.set_ylabel(lab)
    for ax in axs[-1]:ax.set_xlabel('Seconds since peak')
    axs[0,0].legend(fontsize=8);fig.savefig(a.OUT/'new_model_push_validation.png',dpi=150);a.plt.close(fig)
    summary={str(off):a.span([x['rate_nrmse'][1] for x in rows if x['offset']==off]) for off in [.15,.3,.6]}
    a.write('new_model_push_validation.json',dict(rows=rows,summary=summary,assumptions='No push data fitted. Gyro integration in prediction; observer correction, sustained manual input and equilibrium changes excluded. All scores use actually received sample times.'))
    print('PUSH',summary)

if __name__=='__main__':main()
