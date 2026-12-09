"""Audited p22 plus prior C/B p21: two-frequency command-equivalent models.

All window combinations are sensitivity scenarios, never confidence intervals.
Raw captures, firmware and historical model ensembles are immutable inputs.
"""
from pathlib import Path
import sys,json,hashlib,importlib.util,itertools
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
BASE=Path(__file__).resolve().parent
OUT=BASE/'analysis'
sys.path.insert(0,str(ROOT/'tools'))
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.optimize import least_squares
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
impact=module('impact_joint',ROOT/'docs/research/impact_design_20261105/analyze_impact.py')
cb=module('cb_joint',ROOT/'experiments/2026-11-6_CB_p21/analyze_cb.py')
prior=impact.prior
DEG=180/np.pi
FREQ=np.array([.55,.7]);OM=2*np.pi*FREQ;DELTA=OM[1]**2-OM[0]**2
def span(x):return np.quantile(x,[0,.5,1]).tolist()
def pack(z):return dict(real=float(z.real),imag=float(z.imag),gain=float(abs(z)),phase_deg=float(np.angle(z,deg=True)))
def part(r,ch):
    a=r['fourier'][ch];return a.get('by_amplitude',{}).get('0.018',a)
def hs(r,ch):
    a=part(r,ch);return np.array(a['period_h_real'])+1j*np.array(a['period_h_imag'])
def hm(r,ch):
    a=part(r,ch);return complex(a['h_real'],a['h_imag'])
def plants(r,periods=True):
    h=hs if periods else hm
    q=h(r,'rate_rad_s')/DEG;w=h(r,'wheel_rpm')*np.pi/30;th=h(r,'roll_rad')/DEG;u=h(r,'torque_cmd_nm')
    return np.array([q/u,(w+q)/u,th/u])
def equivalent(p,om):
    q,w,th=p;A=-om*(1/q).imag
    return dict(A=float(A),Tq=float((1/q).real/A),
        Jwe=float((1/w).imag/om),Tw=float(-(1/w).real/(om*(1/w).imag)),
        angle_over_integrated_rate=pack(th*1j*om/q))
def fit(target):
    def expand(x):return np.r_[x[:6],0.,x[6]]
    def residual(x):
        q,w,th=prior.components(expand(x),1j*OM)
        e=(np.vstack([q,w,th])-target)/abs(target)
        return np.r_[e.real.ravel(),e.imag.ravel()]
    a=[-om*(1/p).imag for om,p in zip(OM,target[0])]
    j=(a[1]-a[0])/DELTA;g=a[0]-OM[0]**2*j
    fit=least_squares(residual,[g,j,.00852,.012,.019,1.,.003],
        bounds=([1,.1,.002,.00001,.00001,.5,.000001],[200,20,.02,.1,.1,1.5,.1]),
        x_scale='jac',ftol=1e-12,xtol=1e-12,gtol=1e-12,max_nfev=300)
    assert fit.success
    p=expand(fit.x);q,w,th=prior.components(p,1j*OM)
    err=abs(np.vstack([q,w,th])/target-1)
    return p,err
def cfg(name,k=100,low=12.5,fc=2.5,high=8):return dict(name=name,K=k,R=high,Rlow=low,shelf_hz=fc,V=.0036414/k)

def main():
    newpath=OUT/'phase/phase_blocks_summary.json'
    oldpath=ROOT/'experiments/2026-11-6_CB_p21/analysis/phase/phase_blocks_summary.json'
    previous=ROOT/'docs/research/cb_model_update_20261106/conditional_models.npz'
    raw=next(BASE.glob('*.csv'))
    source=[newpath,oldpath,previous]+[raw.with_suffix(ext) for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source}
    new=json.loads(newpath.read_text())[0];old=json.loads(oldpath.read_text());old.sort(key=lambda r:'_B_p21_' in r['name'])
    oldperiod=np.concatenate([plants(r) for r in old],axis=1);newperiod=plants(new)
    oldmean=np.mean([plants(r,False) for r in old],axis=0);newmean=plants(new,False)
    target=np.column_stack([oldmean,newmean]);center,center_err=fit(target)
    Aold=-OM[0]*(1/oldperiod[0]).imag;Anew=-OM[1]*(1/newperiod[0]).imag
    J=(Anew[None,:]-Aold[:,None])/DELTA;G=Aold[:,None]-OM[0]**2*J
    Aa=[-om*(1/q).imag for om,q in zip(OM,target[0])]
    nominal_J=(Aa[1]-Aa[0])/DELTA;nominal_G=Aa[0]-OM[0]**2*nominal_J
    fits=[];errors=[];pair_indices=[]
    for i,j in itertools.product(range(8),range(4)):
        p,e=fit(np.column_stack([oldperiod[:,i],newperiod[:,j]]));fits.append(p);errors.append(e);pair_indices.append([i,j])
    models=np.array(fits);errors=np.array(errors)
    # Repeat on phase means: each source/controller contributes A and B separately.
    phase_pairs=[]
    for r in old:
        for pa,pb in itertools.product(['A','B'],repeat=2):
            def phase_plant(rec,phase):
                h=lambda ch:complex(part(rec,ch)['by_phase'][phase]['h_real'],part(rec,ch)['by_phase'][phase]['h_imag'])
                return h('rate_rad_s')/DEG/h('torque_cmd_nm')
            a=-OM[0]*(1/phase_plant(r,pa)).imag;b=-OM[1]*(1/phase_plant(new,pb)).imag
            j=(b-a)/DELTA;phase_pairs.append(dict(source=r['name'],phase055=pa,phase070=pb,J=j,G=a-OM[0]**2*j))
    stress={}
    for eta in [.01,.02,.05]:
        jlo=(Anew.min()*(1-eta)-Aold.max()*(1+eta))/DELTA
        jhi=(Anew.max()*(1+eta)-Aold.min()*(1-eta))/DELTA
        stress[str(eta)]=dict(J=[jlo,jhi],G=[Aold.min()*(1-eta)-OM[0]**2*jhi,Aold.max()*(1+eta)-OM[0]**2*jlo])
    # Raw quality and high-frequency analysis, retaining contiguous samples only.
    lines,data,quality,end=load_audited(raw);meta=ConfigMetadata()
    for line in lines:meta.feed(line)
    assert meta.complete()
    assert all(line in lines for line in json.loads(raw.with_suffix('.config.json').read_text())['metadata'])
    for key in ['dynamic.k','dynamic.w','dynamic.rate_high','dynamic.rate_low','dynamic.cutoff_hz','filter.rate.cutoff_hz','dynamic.mode']:
        assert np.isclose(meta.values[key],dict(zip(['dynamic.k','dynamic.w','dynamic.rate_high','dynamic.rate_low','dynamic.cutoff_hz','filter.rate.cutoff_hz','dynamic.mode'],[100,.0036414,8,12.5,2.5,8,2]))[key])
    t=data['ident_tick']*.002;active=(data['run_id']>0)&np.isin(data['ident_phase'],[2,3,4])
    assert np.all(data['faults'][active]==0)
    bg=np.zeros(len(t),bool);steady=bg.copy()
    for block in new['blocks']:
        if 'phase' not in block:bg|=active&(t>=block['start_s'])&(t<block['end_s'])
    for period in new['periods']:steady|=active&(t>=period['start_s'])&(t<period['end_s'])
    extra=dict(config=meta.values,loss_fraction=quality['unavailable_transmitted']/end['samples'],
        max_gap_ms=float(np.diff(data['ms'][active]).max()),max_work_us=end['work_max_cycles']/170,
        command_max_nm=float(abs(data['torque_cmd_nm'][active]).max()),wheel_max_rpm=float(abs(data['wheel_rpm'][active]).max()),
        hf={label:{str(n):cb.hf(data,m,n) for n in [512,1024]} for label,m in [('background',bg),('steady',steady)]})
    C=cfg('C');candidates=[C,cfg('B',low=14,fc=1.5),cfg('F',low=14),cfg('E',low=15.5,fc=1.5),cfg('G',k=108,low=14,fc=1.5),cfg('L17',low=17,fc=1.5)]
    pre=np.load(previous)['members'];rr=prior.response(pre,[.7],C)
    pq,pw,pt=prior.components(pre,1j*OM[1]);pred=np.stack([rr['q'][:,0],(rr['w']-rr['q'])[:,0],(pt/rr['D'])[:,0],rr['u'][:,0]],axis=1)
    observed=np.array([hm(new,'rate_rad_s')/DEG,hm(new,'wheel_rpm')*np.pi/30,hm(new,'roll_rad')/DEG,hm(new,'torque_cmd_nm')])
    pe=abs(pred/observed[None,:]-1);maxerr=pe.max(axis=1)
    precheck=dict(count=len(pre),counts={str(b):int(sum(maxerr<=b)) for b in [.05,.1,.15]},
        max_error_range=span(maxerr),by_inertia=[dict(J=float(j),max_error=span(maxerr[pre[:,1]==j])) for j in np.unique(pre[:,1])])
    pred_candidates=[]
    for c in candidates:
        hc=hs(new,'rate_rad_s')/DEG;ht=hs(new,'roll_rad')/DEG
        den=1-(c['K']-C['K'])*ht-(prior.cf(c,1j*OM[1])-prior.cf(C,1j*OM[1]))*hc
        pred_candidates.append(dict(controller=c,ratio070=span(1/abs(den))))
    sim=[]
    durations=np.array([.05,.15,.30]*2);levels=np.array([.5]*3+[.8]*3)
    for allocation in ['sensor','actuator']:
        matrices=impact.plant_matrices(models,allocation)
        unit=impact.pulse_array(len(models),durations,np.ones((6,len(models))))
        unit_result=impact.simulate(matrices,C,unit,limited=False)
        pulses=impact.pulse_array(len(models),durations,levels[:,None]/unit_result['angle_peak_deg'])
        ref=None
        for c in candidates:
            F,_,_,_=impact.closed_discrete(matrices,c)
            stable=int(sum(np.max(abs(np.linalg.eigvals(F)),axis=1)<1))
            result=impact.simulate(matrices,c,pulses,limited=True)
            if ref is None:ref=result
            row=dict(controller=c,allocation=allocation,stable_count=stable,
                max_saturation_s=float(result['saturation_s'].max()),
                max_wheel_excursion_rpm=float(np.maximum(abs(result['wheel_min_rpm']),abs(result['wheel_max_rpm'])).max()),
                censored_count=int(result['recovery_censored'].sum()),
                ratios={k:span(result[k]/ref[k]) for k in ['angle_peak_deg','reverse_peak_deg','reverse_over_first','iae_deg_s','recovery_last_exit_s']})
            sim.append(row);print('SIM',allocation,c['name'],row['ratios'],flush=True)
    # Residual body lag at two frequencies; fitting is not independent validation.
    equivalents={name:dict(aggregate=equivalent(mean,om),periods=[equivalent(p,om) for p in periods.T]) for name,mean,periods,om in [('055',oldmean,oldperiod,OM[0]),('070',newmean,newperiod,OM[1])]}
    phase_A=plants(new)[:,:2].mean(axis=1);phase_B=plants(new)[:,2:].mean(axis=1)
    summary=dict(extra=extra,frequency_equivalents=equivalents,plant070=pack(newmean[0]),
        plant070_scatter=float(np.std(newperiod[0])/abs(np.mean(newperiod[0]))),
        plant070_phase_group_complex_difference=float(abs(phase_A[0]-phase_B[0])/((abs(phase_A[0])+abs(phase_B[0]))/2)),
        algebraic=dict(nominal_G=nominal_G,nominal_J=nominal_J,A055=span(Aold),A070=span(Anew),
            pair_J=span(J),pair_G=span(G),phase_pairs=phase_pairs,extra_A_error_stress=stress),
        common_model=dict(center=center.tolist(),center_complex_error=center_err.tolist(),parameter_ranges=[span(models[:,i]) for i in range(8)],
            window_fit_max_error=span(errors.max(axis=(1,2)))),
        prior_prediction_check=precheck,candidates=pred_candidates,simulations=sim,source_sha256=hashes,
        assumptions=['Command-equivalent, same local LTI plant across records and frequencies; first-order channel lags.',
            '32 paired windows are a deterministic envelope, not 32 independent experiments or a confidence interval.',
            'No physical COM, force calibration, high-frequency resonance or moving-bike dynamics identified.',
            'Common model uses relative complex least squares of q, absolute wheel and angle at two frequencies.',
            'Impulse simulations reuse previous force shape/limit definitions; recovery is final band exit, not first zero crossing.'])
    (OUT/'joint_results.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    np.savez_compressed(OUT/'two_frequency_models.npz',members=models,center=center,pair_indices=pair_indices,fit_relative_errors=errors,algebraic_J=J,algebraic_G=G)
    fig,ax=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for i,(vals,f) in enumerate([(Aold,.55),(Anew,.7)]):
        ax[0].plot(np.full(len(vals),f),vals,'o',label=f'{f:.2f} Hz')
    ax[0].set(xlabel='Frequency (Hz)',ylabel='A = Ge + omega^2 Je');ax[0].legend()
    ax[1].scatter(J.ravel(),G.ravel(),label='Algebraic window pairs',s=22)
    ax[1].scatter(models[:,1],models[:,0],marker='x',label='Common-lag fits')
    ax[1].set(xlabel='Command-equivalent Je',ylabel='Command-equivalent Ge');ax[1].legend(fontsize=8)
    ff=np.linspace(.15,1.5,400)
    for c in candidates[:4]:
        ex=impact.measured_external(models,ff,c)
        ax[2].plot(ff,np.median(abs(ex['theta']),axis=0)*DEG,label=c['name'])
    ax[2].set(xlabel='Frequency (Hz)',ylabel='Scenario median external angle / input');ax[2].legend()
    for a in ax:a.grid(alpha=.25)
    fig.suptitle('0.55 + 0.70 Hz: conditional model identification and disturbance predictions')
    fig.savefig(OUT/'joint_model.png',dpi=160);plt.close(fig)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==v for p,v in hashes.items())
    print('MODEL',summary['common_model'],'ALGEBRA',summary['algebraic'],flush=True)

if __name__=='__main__':main()
