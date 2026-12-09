"""Conditional model family anchored to C/B p21; never edits captures/firmware.

The inertia axis is a scenario, not a newly identified confidence interval.
Only the 0.55 Hz empirical controller changes are independent of that axis.
"""
from pathlib import Path
import importlib.util
import itertools
import json
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
spec = importlib.util.spec_from_file_location('impact', HERE.parent/'impact_design_20261105/analyze_impact.py')
impact = importlib.util.module_from_spec(spec)
spec.loader.exec_module(impact)
prior = impact.prior
SOURCE = ROOT/'experiments/2026-11-6_CB_p21/analysis/phase/phase_blocks_summary.json'
POOL = HERE.parent/'model_ensemble_20261102/model_members.npz'
W = .0036414
OMEGA = 2*np.pi*.55

def cfg(name, k=100., low=12.5, fc=2.5, high=8.):
    return dict(name=name, K=k, R=high, Rlow=low, shelf_hz=fc, V=W/k)

C = cfg('C')
B = cfg('B', low=14., fc=1.5)

def span(x):
    return np.quantile(np.asarray(x), [0,.5,1]).tolist()

def h(record, channel):
    p = record['fourier'][channel]['by_amplitude']['0.018']
    return np.array(p['period_h_real'])+1j*np.array(p['period_h_imag'])

def main():
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in [SOURCE, POOL]}
    records = json.loads(SOURCE.read_text())
    records.sort(key=lambda r: '_B_p21_' in r['name'])
    old = np.load(POOL)['relaxed']
    # Historical inertia endpoints plus central scenario and expanded stress endpoints.
    js = np.array([2.5, old[:,1].min(), np.median(old[:,1]), old[:,1].max(), 6.])
    models, labels, local, closure = [], [], [], []
    for r, controller in zip(records, [C,B]):
        q=h(r,'rate_rad_s')*np.pi/180
        th=h(r,'roll_rad')*np.pi/180
        wr=h(r,'wheel_rpm')*np.pi/30
        u=h(r,'torque_cmd_nm')
        # Absolute wheel = recorded relative wheel + body rate, as in feedback.
        pq,pw,pt=q/u,(wr+q)/u,th/u
        used=np.exp(-.002j*OMEGA)*wr+q
        residual=u-(1+controller['K']*th+prior.cf(controller,1j*OMEGA)*q+W*used)
        closure.extend(abs(residual/u).tolist())
        for i in range(4):
            tq=np.tan(np.pi/2-np.angle(pq[i]))/OMEGA
            a0=OMEGA*np.cos(np.pi/2-np.angle(pq[i]))/abs(pq[i])
            tw=np.tan(-np.pi/2-np.angle(pw[i]))/OMEGA
            jw=np.cos(-np.pi/2-np.angle(pw[i]))/(OMEGA*abs(pw[i]))
            ar=pt[i]*1j*OMEGA/pq[i]
            ta=-np.tan(np.angle(ar))/OMEGA
            alpha=abs(ar)*np.sqrt(1+(OMEGA*ta)**2)
            assert tq>0 and tw>0 and ta>0
            local.append(dict(source=controller['name'],period=i,A055=a0,Tq=tq,Jwe_absolute=jw,Tw=tw,alpha=alpha,Ta=ta))
            for j in js:
                p=np.array([a0-OMEGA**2*j,j,jw,tq,tw,alpha,0.,ta])
                assert p[0]>0
                aq,aw,at=prior.components(p,1j*OMEGA)
                assert np.allclose([aq.item(),aw.item(),at.item()],[pq[i],pw[i],pt[i]],rtol=1e-10)
                models.append(p);labels.append([controller['name'],i,float(j)])
    models=np.array(models)
    central=np.isin(models[:,1],js[1:4])
    # Revisit older higher-frequency data without treating closed-loop scatter
    # as plant-ratio scatter. Historical estimates are not used as exact gates.
    historical=[]
    for folder in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        path=ROOT/'experiments/2026-11-2_rate_filter/analysis'/folder/'summary.json'
        hashes[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        for r in json.loads(path.read_text())['records']:
            for q,u in zip(r['fourier']['rate_rad_s'],r['fourier']['torque_cmd_nm']):
                f=q['frequency_hz']
                if f<1: continue
                values=lambda a:np.array(a['period_h_real'])+1j*np.array(a['period_h_imag'])
                pq=values(q)*np.pi/180/values(u)
                qm=complex(q['h_real'],q['h_imag'])*np.pi/180/complex(u['h_real'],u['h_imag'])
                om=2*np.pi*f
                jj=(-om*(1/pq).imag-103.2)/(om**2-OMEGA**2)
                pm=prior.components(models,1j*om)[0][:,0]
                historical.append(dict(name=r['name'],frequency_hz=f,
                    aggregate_J_conditional_on_A055_1032=float((-om*(1/qm).imag-103.2)/(om**2-OMEGA**2)),
                    period_J_range=span(jj),plant_ratio_scatter=float(np.std(pq)/abs(np.mean(pq))),
                    aggregate_plant_gain=float(abs(qm)),aggregate_plant_phase_deg=float(np.angle(qm,deg=True)),
                    conditional_model_complex_error=span(abs(pm/qm-1))))
    ff=np.geomspace(.05,5,700)
    hf=np.linspace(20,30,201)
    base=impact.measured_external(models,ff,C)
    empirical=[]
    # Empirical transformations retain each measured window and use actual C/B gains.
    def empirical_ratio(c):
        ratios=[]
        for r,ref in zip(records,[C,B]):
            q=h(r,'rate_rad_s')*np.pi/180
            th=h(r,'roll_rad')*np.pi/180
            wr=h(r,'wheel_rpm')*np.pi/30
            def transform(target):
                return q/(1-(target['K']-ref['K'])*th-(prior.cf(target,1j*OMEGA)-prior.cf(ref,1j*OMEGA))*q)
            ratios.extend(abs(transform(c)/transform(C)))
        return span(ratios)
    grid=[]
    for k,low,fc,high in itertools.product([92.,96.,100.,104.,108.,112.],[12.5,14.,15.5,17.],[.8,1.5,2.5],[7.,8.]):
        c=cfg(f'K{k:g}_L{low:g}_F{fc:g}_H{high:g}',k,low,fc,high)
        ex=impact.measured_external(models,ff,c)
        roots=np.array([max(prior.poles(p,c)[0].real) for p in models])
        row=dict(controller=c,empirical_055_ratio=empirical_ratio(c),stable_models=int(sum(roots<0)),
                 maximum_pole_real=float(roots.max()),
                 hf_coefficient_ratio=span(abs((prior.cf(c,2j*np.pi*hf)+W)/(prior.cf(C,2j*np.pi*hf)+W))),
                 external_angle_peak_ratio=span(np.max(abs(ex['theta']),axis=1)/np.max(abs(base['theta']),axis=1)),
                 external_rate_peak_ratio=span(np.max(abs(ex['rate']),axis=1)/np.max(abs(base['rate']),axis=1)))
        grid.append(row)
    candidates=[C,B,cfg('E_L155_F15',low=15.5,fc=1.5),cfg('F_L14_F25',low=14.,fc=2.5),
                cfg('G_K108_L14_F15',k=108.,low=14.,fc=1.5),
                cfg('H_H7_L14_F15',low=14.,fc=1.5,high=7.),
                cfg('I_K96_L14_F15',k=96.,low=14.,fc=1.5),cfg('J_L17_F15',low=17.,fc=1.5)]
    simulations=[];recurrence_errors=[]
    # Identical force within each model/scenario/controller comparison.
    durations=np.array([.05,.15,.30,.05,.15,.30])
    levels=np.array([.5,.5,.5,.8,.8,.8])
    for allocation in ['sensor','actuator']:
        matrices=impact.plant_matrices(models,allocation)
        # Independently compare full discrete-state update with simulator's
        # ordered plant/filter/wheel updates, before limited scenarios.
        sub=tuple(v[[0,17,39]] for v in matrices)
        test=impact.pulse_array(3,[.15],np.full((1,3),.01),seconds=1.)
        for c in [C,B,candidates[2],candidates[4]]:
            F,_,D,Cout=impact.closed_discrete(sub,c)
            state=np.zeros((3,10));trace=[]
            for i,d in enumerate(test):
                if i%5==0: trace.append(np.einsum('mij,mj->mi',Cout,state))
                state=np.einsum('mij,mj->mi',F,state)+D*d[0,:,None]
            measured=impact.simulate(sub,c,test,limited=False,keep=True)['trajectories'][:,0]
            actual=measured[:,:,[1,0,2]]
            err=float(np.max(abs(actual-np.array(trace))))
            assert err<1e-9
            recurrence_errors.append(err)
        unit=impact.pulse_array(len(models),durations,np.ones((6,len(models))))
        linear=impact.simulate(matrices,C,unit,limited=False)
        impulses=levels[:,None]/linear['angle_peak_deg']
        pulses=impact.pulse_array(len(models),durations,impulses)
        reference=None
        for c in candidates:
            F,_,_,_=impact.closed_discrete(matrices,c)
            eigen=np.linalg.eigvals(F)
            result=impact.simulate(matrices,c,pulses,limited=True)
            if reference is None: reference=result
            row=dict(controller=c,allocation=allocation,discrete_stable_count=int(np.sum(np.max(abs(eigen),axis=1)<1)),
                     ratios={},max_saturation_s=float(result['saturation_s'].max()),
                     max_wheel_excursion_rpm=float(np.max(np.maximum(abs(result['wheel_min_rpm']),abs(result['wheel_max_rpm'])))),
                     censored_count=int(result['recovery_censored'].sum()),scenario_count=int(result['recovery_censored'].size))
            for key in ['angle_peak_deg','reverse_peak_deg','reverse_over_first','iae_deg_s','recovery_last_exit_s']:
                ratio=result[key]/reference[key]
                row['ratios'][key]=dict(expanded=span(ratio),historical_inertia=span(ratio[:,central]))
            simulations.append(row)
            print(allocation,c['name'],'peak',np.round(row['ratios']['angle_peak_deg']['expanded'],3),
                  'reverse',np.round(row['ratios']['reverse_peak_deg']['expanded'],3),
                  'recovery',np.round(row['ratios']['recovery_last_exit_s']['expanded'],3),flush=True)
    predictions=[]
    for j in js:
        subset=models[models[:,1]==j]
        pq,_,_=prior.components(subset,2j*np.pi*np.array([.7,1.,1.6]))
        rr=prior.response(subset,[.7],C)
        predictions.append(dict(J_scenario=float(j),G=span(subset[:,0]),
             A070=span(subset[:,0]+(2*np.pi*.7)**2*j),
             Pq070_gain=span(abs(pq[:,0])),Pq070_phase_deg=span(np.angle(pq[:,0],deg=True)),
             C070_rate_peak_deg_s=span(abs(rr['q'][:,0])*.018*180/np.pi)))
    # Algebraic uncertainty propagation for two-frequency inertia identification.
    delta=(2*np.pi*.7)**2-OMEGA**2
    information=dict(delta_omega_squared=delta,
        worst_J_error_if_each_A_has_1pct_error=(103.2+135.)*.01/delta,
        worst_J_error_if_each_A_has_2pct_error=(103.2+135.)*.02/delta)
    summary=dict(model_count=len(models),historical_inertia_model_count=int(central.sum()),inertia_scenarios=js.tolist(),
        parameter_order=['Ge','Je','Jwe_absolute','Tq','Tw','alpha','Tzero','Tpole'],
        model_parameter_ranges=[span(models[:,i]) for i in range(8)],local_estimates=local,
        feedback_closure_relative_error=span(closure),grid=grid,simulations=simulations,
        candidate_empirical=[dict(controller=c,ratio=empirical_ratio(c),hf_ratio=span(abs((prior.cf(c,2j*np.pi*hf)+W)/(prior.cf(C,2j*np.pi*hf)+W)))) for c in candidates],
        predictions_070=predictions,information=information,source_sha256=hashes,
        historical_frequency_audit=historical,recurrence_absolute_errors=recurrence_errors,
        interpretation=['40 conditional models: eight measured windows times five assumed inertia values. No statistical probabilities.',
            'New models exactly interpolate each local deembedded point; that interpolation is not independent validation.',
            'Historical inertia endpoints are inherited hypotheses; 2.5 and 6 are deliberate extrapolation stress scenarios.',
            'First-order angle lag is a minimum-order continuation of one complex point; not uniquely identified.',
            'High-frequency metric is controller coefficient only, not measured vibration or stability.',
            'Pulse normalization uses C unlimited 0.5/0.8 deg; simulated forcing is not physical force calibration.',
            'No high-frequency resonance, autonomous oscillation, back-EMF derating, travel/steering dynamics, or motor current loop included.'])
    (HERE/'results.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    np.savez_compressed(HERE/'conditional_models.npz',members=models,historical_inertia_mask=central,labels=np.array(labels,dtype=str))
    fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
    for j in js:
        m=models[models[:,1]==j]
        x=np.array([.55,.7]);pq,_,_=prior.components(m,2j*np.pi*x)
        axes[0].plot(x,np.median(abs(pq),axis=0),'.-',label=f'J={j:.2f}')
    axes[0].set(xlabel='Frequency (Hz)',ylabel='Plant rate / command (rad/s)/nominal Nm');axes[0].legend(fontsize=8)
    for c in candidates[:6]:
        ex=impact.measured_external(models,ff,c)
        axes[1].plot(ff,np.median(abs(ex['theta']),axis=0)*180/np.pi,label=c['name'])
        axes[2].semilogx(hf,abs((prior.cf(c,2j*np.pi*hf)+W)/(prior.cf(C,2j*np.pi*hf)+W)),label=c['name'])
    axes[1].set(xlabel='Frequency (Hz)',ylabel='Scenario median external angle / input',xlim=(.1,2));axes[1].legend(fontsize=7)
    axes[2].set(xlabel='Frequency (Hz)',ylabel='Controller rate coefficient / C');axes[2].legend(fontsize=7)
    for ax in axes: ax.grid(alpha=.25)
    fig.suptitle('Conditional model update: measured anchor, inertia scenarios, controller tradeoffs')
    fig.savefig(HERE/'comparison.png',dpi=160);plt.close(fig)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==v for p,v in hashes.items())
    print('Closure',span(closure),'Grid',len(grid),'Models',len(models),flush=True)

if __name__=='__main__': main()
