"""Explain prospective prediction failure and compare DYN1 K candidates.

Keep W fixed to separate the angle coefficient from momentum feedback. New
single-frequency observations update local tests, not a fictitious full plant
identification. Hypothetical perturbations do not constitute confidence bounds.
"""
from pathlib import Path
import importlib.util
import json
import itertools
import numpy as np

BASE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('validation_tools',BASE/'analyze_validation_20261104.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
OUT=v.OUT


def main():
    s=2j*np.pi*.55;lag=np.exp(-.002*s);K=104.04;W=K*35e-6
    phase=v.read(OUT/'phase/R85_V35_p17_blocks.json')
    old=[r for r in v.read(BASE.parent/'2026-11-3_phase_blocks/analysis/phase_blocks_summary.json') if r['schedule']['frequency_hz']==.55]
    q,t,w,u=v.channels(phase);pq,pt,pw=q/u,t/u,w/u
    qp,tp,wp,up=v.channels(phase,True)
    C=v.design.cf(v.design.BASE,s)
    def rebuilt(a,b,c):
        den=1-K*b-(C+W*(1-lag))*a-W*lag*c
        return a/den,den
    reconstruction,D=rebuilt(pq,pt,pw)
    sensitivity=(1-W*lag*pw)/D
    mechanisms=[]
    for r in old:
        oq,ot,ow,ou=v.channels(r);opq,opt,opw=oq/ou,ot/ou,ow/ou
        original,_=rebuilt(opq,opt,opw)
        onebody,_=rebuilt(pq,opt*pq/opq,opw)
        onewheel,_=rebuilt(opq,opt,pw)
        oneangle,_=rebuilt(opq,pt*opq/pq,opw)
        terms=np.array([(8.5-9)*v.design.cf(dict(R=1.),s)*oq,
            (W-K*50e-6)*(lag*(ow-oq)+oq)])
        den=1-sum(terms)
        mechanisms.append(dict(source=r['name'],body_change=v.pack(pq/opq),wheel_change=v.pack(pw/opw),
            angle_chain_change=v.pack((s*pt/pq)/(s*opt/opq)),
            old_proxy_B_prediction=v.pack(original*180/np.pi),
            body_only_B_change=v.pack(onebody/original),wheel_only_B_change=v.pack(onewheel/original),
            angle_chain_only_B_change=v.pack(oneangle/original),all_proxy_changes=v.pack(reconstruction/original),
            equivalent_extra_channel_error_to_cover_observed_ratio=float(abs(oq/q-den)/np.sum(abs(terms)))))
    frozen=v.read(v.ROOT/'docs/research/joint_gain_design_20261103/results.json')
    frozen=next(c for c in frozen['candidates'] if c['name']=='R85_V35')
    frozen_points=[p for p in frozen['empirical'] if p['name'] in ['A_lp8_p17','A_lp8_p19']]
    pool=np.load(v.ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    narrow=np.load(v.ROOT/'docs/research/phase_block_design_20261103/compatible_models.npz')['members']
    error=abs(v.design.response(pool,[.55],v.design.BASE)['q'][:,0]/q-1)
    nerror=abs(v.design.response(narrow,[.55],v.design.BASE)['q'][:,0]/q-1)
    base=v.design.response(pool,v.design.FREQ,v.design.BASE)
    rows=[]
    def perturbation_sweep(c,n,amps,phases):
        # Shared q/theta body perturbation, separate angle-chain and wheel terms.
        axes=[np.linspace(-a,a,n) for a in amps+phases]
        grid=np.array(list(itertools.product(*axes)))
        factors=[(1+grid[:,k])*np.exp(1j*np.deg2rad(grid[:,k+3])) for k in range(3)]
        a=pq*factors[0];b=pt*factors[0]*factors[1];z=pw*factors[2]
        used=lag*(z-a)+a
        db=1-K*b-C*a-W*used
        dc=1-c['K']*b-v.design.cf(c,s)*a-c['K']*c['V']*used
        return dict(samples=len(grid),ratio_span=v.span(abs(db/dc)),
            B_gain_span=v.span(abs(a/db)*180/np.pi),candidate_gain_span=v.span(abs(a/dc)*180/np.pi),
            minimum_denominator=float(np.min(abs(dc))))
    # Verify the analytic logarithmic sensitivity by an independent central difference.
    eps=1e-6
    above,_=rebuilt(pq*(1+eps),pt*(1+eps),pw)
    below,_=rebuilt(pq*(1-eps),pt*(1-eps),pw)
    assert np.allclose((above-below)/(2*eps*reconstruction),sensitivity,rtol=1e-7,atol=1e-7)
    # Include both boundaries, retain the original K as a comparison, not an optimum.
    for kk in [96.,100.,104.04,108.,112.]:
        c=dict(name=f'DYN1_K{kk:g}_fixedW',K=kk,R=8.,Rlow=10.5,shelf_hz=1.5,V=W/kk)
        evals=v.design.evaluate(pool,c,base)
        terms=np.array([(kk-K)*tp,(v.design.cf(c,s)-C)*qp,
            (kk*c['V']-W)*(lag*(wp-qp)+qp)])
        den=1-np.sum(terms,axis=0)
        rho=.4*np.sum(abs(terms),axis=0)
        scenarios={}
        for label,amps,phases in [('mean_drift_envelope',[.06,.02,.03],[1.,1.,1.]),
                                  ('larger_stress',[.10,.05,.05],[2.,2.,2.])]:
            coarse=perturbation_sweep(c,3,amps,phases)
            fine=perturbation_sweep(c,5,amps,phases)
            scenarios[label]=dict(amplitude_halfwidth_body_angle_wheel=amps,
                phase_halfwidth_deg_body_angle_wheel=phases,**fine,
                coarse_to_fine_ratio_endpoint_change=(np.array(fine['ratio_span'])-coarse['ratio_span']).tolist())
        rows.append(dict(**c,base_rate_P=8.5,base_roll_P=kk/8.5,
            static_speed_P=W/kk,
            fixed_offset_equilibrium_wheel_ratio=kk/K,
            q_peak_ratio_pool=evals['ratios']['q'],external_theta_ratio_pool=evals['ratios']['external_theta'],
            slowest_decay=evals['slowest_decay'],stable_count=evals['stable_count'],
            q_ratio_055_new_period_span=v.span(1/abs(den)),
            q_ratio_055_40pct_scenario=[float(np.min(1/(abs(den)+rho))),float(np.max(1/(abs(den)-rho)))],
            angle_feedback_ratio=kk/K,
            plant_complex_scenarios=scenarios,
            body_motion_low_plant_sensitivity_peak=v.span(np.max(abs((1-W*np.exp(-.002*2j*np.pi*v.design.FREQ)*v.design.components(pool,2j*np.pi*v.design.FREQ)[1])/v.design.response(pool,v.design.FREQ,c)['D']),axis=1))))
    result=dict(frozen_original_empirical_prediction=frozen_points,
        frequency_hz=.55,new_frequency_reconstruction_error=float(abs(reconstruction/q-1)),
        new_closed_loop_denominator=v.pack(D),
        local_body_scale_log_sensitivity=v.pack(sensitivity),
        local_body_scale_gain_pct_per_1pct=float(sensitivity.real),
        local_body_scale_phase_deg_per_1pct=float(sensitivity.imag*.01*180/np.pi),
        changes=mechanisms,
        model_screen={str(e):dict(full=int(np.sum(error<=e)),narrow=int(np.sum(nerror<=e))) for e in [.1,.2,.3,.4]},
        dyn1_K_candidates=rows,
        interpretation=['One-at-a-time body/wheel/angle-chain changes are not additive causal attribution.',
            'Model screening uses only this new point; it is a compatibility diagnostic, not a newly identified uncertainty set.',
            'All K candidates keep W fixed; speedP is adjusted inversely with K.',
            'New 0.55 Hz empirical ratios are local predictions, not baseline RMS or full-frequency stability results.',
            'Plant uncertainty grids describe explicit scenarios around measured channel ratios, not identified probability bounds or a global extremum proof.',
            'Physical Ge/Je and COM remain unidentified; equivalent response changes can include background bias and operating-point changes.'])
    (OUT/'local_update.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
