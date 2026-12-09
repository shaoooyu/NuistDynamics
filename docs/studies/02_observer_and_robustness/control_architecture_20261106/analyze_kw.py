"""Conditional K/W sensitivity around F, with fixed frozen plant ensemble.

This is an offline design map, not a certified gain selection. No raw capture,
firmware, hardware settings or previous model files are changed.
"""
from pathlib import Path
import importlib.util
import hashlib
import json
import numpy as np
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[2]
spec=importlib.util.spec_from_file_location('kw_joint',ROOT/'experiments/2026-11-6_070_identification/analyze_joint.py')
joint=importlib.util.module_from_spec(spec);spec.loader.exec_module(joint)
MODEL=ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz'


def main():
    digest=hashlib.sha256(MODEL.read_bytes()).hexdigest()
    models=np.load(MODEL)['members']
    f=np.geomspace(.05,3,600)
    def config(k,w):return dict(name=f'K{k:g}_W{w:g}',K=k,R=8.,Rlow=14.,shelf_hz=2.5,V=w/k)
    baseline=config(100.,.0036414)
    base=joint.prior.response(models,f,baseline)
    rows=[]
    for k in [88.,94.,100.,106.,112.]:
        for w in [.0025,.0030,.0036414,.0042,.0048]:
            c=config(k,w);rr=joint.prior.response(models,f,c)
            roots=[joint.prior.poles(p,c)[0] for p in models]
            metrics={ch:joint.span(np.max(abs(rr[ch]),axis=1)/np.max(abs(base[ch]),axis=1)) for ch in ['external_theta','external_q','external_w','u']}
            slow=np.array([-max(z.real) for z in roots])
            rows.append(dict(K=k,W=w,stable_models=int(sum(slow>0)),slowest_decay_per_s=joint.span(slow),
                external_angle_peak_frequency_hz=joint.span(f[np.argmax(abs(rr['external_theta']),axis=1)]),
                peak_norm_ratios=metrics,zero_error_0p1deg_wheel_rpm=float(k/w*np.deg2rad(.1)*30/np.pi),
                interpretation='Finite 0.05-3Hz model peak ratios; no measured transient ranking or HF stability certification.'))
    selected=[r for r in rows if (r['K'],r['W']) in [(100.,.0036414),(94.,.0036414),(106.,.0036414),(100.,.0030),(100.,.0042),(106.,.0042)]]
    slow_rates=[.02,.035,.05]
    k_i=[rate*.0036414/100 for rate in slow_rates]
    slow_checks=[]
    # b_dot = -ki * LP0.1(Omega); u has -K*b, hence an additional
    # positive K*ki*LP0.1/s wheel-feedback coefficient in this sign convention.
    # Multiply the existing characteristic by s(s+wc), retaining all factors.
    wc=2*np.pi*.1
    for rate,ki in zip(slow_rates,k_i):
        roots=[]
        for model in models:
            _,(den,b,wd,cfden,dl)=joint.prior.poles(model,baseline)
            qn=np.polymul([1,0],[model[7],1]);nl=np.array([-.001,1])
            wheelterm=np.polyadd(np.polymul(b,np.polymul(cfden,nl)),
                np.polymul(np.polymul(qn,wd),np.polymul(cfden,np.polysub(dl,nl))))
            augmented=np.polyadd(np.polymul(den,[1,wc,0]),-baseline['K']*ki*wc*wheelterm)
            # Independent frequency-domain check of the augmented characteristic.
            sf=2j*np.pi*np.array([.01,.1,.55])
            pq,pw,pt=joint.prior.components(model,sf)
            lag=(1-.001*sf)/(1+.001*sf)
            cw=lag*(pw-pq)+pq
            direct=1-baseline['K']*pt-joint.prior.cf(baseline,sf,digital=False)*pq-(baseline['K']*baseline['V']+baseline['K']*ki*wc/(sf*(sf+wc)))*cw
            common=np.polymul(np.polymul(b,wd),np.polymul(np.polymul(cfden,dl),[1,wc,0]))
            assert np.allclose(np.polyval(augmented,sf)/np.polyval(common,sf),direct,rtol=1e-8,atol=1e-9)
            roots.append(np.roots(augmented))
        decay=np.array([-max(z.real) for z in roots])
        slow_checks.append(dict(target_rate_per_s=rate,ki=ki,stable_models=int(sum(decay>0)),slowest_decay_per_s=joint.span(decay)))
    data=dict(model_sha256=digest,baseline=baseline,rows=rows,selected=selected,
        slow_reference_starting_design=dict(proposed_added_pole_per_s=slow_rates,quasistatic_integral_gain=k_i,lp_hz=.1,linear_model_checks=slow_checks,
            assumptions='theta_b_dot = -k_i * lowpass(Omega-Omega_target); DC Omega/theta_b=K/W, fixed equilibrium, no saturation. Pole checks use existing continuous-filter/Pade approximation. These are design seeds, not validated hardware gains.'),
        reduced_model='J*s^3+(R-J*W/Jw)*s^2+(K-G)*s+G*W/Jw; assumes no filtering or delays; requires K>G, 0<W<(R*Jw/J)*(1-G/K).',
        caveats=['All models are fitted command-equivalent low-frequency models; no physical COM inferred.',
            'Pole calculation uses continuous filter prototypes and Pade(1,1) delay approximation.',
            'The 0.05-3 Hz envelope extrapolates outside the measured 0.55/0.70 Hz plant points.',
            'Peak norm ratios do not predict the hand-push recovery tail; ranking is not a global optimum.'])
    (BASE/'kw_sensitivity.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    for ax,ch,title in zip(axes,['external_theta','external_q'],['External tilt peak norm','External rate peak norm']):
        for w in [.0025,.0030,.0036414,.0042,.0048]:
            rs=[r for r in rows if r['W']==w]
            ax.plot([r['K'] for r in rs],[100*(r['peak_norm_ratios'][ch][1]-1) for r in rs],'o-',label=f'W={w:g}')
        ax.axhline(0,color='gray',lw=1);ax.set(title=title,xlabel='K',ylabel='Median model change vs F (%)');ax.grid(alpha=.2)
    axes[0].legend(fontsize=8)
    fig.suptitle('K/W design tradeoff: frozen low-frequency models, not measured gain rankings')
    fig.savefig(BASE/'kw_sensitivity.png',dpi=150);plt.close(fig)
    assert hashlib.sha256(MODEL.read_bytes()).hexdigest()==digest
    print(json.dumps(dict(selected=selected,slow_checks=slow_checks),indent=2))


if __name__=='__main__':main()
