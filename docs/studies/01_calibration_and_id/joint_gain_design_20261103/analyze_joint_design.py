"""Joint K/R/speed-P exploration; finite model scenarios, not confidence bounds.

Reuses frozen models and audited frequency estimates. Does not edit raw data or
firmware. Low-frequency model stability is never a high-frequency certificate.
"""
from pathlib import Path
import sys
import json
import itertools
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.insert(0, str(OUT.parent/'phase_block_design_20261103'))
import analyze_design as old

K0, R0, V0 = 104.04, 9., .00005
WC = old.WC
FREQ = np.unique(np.r_[np.geomspace(.15, 3, 900), .55, .7, 1.6, 2.2])
KEYS = ['q', 'external_q', 'external_theta', 'w', 'external_w', 'u']


def response(p, f, K, R, V, digital=True):
    q, w, th = old.components(p, f)
    s = 2j*np.pi*np.asarray(f)
    F = old.filt(f) if digital else WC/(s+WC)
    W = K*V
    D = 1-K*th-R*F*q-W*w
    return dict(q=q/D, w=w/D, u=1/D, external_q=-q*(1-W*w)/D,
                external_theta=-q*(1-W*w)/(s*D),
                external_w=-w*(K*th+R*F*q)/D, D=D)


def roots(p, K, R, V):
    g, j, jw, tq, tw, a, tz, tp = p
    b = np.polymul([-j, 0, g], np.polymul([tq, 1], [tp, 1]))
    w = np.polymul([jw, 0], [tw, 1])
    q = np.polymul([1, 0], [tp, 1])
    th = a*np.array([tz, 1])
    d = [1, WC]
    den = np.polymul(np.polymul(b, w), d)
    den = np.polyadd(den, -K*np.polymul(np.polymul(th, w), d))
    den = np.polyadd(den, -R*WC*np.polymul(q, w))
    den = np.polyadd(den, -K*V*np.polymul(b, d))
    return np.roots(np.trim_zeros(den, 'f')), (den, b, w, d)


def span(x):
    x = np.asarray(x)
    return [float(np.min(x)), float(np.median(x)), float(np.max(x))]


def evaluate(p, K, R, V, bb):
    rr = response(p, FREQ, K, R, V)
    ratios = {k: np.max(abs(rr[k]), axis=1)/np.max(abs(bb[k]), axis=1) for k in KEYS}
    all_roots = [roots(pp, K, R, V)[0] for pp in p]
    decay = np.array([-max(r.real) for r in all_roots])
    mode = []
    for r in all_roots:
        pairs = [z for z in r if 1 < z.imag < 15]
        if pairs:
            z = max(pairs, key=lambda z:z.real)
            mode.append([-z.real, z.imag/(2*np.pi), -z.real/abs(z)])
    return dict(count=len(p), stable_count=int(sum(decay > 0)),
                slowest_decay_per_s=span(decay),
                peak_ratios={k:span(v) for k, v in ratios.items()},
                peak_q_frequency_hz=span(FREQ[np.argmax(abs(rr['q']), axis=1)]),
                mode_decay_frequency_damping_min=np.min(mode, axis=0).tolist(),
                mode_decay_frequency_damping_max=np.max(mode, axis=0).tolist())


def main():
    pool = np.load(OUT.parent/'model_ensemble_20261102/model_members.npz')['relaxed']
    narrow = np.load(OUT.parent/'phase_block_design_20261103/compatible_models.npz')['members']
    bp = response(pool, FREQ, K0, R0, V0)
    bn = response(narrow, FREQ, K0, R0, V0)
    # Independent polynomial/frequency-denominator identity; recover old model.
    for p in pool[::100]:
        for K, R, V in [(K0,R0,V0),(96,8.5,.000035),(112,9,.00004)]:
            _, (den,b,w,d) = roots(p,K,R,V)
            for f in [.03,.55,2.2,21.9]:
                s = 2j*np.pi*f
                assert np.allclose(np.polyval(den,s)/(np.polyval(b,s)*np.polyval(w,s)*np.polyval(d,s)),
                                   response(p,[f],K,R,V,False)['D'][0,0])
        assert np.allclose(response(p,FREQ,K0,R0,V0)['q'],old.response(p,FREQ)['q'])
    grid=[]
    for K,R,V in itertools.product(sorted(set(list(np.arange(88.,121.,4.))+[K0])),
                                    np.arange(7.5,10.01,.5), np.arange(25.,55.01,5.)*1e-6):
        e=evaluate(narrow,K,R,V,bn)
        grid.append(dict(K=K,R=R,speed_P=V,roll_P=K/R,**e))
    print('Grid',len(grid),'models per point',len(narrow),flush=True)
    configs=[('A',104.04,9,.00005),
             ('V40',104.04,9,.00004),('V35',104.04,9,.000035),
             ('R85_V35',104.04,8.5,.000035),
             ('K96_V40',96,9,.00004),('K112_V40',112,9,.00004),
             ('R85_V40',104.04,8.5,.00004),
             ('R95_V40',104.04,9.5,.00004),
             ('V30',104.04,9,.00003)]
    points=old.measured_points()
    candidates=[]
    for name,K,R,V in configs:
        e=evaluate(pool,K,R,V,bp)
        hf=np.linspace(20,30,101)
        ratio=abs(R*old.filt(hf)+K*V)/abs(R0*old.filt(hf)+K0*V0)
        empirical=[]
        for p in points:
            terms=np.array([(K-K0)*p['tp'],(R-R0)*old.filt(p['f'])*p['qp'],
                            (K*V-K0*V0)*p['wp']])
            dd=1-terms.sum(axis=0)
            error_discs={}
            for eta in [.2,.4]:
                # Per-channel relative complex perturbations. Triangle bound
                # does not rely on their errors being statistically independent.
                radius=eta*np.sum(abs(terms),axis=0)
                lower=1/(abs(dd)+radius)
                margin=abs(dd)-radius
                upper=1/margin if np.all(margin>0) else None
                error_discs[str(eta)]=dict(lower=float(lower.min()),
                    upper=float(upper.max()) if upper is not None else None)
            empirical.append(dict(name=p['name'],f=p['f'],ratio_range=span(1/abs(dd)),
                                  engineering_complex_error_discs=error_discs))
        row=dict(name=name,K=K,R=R,roll_P=K/R,speed_P=V,W=K*V,
                 full_pool=e,narrow_pool=evaluate(narrow,K,R,V,bn),
                 high_q_feedback_coefficient_ratio=span(ratio),
                 angle_feedback_coefficient_ratio=K/K0,
                 fixed_offset_equilibrium_rpm_ratio=V0/V,
                 empirical=empirical)
        candidates.append(row)
        print(name, 'q', np.round(e['peak_ratios']['q'],3),
              'ext angle',np.round(e['peak_ratios']['external_theta'],3),
              'slow',np.round(e['slowest_decay_per_s'],3),
              'HF coef',round(float(ratio.max()),4),flush=True)
    # Representative ACTUAL model rows: no synthetic corners, no probability.
    cand=response(pool,FREQ,K0,R0,.00004)
    gain=np.max(abs(cand['q']),axis=1)/np.max(abs(bp['q']),axis=1)
    pk=FREQ[np.argmax(abs(bp['q']),axis=1)]
    scale=np.std(pool,axis=0);scale[scale<1e-12]=1
    center=int(np.argmin(np.sum(((pool-np.median(pool,axis=0))/scale)**2,axis=1)))
    chosen=[('center',center),('least_V40_benefit',int(np.argmax(gain))),
            ('most_V40_benefit',int(np.argmin(gain))),
            ('lowest_A_peak_frequency',int(np.argmin(pk))),
            ('highest_A_peak_frequency',int(np.argmax(pk)))]
    representatives=[dict(role=role,index=i,parameters=pool[i].tolist()) for role,i in chosen]
    allowed=[r for r in grid if r['stable_count']==r['count'] and r['R']<=9
             and r['speed_P']>=.000035-1e-12 and r['speed_P']<=.00005+1e-12
             and r['slowest_decay_per_s'][0]>=.20
             and r['peak_ratios']['external_w'][2]<=1.5]
    shortlist=sorted(allowed,key=lambda r:max(r['peak_ratios'][k][2] for k in ['q','external_theta']))[:12]
    out=dict(method='Finite historical model scenarios, not confidence intervals or HF stability certificates.',
             parameter_order=['Ge','Je','Jwe','Tq','Tw','alpha','Tzero','Tpole'],
             full_pool_parameter_min=pool.min(axis=0).tolist(),full_pool_parameter_max=pool.max(axis=0).tolist(),
             grid=grid,candidates=candidates,representatives=representatives,
             conditional_shortlist=shortlist,
             caveats=['Frequency peaks are not predictions of autonomous baseline RMS.',
                      'Unknown HF dynamics and nonstationary forcing are not identified here.',
                      'Steady-offset wheel ratio assumes same equilibrium angle and torque balance.',
                      'External-disturbance channels assume reaction-torque topology; not independently measured.',
                      'Continuous poles include known LP8 prototype, not full sampled-data/delay stability.',
                      'Shortlist constraints are engineering choices; no global optimum claimed.'])
    (OUT/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    np.savez(OUT/'representative_models.npz',parameters=pool[[i for _,i in chosen]],
             old_pool_indices=np.array([i for _,i in chosen]))
    # Densify frequency once for candidates to check resolved peak ratios.
    dense=np.geomspace(.15,3,3600)
    bd=response(pool,dense,K0,R0,V0)
    for c in candidates:
        rr=response(pool,dense,c['K'],c['R'],c['speed_P'])
        for k in ['q','external_theta']:
            fine=np.max(abs(rr[k]),axis=1)/np.max(abs(bd[k]),axis=1)
            assert np.allclose(span(fine),c['full_pool']['peak_ratios'][k],rtol=.003)
    fig,axes=plt.subplots(2,2,figsize=(13,9),layout='constrained')
    for c in candidates[:6]:
        rr=response(pool,FREQ,c['K'],c['R'],c['speed_P'])
        axes[0,0].plot(FREQ,np.median(abs(rr['q']),axis=0)*180/np.pi,label=c['name'])
        v=c['full_pool']['peak_ratios']['q']
        axes[0,1].errorbar(c['name'],v[1],yerr=[[v[1]-v[0]],[v[2]-v[1]]],fmt='o',capsize=4)
        axes[1,0].plot(c['fixed_offset_equilibrium_rpm_ratio'],v[2],'o')
        offset=(4,-13) if c['name']=='K96_V40' else (4,4)
        axes[1,0].annotate(c['name'],(c['fixed_offset_equilibrium_rpm_ratio'],v[2]),xytext=offset,textcoords='offset points',fontsize=8)
    axes[0,0].set(xlabel='Hz',ylabel='Median q / injection (deg/s)/Nm',xlim=(.25,1.1))
    axes[0,0].legend(fontsize=8)
    axes[0,1].set(ylabel='Peak ratio to A: full 524-model range')
    axes[0,1].tick_params(axis='x',rotation=30)
    axes[0,1].axhline(1,color='gray',ls='--')
    axes[1,0].set(xlabel='Same-offset equilibrium wheel speed / A',ylabel='Worst model q peak / A')
    target=[r for r in grid if r['R']==9]
    sc=axes[1,1].scatter([r['K'] for r in target],[r['speed_P']*1e6 for r in target],
                         c=[r['peak_ratios']['q'][2] for r in target],cmap='viridis_r',s=65)
    fig.colorbar(sc,ax=axes[1,1],label='Worst q peak / A in 24-model screen')
    axes[1,1].set(xlabel='K = rate P * roll P (R fixed at 9)',ylabel='speed P x 1e6')
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.suptitle('Joint feedback exploration: conditional model predictions, not baseline RMS forecasts')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print('Checks passed; outputs',OUT,flush=True)


if __name__=='__main__':main()
