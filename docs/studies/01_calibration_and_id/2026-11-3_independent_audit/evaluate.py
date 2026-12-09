"""Statistical and model checks of audit.py's raw-derived harmonic estimates.

Confidence intervals/tests are conditional on the declared independent unit.
No historical summaries, candidate pools, or assumed physical parameter ranges.
"""
from audit import *


def read_records():
    rr=json.loads((OUT/'harmonics.json').read_text())
    for r in rr.values():
        r['frequencies']=np.array(r['frequencies'])
        for w in r['windows']:
            for k in ['coef','no_trend_coef','sparse_coef','H','q_low_spectrum','u_low_spectrum']:
                if w[k] is not None:
                    a=np.array(w[k]);w[k]=a[...,0]+1j*a[...,1]
    return rr


def ci_mean(x):
    x=np.asarray(x);n=len(x)
    se=x.std(ddof=1)/np.sqrt(n)
    delta=stats.t.ppf(.975,n-1)*se
    return dict(n=n,mean=float(x.mean()),sd=float(x.std(ddof=1)),
                ci95=[float(x.mean()-delta),float(x.mean()+delta)])


def holm(p):
    p=np.array(p);order=np.argsort(p)
    adj=np.maximum.accumulate((len(p)-np.arange(len(p)))*p[order])
    out=np.empty(len(p));out[order]=np.minimum(adj,1)
    return out


def ellipse_interval(test, scale=180/np.pi):
    """Map the full joint confidence ellipse, retaining zero/undefined phase."""
    centre=complex(test['mean'])
    cov=np.array(test['covariance_of_mean'])
    ev,vec=np.linalg.eigh(cov)
    angle=np.linspace(0,2*np.pi,20001)
    rim=(vec@np.diag(np.sqrt(ev*test['ellipse95_mahalanobis_radius_squared']))
         @np.array([np.cos(angle),np.sin(angle)]))
    z=centre+rim[0]+1j*rim[1]
    inside=test['zero_in_95_ellipse']
    phase=np.angle(centre)+np.angle(z*np.exp(-1j*np.angle(centre)))
    return dict(gain95=[0. if inside else float(abs(z).min()*scale),float(abs(z).max()*scale)],
                phase95_deg=None if inside else [float(phase.min()*180/np.pi),float(phase.max()*180/np.pi)],
                phase_unidentified=inside)


def forward(pars, f, tuning, fm, angle_gain=True):
    s=2j*np.pi*np.array(f)
    pq=body(pars[:3],f);pw=wheel(pars[3:5],f)
    pt=pq/s*(pars[5] if angle_gain else 1)
    k=tuning['rate_kp']*tuning['roll_kp'];w=k*tuning['speed_kp']
    z=np.exp(-s*.002)
    filt=float(fm['b'])*(1+z)/(1-float(fm['a'])*z) if fm.get('mode')=='2' else 1
    # Controller sees previous-tick relative encoder speed, current-tick gyro.
    # CSV's absolute-speed proxy is current relative encoder + current gyro.
    wheel_feedback=z*pw+(1-z)*pq
    den=1-k*pt-tuning['rate_kp']*filt*pq-w*wheel_feedback
    return np.column_stack([pq/den,pt/den,pw/den])


def fit_forward(points,records,initial,angle_gain=True):
    def res(lp):
        p=np.exp(lp);es=[]
        for row in points:
            r=records[row['record']]
            pred=forward(p,[row['f']],r['tuning'],r['rate_filter'],angle_gain)[0]
            es.extend((pred-row['H'][[1,2,3]])/row['rms'][[1,2,3]])
        es=np.array(es)
        return np.r_[es.real,es.imag]
    result=optimize.least_squares(res,np.log(initial),max_nfev=2000)
    return dict(parameters=np.exp(result.x),loss=float(result.fun@result.fun),
                success=bool(result.success),jacobian_singular_values=np.linalg.svd(result.jac,compute_uv=False))


def main():
    rr=read_records();points=get_points(rr)
    phase={};fig,axes=plt.subplots(1,2,figsize=(11,4.7),layout='constrained')
    for p in points:
        if 'phase_blocks' not in p['record']:continue
        h=p['period_H'];f=p['f'];q=h[:,1];u=h[:,4];pq=q/u
        key=p['record'].split('/')[-1]
        w=[w for w in rr[p['record']]['windows'] if w['label']!='background']
        alt={}
        for method in ['no_trend_coef','sparse_coef']:
            hh=np.array([v[method][0,1]/v[method][0,0] for v in w])
            alt[method]=dict(gain_deg=float(abs(hh.mean())*180/np.pi),
                             relative_mean_difference=float(abs(hh.mean()/q.mean()-1)))
        phase[key]=dict(frequency=f,gain_deg=float(abs(q.mean())*180/np.pi),
            phase_deg=float(np.angle(q.mean(),deg=True)),
            q_injection_zero_test=complex_test(q),u_injection_zero_test=complex_test(u),
            q_relative_sd=float(np.sqrt(np.mean(abs(q/q.mean()-1)**2))),
            Pq_relative_sd=float(np.sqrt(np.mean(abs(pq/(q.mean()/u.mean())-1)**2))),
            Pq=q.mean()/u.mean(),omega_over_u=h[:,3].mean()/u.mean(),
            angle_identity_test=complex_test(2j*np.pi*f*h[:,2]-q),
            methods=alt)
        ax=axes[0 if f==.55 else 1]
        zz=q*180/np.pi
        ax.plot(zz.real,zz.imag,'o-',label=key)
        ax.plot(zz.mean().real,zz.mean().imag,'x',ms=10,color='black')
        ax.set_title(f'{f:g} Hz: four 20 s periods per run')
    for ax in axes:
        ax.axhline(0,color='gray',lw=.7);ax.axvline(0,color='gray',lw=.7)
        ax.set_xlabel('Re(Hq/d), deg/s per nominal Nm');ax.set_ylabel('Im(Hq/d)')
        ax.grid(alpha=.2);ax.legend();ax.set_aspect('equal',adjustable='datalim')
    fig.savefig(OUT/'phase_response.png',dpi=170);plt.close(fig)
    grouped={}
    for f in [.55,.7]:
        pp=[p for p in points if 'phase_blocks' in p['record'] and p['f']==f]
        # A/B blocks are the independent units in the conditional block test.
        blocks=np.concatenate([p['period_H'].reshape(2,2,7).mean(1) for p in pp])
        run_h=np.array([p['H'][1] for p in pp])
        q=blocks[:,1]
        bb=RNG.integers(0,len(blocks),(20000,len(blocks)))
        means=q[bb].mean(1)
        phase_centre=np.angle(q.mean())
        phases=phase_centre+np.angle(means*np.exp(-1j*phase_centre))
        grouped[str(f)]=dict(block_test=complex_test(q),
            run_mean_real=ci_mean(run_h.real*180/np.pi),run_mean_imag=ci_mean(run_h.imag*180/np.pi),
            conditional_block_bootstrap_gain95=np.quantile(abs(means)*180/np.pi,[.025,.975]),
            conditional_block_bootstrap_phase95_deg=np.quantile(phases*180/np.pi,[.025,.975]),
            equivalent_dynamic_stiffness=2j*np.pi*f/(blocks[:,1]/blocks[:,4]),
            real_dynamic_stiffness_ci=ci_mean((2j*np.pi*f/(blocks[:,1]/blocks[:,4])).real))
        grouped[str(f)]['joint95_projection']=ellipse_interval(grouped[str(f)]['block_test'])
        grouped[str(f)]['denominator_block_test']=complex_test(blocks[:,4])
        grouped[str(f)]['arbitrarily_large_Pq_moment_tests']=[dict(multiplier=scale,
            test=complex_test(blocks[:,1]-scale*(blocks[:,1].mean()/blocks[:,4].mean())*blocks[:,4]))
            for scale in [1e3,1e6]]
    write('phase_statistics.json',dict(per_run=phase,grouped=grouped,
        assumption='Hotelling: independent identically Gaussian complex units; bootstrap: exchangeable A/B blocks. Adjacent periods/blocks may be dependent. Run-mean t intervals use only 2 independent runs, df=1. These are conditional, not guaranteed coverage under phase locking.'))

    # On/off comparison uses the same window length and no interpolation.
    suppression={}
    for name,r in rr.items():
        if 'phase_blocks' not in name:continue
        on=[w for w in r['windows'] if w['label']!='background']
        off=[w for w in r['windows'] if w['label']=='background']
        row=dict(frequency=r['frequencies'][0],bands={})
        for k in ['band_q_rms','band_q_without_tone_rms','band_q_rms_no_trend']:
            a=np.array([w[k] for w in on]);b=np.array([w[k] for w in off])
            ratio=np.sqrt(np.mean(a*a)/np.mean(b*b))
            row['bands'][k]=dict(on_deg=a*180/np.pi,off_deg=b*180/np.pi,rms_ratio=float(ratio),
                versus_first_pre_injection_background=float(np.sqrt(np.mean(a*a))/b[0]))
        ix=int(round(r['frequencies'][0]*20))-1
        row['no_injection_background_q_over_u']=[w['q_low_spectrum'][ix]/w['u_low_spectrum'][ix] for w in off]
        suppression[name.split('/')[-1]]=row
    tests={}
    for f in [.55,.7]:
        tests[str(f)]={k:paired_log_ci([r['bands'][k]['rms_ratio'] for r in suppression.values() if r['frequency']==f])
            for k in ['band_q_rms','band_q_without_tone_rms','band_q_rms_no_trend']}
        tests[str(f)]['first_background_only']=paired_log_ci([
            r['bands']['band_q_rms']['versus_first_pre_injection_background']
            for r in suppression.values() if r['frequency']==f])
    write('state_dependence.json',dict(records=suppression,paired_run_log_ratio_tests=tests,
        caveat='Only 2 runs per frequency. Log-ratio t interval assumes independent Gaussian run effects. ON/OFF order was not randomized; difference is not a causal estimate.'))

    # Compare command-equivalent structures using raw-derived LP8 records.
    train=[p for p in points if '2026-11-2_rate_filter/' in p['record'] and p['f']<=2.2]
    train_names=sorted({p['record'] for p in train})
    held=[p for p in points if 'phase_blocks' in p['record'] or ('2026-11-2_rate_filter/' in p['record'] and p['f']==3)]
    models={}
    for which in ['body','wheel']:
        for kind in ['ideal','lag','delay']:
            result=fit_model(train,which,kind)
            fun=body if which=='body' else wheel;iy=1 if which=='body' else 3
            vals=[]
            for p in held:
                pred=fun(result['parameters'],[p['f']],kind)[0]
                ep=p['period_H'][:,iy]-pred*p['period_H'][:,4]
                test=complex_test(ep)
                obs=p['H'][iy]/p['H'][4]
                vals.append(dict(record=p['record'],f=p['f'],relative_complex_error=float(abs(pred/obs-1)),
                                 moment_test=test))
            adjusted=holm([v['moment_test']['p'] for v in vals])
            for v,adj in zip(vals,adjusted):v['holm_p']=adj
            result['held_out']=vals
            models[which+'_'+kind]=result
    boot={}
    for which in ['body','wheel']:
        name=which+'_lag';initial=models[name]['parameters'];samples=[]
        for _ in range(800):
            chosen=RNG.choice(train_names,len(train_names),replace=True)
            rows=[p for name in chosen for p in train if p['record']==name]
            samples.append(fit_model(rows,which,'lag',initial)['parameters'])
        samples=np.array(samples)
        boot[which]=dict(n_bootstrap=len(samples),unit='whole recording; all frequencies and periods kept together',
            ci95=np.quantile(samples,[.025,.975],axis=0),correlation=np.corrcoef(samples,rowvar=False),
            samples=samples)
    forward_models={}
    initial=np.r_[models['body_lag']['parameters'],models['wheel_lag']['parameters']]
    for allow_gain in [False,True]:
        starts=[initial]+[np.r_[boot['body']['samples'][i],boot['wheel']['samples'][i]] for i in [0,100,300,500,700]]
        trials=[fit_forward(train,rr,np.r_[v,1] if allow_gain else v,allow_gain) for v in starts]
        fitted=min(trials,key=lambda v:v['loss'])
        fitted['multistart_losses']=[v['loss'] for v in trials]
        vals=[]
        for p in held:
            r=rr[p['record']]
            pred=forward(fitted['parameters'],[p['f']],r['tuning'],r['rate_filter'],allow_gain)[0]
            eq=p['period_H'][:,1]-pred[0]
            vals.append(dict(record=p['record'],f=p['f'],predicted_Hq=pred[0],observed_Hq=p['H'][1],
                relative_complex_error=float(abs(pred[0]/p['H'][1]-1)),moment_test=complex_test(eq)))
        for v,a in zip(vals,holm([v['moment_test']['p'] for v in vals])):v['holm_p']=a
        fitted['held_out']=vals
        forward_models['angle_gain' if allow_gain else 'ideal_angle']=fitted
    write('model_checks.json',dict(training_records=train_names,training_frequencies=sorted({p['f'] for p in train}),
        objective='Minimize complex injection moment residual (Hy-P*Hu)/RMS(period Hy). No inverse-response fitting, no assumed physical bounds. Positive parameters. Confidence bootstrap resamples 6 recordings.',
        channel_models=models,bootstrap=boot,forward_models=forward_models,
        caveat='Bootstrap intervals are conditional on a fixed structure and exchangeable records. Held-out tests condition on fitted coefficients and on IID 20 s periods; they do not include training-parameter uncertainty. Forward tests use the fitted body, wheel, angle and recorded feedback; channel tests condition on observed Hu.'))

    # Use an identifiable combination, and propagate training and held-out scatter.
    f=.55;s=2j*np.pi*f
    phase_points=[p for p in points if 'phase_blocks' in p['record'] and p['f']==f]
    hb=np.concatenate([p['period_H'].reshape(2,2,7).mean(1) for p in phase_points])
    new_c=(s/(hb[:,1]/hb[:,4])).real
    old_c=boot['body']['samples'][:,0]+(2*np.pi*f)**2*boot['body']['samples'][:,1]
    choices=RNG.integers(0,4,(20000,4))
    new_boot=new_c[choices].mean(1)
    old_boot=RNG.choice(old_c,20000)
    diff=new_boot-old_boot
    # Discrimination of lag versus pure delay at the observed frequencies.
    family={}
    for which,fun in [('body',body),('wheel',wheel)]:
        ff=np.array(sorted({p['f'] for p in train}))
        pl=models[which+'_lag']['parameters'];pd=models[which+'_delay']['parameters']
        family[which]=dict(frequencies=ff,relative_prediction_difference=abs(fun(pl,ff,'lag')/fun(pd,ff,'delay')-1))
    write('identifiability.json',dict(dynamic_combination_055=dict(
        definition='Re(i*w/Pq); for first-order-lag body model this equals G_equiv + w^2*J_equiv',
        omega_squared=float((2*np.pi*f)**2),new_blocks=new_c,new_block_t_interval=ci_mean(new_c),
        previous_training_prediction=float(models['body_lag']['parameters'][0]+(2*np.pi*f)**2*models['body_lag']['parameters'][1]),
        previous_training_bootstrap95=np.quantile(old_c,[.025,.975]),
        new_minus_training_bootstrap95=np.quantile(diff,[.025,.975])),
        lag_delay_difference=family,
        caveat='Difference interval conditions on exchangeable 4 phase blocks and 6 earlier runs. It does not cover arbitrary run-state drift. This is a retrospective held-out calculation, not a prospective trial.'))

    # Baseline uncertainty is within each single run, not between treatment runs.
    bases=json.loads((OUT/'baselines.json').read_text())
    br={}
    for name,r in bases.items():
        ws=[w for w in r['windows'] if w['start']<140]
        lo=np.array([w['low_q_rms'] for w in ws])*180/np.pi
        hi=np.array([w['high']['bands']['20-200'][0] for w in ws])*180/np.pi
        br[name]=dict(low_block_rms=lo,high_block_rms=hi,
            low_rms=float(np.sqrt(np.mean(lo*lo))),high_rms=float(np.sqrt(np.mean(hi*hi))),
            gains=r['gains'])
    a=br['A_before']
    for name,r in br.items():
        result={}
        for k in ['low','high']:
            v=np.array(r[k+'_block_rms']);u=np.array(a[k+'_block_rms'])
            ii=RNG.integers(0,6,(20000,6));jj=RNG.integers(0,6,(20000,6))
            bs=np.sqrt(np.mean(v[ii]**2,axis=1)/np.mean(u[jj]**2,axis=1))
            result[k]=dict(ratio=r[k+'_rms']/a[k+'_rms'],within_run_block_bootstrap95=np.quantile(bs,[.025,.975]))
        r['versus_A']=result
    write('baseline_statistics.json',dict(records=br,
        caveat='6 disjoint 20 s blocks per run, fixed 20-140 s interval. Percentile bootstrap assumes stationary/exchangeable blocks; D_one visibly violates stationarity. One run per setting and no return-to-A: treatment and time/order are perfectly confounded. No between-run treatment confidence interval is identifiable.'))

    # Empirical sensitivity without assuming a signal-independent noise floor.
    design={}
    for f in [.55,.7]:
        pp=[p for p in points if 'phase_blocks' in p['record'] and p['f']==f]
        block=np.concatenate([p['period_H'].reshape(2,2,7).mean(1)[:,1] for p in pp])*180/np.pi
        mu=abs(block.mean());var=np.var(block.real,ddof=1)+np.var(block.imag,ddof=1)
        # Normal approximation; explicit planning targets, not measured benefits.
        c=2*(stats.norm.ppf(.975)+stats.norm.ppf(.8))**2
        design[str(f)]=dict(blocks=len(block),mean_complex_gain=mu,complex_sd=float(np.sqrt(var)),
            equal_variance_blocks_per_group={str(delta):int(np.ceil(c*var/(delta*mu)**2)) for delta in [.1,.2,.3]},
            half_vs_full_amplitude_blocks_per_group={str(delta):int(np.ceil(2.5*c*var/(delta*mu)**2)) for delta in [.1,.2,.3]},
            assumption='Two independent groups; two-sided 5%, 80% power normal approximation. Complex variance used conservatively. Half-input case assumes unchanged absolute output noise, hence 4x variance after normalization. State changes or serial dependence invalidate these planning counts.')
    write('design_statistics.json',design)

    # Plot train/holdout and the conditional parameter bootstrap correlation.
    fig,ax=plt.subplots(1,3,figsize=(14,4),layout='constrained')
    f=np.linspace(.4,3.2,200)
    for which,color in [('body','tab:blue'),('wheel','tab:orange')]:
        col=0 if which=='body' else 1;fun=body if which=='body' else wheel;iy=1 if which=='body' else 3
        par=models[which+'_lag']['parameters'];ax[col].plot(f,abs(fun(par,f)),color=color,label='Fit to LP8 11-16, <=2.2 Hz')
        for rows,marker,label in [(train,'o','Training'),(held,'x','Held out')]:
            ax[col].scatter([p['f'] for p in rows],[abs(p['H'][iy]/p['H'][4]) for p in rows],marker=marker,label=label)
        ax[col].set_title(which+' / nominal command');ax[col].set_xlabel('Hz');ax[col].set_ylabel('rad/s per nominal Nm');ax[col].grid(alpha=.2);ax[col].legend(fontsize=7)
    sam=boot['body']['samples'];ax[2].scatter(sam[:,0],sam[:,1],s=5,alpha=.35)
    ax[2].set_xlabel('G equivalent');ax[2].set_ylabel('J equivalent');ax[2].set_title('Whole-record bootstrap (conditional)');ax[2].grid(alpha=.2)
    fig.savefig(OUT/'model_checks.png',dpi=160);plt.close(fig)
    print('PHASE',json.dumps(pack({k:{kk:v[kk] for kk in ['gain_deg','phase_deg','q_relative_sd','Pq_relative_sd']} for k,v in phase.items()})),flush=True)
    print('GROUP',json.dumps(pack(grouped)),flush=True)
    print('STATE',json.dumps(pack(tests)),flush=True)
    print('MODELS',json.dumps(pack({k:{kk:v[kk] for kk in ['parameters','loss','jacobian_condition']} for k,v in models.items()})),flush=True)
    print('CIS',json.dumps(pack({k:v['ci95'] for k,v in boot.items()})),flush=True)
    print('FORWARD',json.dumps(pack({k:dict(parameters=v['parameters'],loss=v['loss'],held=[(p['record'],p['relative_complex_error'],p['holm_p']) for p in v['held_out']]) for k,v in forward_models.items()})),flush=True)
    print('BASELINE',json.dumps(pack({k:v['versus_A'] for k,v in br.items()})),flush=True)
    print('DESIGN',json.dumps(pack(design)),flush=True)


if __name__=='__main__':main()
