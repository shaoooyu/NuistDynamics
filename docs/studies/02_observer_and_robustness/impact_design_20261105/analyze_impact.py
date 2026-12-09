"""External-disturbance design using frozen models, finite limits and exact filters.

All disturbance amplitudes are command-equivalent scenarios, not measured forces.
Two allocations of the identified q lag bracket external-channel ambiguity.
"""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import itertools
import json
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.append(str(ROOT/'build/research_deps'))
from scipy.linalg import expm
spec = importlib.util.spec_from_file_location('impact_prior', HERE.parent/'next_controller_20261103/analyze_next.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)
POOL = HERE.parent/'model_ensemble_20261102/model_members.npz'
SCREEN = ROOT/'experiments/2026-11-4_amplitude/analysis/validation_20261104/conditional_model_errors.npz'
MANUAL = ROOT/'experiments/2026-11-4_manual/analysis/manual_results_20261105.json'
DT = .002
DEG = 180/np.pi
CURRENT = dict(name='D0_current', K=100., R=8., Rlow=10.5, shelf_hz=1.5, V=.0036414/100)
STATIC = dict(name='S0_static', K=8.5*11.765, R=8.5, V=.000035)


def pack(x):
    if isinstance(x, np.ndarray): return pack(x.tolist())
    if isinstance(x, dict): return {k:pack(v) for k,v in x.items()}
    if isinstance(x, (list,tuple)): return [pack(v) for v in x]
    if isinstance(x, np.generic): return x.item()
    return x


def save(name, value):
    (HERE/name).write_text(json.dumps(pack(value),indent=2,allow_nan=False),encoding='utf-8')


def span(x): return np.quantile(x,[0,.5,1]).tolist()


def config(k, low, fc):
    return dict(name=f'K{k:g}_L{low:g}_F{fc:g}',K=float(k),R=8.,Rlow=float(low),shelf_hz=float(fc),V=.0036414/k)


def measured_external(pool, freq, c, actuator_lag=False):
    s=2j*np.pi*freq
    q,w,th=prior.components(pool,s)
    lag=np.exp(-.002*s)
    W=c['K']*c['V']; C=prior.cf(c,s)
    den=1-c['K']*th-C*q-W*(lag*(w-q)+q)
    extu=(-c['K']*th-C*q+W*(lag-1)*q)/den
    factor=(1+pool[:,3,None]*s) if actuator_lag else 1
    return dict(theta=-th*(1-W*lag*w)/den*factor,
                rate=-q*(1-W*lag*w)/den*factor,
                command=extu*factor, wheel=w*extu*factor)


def grid(pool, screen):
    freq=np.geomspace(.05,5,900)
    high=np.linspace(20,30,201)
    base=[measured_external(pool,freq,CURRENT,allocation) for allocation in [False,True]]
    configs=[CURRENT,STATIC]+[config(k,low,fc) for k,low,fc in itertools.product(
        [96,100,108,116],[10.5,11.5,12.5,14],[1.5,2.5])]
    rows=[]
    for c in configs:
        roots=[prior.poles(p,c)[0] for p in pool]
        stability=np.array([max(z.real) for z in roots])
        ratios={}
        for name in ['theta','rate','command','wheel']:
            values=np.array([np.max(abs(measured_external(pool,freq,c,a)[name]),axis=1)/
                np.max(abs(base[j][name]),axis=1) for j,a in enumerate([False,True])])
            ratios[name]=dict(full=span(values.flatten()),screen=span(values[:,screen].flatten()))
        basehf=prior.cf(CURRENT,2j*np.pi*high)+CURRENT['K']*CURRENT['V']
        hf=(prior.cf(c,2j*np.pi*high)+c['K']*c['V'])/basehf
        lowmode=[]
        for z in roots:
            oscillatory=[v for v in z if .15<v.imag/(2*np.pi)<1.5]
            if oscillatory:
                v=max(oscillatory,key=lambda x:x.real)
                lowmode.append([v.imag/(2*np.pi),-v.real,-v.real/abs(v)])
        rows.append(dict(controller=c,stable_count=int(sum(stability<0)),
            maximum_pole_real=float(max(stability)),external_peak_ratios=ratios,
            hf_rate_coefficient_ratio=span(abs(hf)),hf_phase_change_deg=span(np.angle(hf,deg=True)),
            angle_feedback_ratio=c['K']/CURRENT['K'],
            mode_span=np.quantile(lowmode,[0,.5,1],axis=0).tolist()))
    save('linear_grid.json',dict(reference=CURRENT,models=len(pool),screen_count=int(screen.sum()),
        frequencies_hz=[.05,5],rows=rows,
        interpretation='Finite low-frequency model envelope, two external lag allocations. HF controller coefficients are not a vibration/stability prediction. No pool rows removed.'))
    print('GRID',len(rows),'models',len(pool),flush=True)
    for row in sorted(rows,key=lambda r:r['external_peak_ratios']['theta']['full'][-1])[:12]:
        print(row['controller']['name'],'theta',np.round(row['external_peak_ratios']['theta']['full'],3),
            'HF',np.round(row['hf_rate_coefficient_ratio'],3),'stable',row['stable_count'],flush=True)
    return rows


def plant_matrices(pool, allocation, dt=DT):
    """Continuous realization reproducing prior nominal q/angle/wheel channels.

    actuator: x=[theta,q,body_torque,wheel,wheel_torque,angle_lag]
    sensor:   x=[theta,q,filtered_theta,wheel,wheel_torque,angle_lag]
    External d bypasses the body torque lag only in the actuator allocation.
    Wheel is the prior effective absolute-wheel channel, not a coupled calibrated
    motor/body mechanical model. Its identified independent lag is retained.
    """
    allA=[];allB=[];allE=[];allC=[]
    for g,j,jw,tq,tw,alpha,tz,tp in pool:
        A=np.zeros((6,6));B=np.zeros((6,2));C=np.zeros((3,6))
        A[0,1]=1;A[1,0]=g/j;B[1,1]=1/j
        if allocation=='actuator':
            A[1,2]=-1/j;A[2,2]=-1/tq;B[2,0]=1/tq
            C[0,1]=1;angle_state=0
        else:
            B[1,0]=-1/j;A[2,0]=1/tq;A[2,2]=-1/tq
            C[0,0]=1/tq;C[0,2]=-1/tq;angle_state=2
        A[3,4]=1/jw;A[4,4]=-1/tw;B[4,0]=1/tw;C[2,3]=1
        if tp>0:
            A[5,angle_state]=1/tp;A[5,5]=-1/tp
            C[1,angle_state]=alpha*tz/tp;C[1,5]=alpha*(1-tz/tp)
        else:
            assert tz==0
            A[5,5]=-100;C[1,angle_state]=alpha
        aug=np.zeros((8,8));aug[:6,:6]=A;aug[:6,6:]=B
        discrete=expm(aug*dt)
        allA.append(discrete[:6,:6]);allB.append(discrete[:6,6]);allE.append(discrete[:6,7]);allC.append(C)
        # Independent channel audit at several frequencies before simulation.
        for f in [.55,2.2,5.]:
            s=2j*np.pi*f
            h=C@np.linalg.solve(s*np.eye(6)-A,B)
            pq=s/((g-j*s*s)*(1+tq*s));pw=1/(jw*s*(1+tw*s))
            pt=pq/s*alpha*(1+tz*s)/(1+tp*s)
            assert np.allclose(h[:,0],[pq,pt,pw],rtol=1e-8,atol=1e-9)
            factor=(1+tq*s) if allocation=='actuator' else 1
            assert np.allclose(h[:,1],[-pq*factor,-pt*factor,0],rtol=1e-8,atol=1e-9)
    return tuple(np.array(v) for v in [allA,allB,allE,allC])


def simulate(matrices,c,pulses,limited=True,dt=DT,keep=False):
    A,B,E,C=matrices
    ncase,nmodel=pulses.shape[1:]
    state=np.zeros((ncase,nmodel,6));qp=np.zeros((ncase,nmodel));qfp=qp.copy();qb=qp.copy();wp=qp.copy()
    b8=np.tan(np.pi*8*dt)/(1+np.tan(np.pi*8*dt));a8=1-2*b8
    fc=c.get('shelf_hz',1.5);bl=np.tan(np.pi*fc*dt)/(1+np.tan(np.pi*fc*dt));al=1-2*bl
    rate_add=c.get('Rlow',c['R'])-c['R'];W=c['K']*c['V']
    theta_max=np.zeros_like(qp);qmax=qp.copy();umax=qp.copy();rawmax=qp.copy();wmin=qp.copy();wmax=qp.copy();sat=qp.copy();iae=qp.copy()
    outside_last=np.zeros_like(qp);reverse=np.zeros_like(qp);forward=np.zeros_like(qp)
    traces=[]
    for i,pulse in enumerate(pulses):
        y=np.einsum('mij,cmj->cmi',C,state,optimize=True)
        q,theta,wheel=y[:,:,0],y[:,:,1],y[:,:,2]
        qf=b8*(q+qp)+a8*qfp
        qb=bl*(qf+qfp)+al*qb
        used_wheel=wp+q
        if limited:
            trim=np.clip(-W/c['K']*used_wheel,-np.pi/60,np.pi/60)
            ref=np.clip(trim,-np.pi/60,np.pi/60)
            rate_ref=np.clip(c['K']/c['R']*(ref-theta),-.5,.5)
            raw=c['R']*(qf-rate_ref)+rate_add*qb
            u=np.clip(raw,-1.6,1.6)
        else:
            raw=c['K']*theta+c['R']*qf+rate_add*qb+W*used_wheel;u=raw
        theta_max=np.maximum(theta_max,abs(theta));reverse=np.maximum(reverse,-theta);forward=np.maximum(forward,theta)
        qmax=np.maximum(qmax,abs(q));umax=np.maximum(umax,abs(u));rawmax=np.maximum(rawmax,abs(raw))
        wmin=np.minimum(wmin,wheel);wmax=np.maximum(wmax,wheel)
        sat+=(abs(raw)>1.6)*dt
        iae+=abs(theta)*dt
        outside=(abs(theta)*DEG>.05)|(abs(qf)*DEG>.3)
        outside_last[outside]=i*dt
        if keep and i%5==0: traces.append(np.stack([theta,q,wheel,u],axis=-1))
        state=np.einsum('mij,cmj->cmi',A,state,optimize=True)+B[None,:,:]*u[:,:,None]+E[None,:,:]*pulse[:,:,None]
        qp=q;qfp=qf;wp=wheel-q
    return dict(angle_peak_deg=theta_max*DEG,first_direction_peak_deg=forward*DEG,
        reverse_peak_deg=reverse*DEG,reverse_over_first=reverse/np.maximum(forward,1e-12),rate_peak_deg_s=qmax*DEG,
        torque_peak_nm=umax,raw_torque_peak_nm=rawmax,saturation_s=sat,iae_deg_s=iae*DEG,
        wheel_min_rpm=wmin*30/np.pi,wheel_max_rpm=wmax*30/np.pi,
        recovery_last_exit_s=outside_last,
        recovery_censored=outside_last>=(len(pulses)*dt-2),
        trajectories=np.array(traces) if keep else None)


def pulse_array(nmodel,durations,impulses,seconds=12.,dt=DT):
    t=np.arange(round(seconds/dt))*dt
    result=np.zeros((len(t),len(durations),nmodel))
    for i,duration in enumerate(durations):
        m=t<duration
        shape=np.sin(np.pi*(t[m]+dt/2)/duration)
        shape/=sum(shape)*dt
        result[m,i]=shape[:,None]*impulses[i]
    return result


def simulation_stage(pool,screen):
    configs=[CURRENT,STATIC,config(100,11.5,1.5),config(100,12.5,1.5),
        config(100,14,1.5),config(108,12.5,1.5),config(116,12.5,1.5),config(100,12.5,2.5)]
    durations=np.array([.05,.15,.30])
    levels=np.array([.5,.8])
    output=[];raw_arrays={}
    for allocation in ['sensor','actuator']:
        matrices=plant_matrices(pool,allocation)
        unit=pulse_array(len(pool),durations,np.ones((3,len(pool))))
        linear=simulate(matrices,CURRENT,unit,limited=False)
        impulses=np.concatenate([level/linear['angle_peak_deg'] for level in levels],axis=0)
        ds=np.tile(durations,len(levels))
        pulses=pulse_array(len(pool),ds,impulses)
        reference=None
        for c in configs:
            result=simulate(matrices,c,pulses,limited=True)
            if reference is None: reference=result
            rows=[]
            for i,(duration,level) in enumerate(zip(ds,np.repeat(levels,3))):
                metrics={k:dict(full=span(v[i]),screen=span(v[i,screen])) for k,v in result.items()
                         if k not in ['trajectories','recovery_censored']}
                for k in ['angle_peak_deg','reverse_peak_deg','iae_deg_s','recovery_last_exit_s']:
                    value=result[k][i]/np.maximum(reference[k][i],1e-12)
                    metrics[k]['ratio_to_current']=dict(full=span(value),screen=span(value[screen]))
                wheel=np.maximum(abs(result['wheel_min_rpm'][i]),abs(result['wheel_max_rpm'][i]))
                basewheel=np.maximum(abs(reference['wheel_min_rpm'][i]),abs(reference['wheel_max_rpm'][i]))
                metrics['wheel_excursion_ratio']=dict(full=span(wheel/basewheel),screen=span((wheel/basewheel)[screen]))
                rows.append(dict(duration_s=float(duration),linear_current_target_peak_deg=float(level),
                    input_equivalent_impulse_span=span(impulses[i]),metrics=metrics,
                    recovery_censored_count=int(sum(result['recovery_censored'][i])),
                    headroom_with_abs300rpm_initial_min=float(2000-300-max(wheel))))
            output.append(dict(allocation=allocation,controller=c,scenarios=rows))
            for k,v in result.items():
                if v is not None:raw_arrays[f'{allocation}_{c["name"]}_{k}']=v
            print('SIM',allocation,c['name'],'angle ratio',np.round(span((result['angle_peak_deg']/reference['angle_peak_deg']).flatten()),3),
                'sat max',round(float(result['saturation_s'].max()),3),flush=True)
    np.savez_compressed(HERE/'simulated_arrays.npz',**raw_arrays)
    save('pulse_scenarios.json',dict(reference=CURRENT,models=len(pool),screen_count=int(screen.sum()),
        duration_s=12.,dt=DT,rows=output,
        normalization='For each model/lag allocation/pulse duration choose one common input amplitude so the unlimited CURRENT controller would peak at 0.5 or 0.8 deg. All candidates then receive that identical input with limits enabled. Not a measured force estimate.',
        limitations=['Independent nominal command channel models, no coupled calibrated physical plant.',
            'No measured external force/contact; half-sine pulse duration 50/150/300 ms is an explicit scenario.',
            'No autonomous background, additional HF resonance, voltage/back-EMF torque derating or road/turn dynamics.',
            'Recovery is last band exit within 12 s with at least 2 s remaining, using angle 0.05 deg and LP8 rate 0.3 deg/s.',
            'Wheel values are excursion about equilibrium; +/-300 rpm initial speed is checked by a worst-direction offset only.']))


def closed_discrete(matrices,c):
    A,B,E,C=matrices;n=len(A)
    F=np.zeros((n,10,10));U=np.zeros((n,10));D=U.copy();Cout=np.zeros((n,3,10))
    b8=np.tan(np.pi*8*DT)/(1+np.tan(np.pi*8*DT));a8=1-2*b8
    bl=np.tan(np.pi*c.get('shelf_hz',1.5)*DT)/(1+np.tan(np.pi*c.get('shelf_hz',1.5)*DT));al=1-2*bl
    q=np.zeros((n,10));q[:,:6]=C[:,0];theta=q.copy();theta[:,:6]=C[:,1]
    wheel=q.copy();wheel[:,:6]=C[:,2]
    qf=b8*q;qf[:,6]+=b8;qf[:,7]+=a8
    qb=bl*qf;qb[:,7]+=bl;qb[:,8]+=al
    used=q.copy();used[:,9]+=1
    raw=c['K']*theta+c['R']*qf+(c.get('Rlow',c['R'])-c['R'])*qb+c['K']*c['V']*used
    F[:,:6,:6]=A;F[:,:6,:]+=B[:,:,None]*raw[:,None,:]
    F[:,6]=q;F[:,7]=qf;F[:,8]=qb;F[:,9]=wheel-q
    U[:,:6]=B;D[:,:6]=E;Cout[:,:,:6]=C
    return F,U,D,Cout


def validate_and_braking(pool,screen):
    configs=[CURRENT,STATIC,config(100,11.5,1.5),config(100,12.5,1.5),config(100,14,1.5),
             config(108,12.5,1.5),config(116,12.5,1.5),config(100,12.5,2.5)]
    audits=[]
    for allocation in ['sensor','actuator']:
        matrices=plant_matrices(pool,allocation)
        for c in configs:
            F,U,D,C=closed_discrete(matrices,c)
            poles=np.linalg.eigvals(F)
            audit=dict(allocation=allocation,name=c['name'],stable_count=int(sum(np.max(abs(poles),axis=1)<1)),
                       largest_pole_magnitude=float(abs(poles).max()))
            assert audit['stable_count']==len(pool)
            # A second independent state-space recurrence checks simulator
            # filter ordering and wheel feedback alignment (unlimited case).
            indices=[0,130,260,390,523]
            sub=tuple(v[indices] for v in matrices)
            force=pulse_array(len(indices),[.15],np.full((1,len(indices)),.1),seconds=2.)
            simulated=simulate(sub,c,force,limited=False,keep=True)['trajectories']
            state=np.zeros((len(indices),10));trace=[]
            FF=F[indices];DD=D[indices];CC=C[indices]
            for i,d in enumerate(force):
                if i%5==0:trace.append(np.einsum('mij,mj->mi',CC,state))
                state=np.einsum('mij,mj->mi',FF,state)+DD*d[0,:,None]
            trace=np.array(trace)
            diff=np.max(abs(trace-simulated[:,0][:,:,[1,0,2]]))
            assert diff<1e-9,(allocation,c['name'],diff)
            audit['independent_recurrence_max_difference']=float(diff)
            audits.append(audit)
    g,j,jw=pool[:,0],pool[:,1],pool[:,2]
    angles=[0,.5,.8,1.,1.5,2.]
    boundaries=[]
    for angle in angles:
        q=(1.6-g*angle/DEG)/np.sqrt(g*j)*DEG
        boundaries.append(dict(angle_deg=angle,outward_rate_upper_bound_deg_s=span(q),
            screen_outward_rate_upper_bound_deg_s=span(q[screen]),
            models_with_positive_braking_margin=int(sum(q>0))))
    braking=dict(assumptions='Ideal instantaneous max torque 1.6 command-equivalent Nm, linear body, no wheel-speed limit, exact state, no external force after release. Optimistic brake boundary, not a controller guarantee or calibrated physical tilt limit.',
        equation='J*theta_ddot=G*theta-u; q_out < (u_max-G*abs(theta))/sqrt(G*J)',
        zero_outward_rate_angle_limit_deg=span(1.6/g*DEG),
        boundary=boundaries,
        constant_max_torque_time_to_1700rpm_change_s=span(jw*(1700*np.pi/30)/1.6))
    save('validation_and_braking.json',dict(audits=audits,ideal_braking=braking))
    print('VALIDATED',len(audits),'full-pool sampled closed loops and independent recurrences',flush=True)
    print('BRAKING',json.dumps(braking),flush=True)


def replay():
    sys.path.insert(0,str(ROOT/'tools'))
    from analyze_phase_blocks import load_audited
    path=ROOT/'experiments/2026-11-4_manual/DYN100_manual_01.csv'
    _,d,_,_=load_audited(path);t=(d['ms']-d['ms'][0])*.001
    events=json.loads(MANUAL.read_text())['events'];rows=[]
    for add in [2.5,3.5,4.5,6.]:
        raw=8*(d['rate_filtered_rad_s']-d['dynamic_rate_ref_rad_s'])+add*d['rate_slow_rad_s']
        result=[]
        for e in events:
            mask=(t>=e['time_s']-.1)&(t<e['time_s']+8)
            result.append(dict(number=e['number'],raw_peak_nm=float(max(abs(raw[mask]))),
                observed_over_limit_s=float(sum(abs(raw[mask])>1.6)*.002)))
        rows.append(dict(rate_low=8+add,events=result))
    save('recorded_path_replay.json',dict(source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),rows=rows,
        interpretation='Recorded current-controller trajectory only. Candidate current/motion/saturation time are not observed or predicted by this replay.'))


def summarize(pool,screen):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    arrays=np.load(HERE/'simulated_arrays.npz')
    configs=[CURRENT,STATIC,config(100,11.5,1.5),config(100,12.5,1.5),config(100,14,1.5),
             config(108,12.5,1.5),config(116,12.5,1.5),config(100,12.5,2.5)]
    def values(c,key,mask=slice(None)):
        return np.concatenate([arrays[f'{a}_{c["name"]}_{key}'][:,mask].ravel() for a in ['sensor','actuator']])
    rows=[]
    for c in configs:
        row=dict(controller=c,ratios={},differences={},absolute={})
        for key in ['angle_peak_deg','reverse_peak_deg','iae_deg_s','recovery_last_exit_s','raw_torque_peak_nm']:
            row['ratios'][key]=dict(full=span(values(c,key)/values(CURRENT,key)),
                                  screen=span(values(c,key,screen)/values(CURRENT,key,screen)))
        row['differences']['saturation_s']=dict(full=span(values(c,'saturation_s')-values(CURRENT,'saturation_s')),
                                                screen=span(values(c,'saturation_s',screen)-values(CURRENT,'saturation_s',screen)))
        for key in ['angle_peak_deg','reverse_over_first','saturation_s','recovery_last_exit_s','raw_torque_peak_nm']:
            row['absolute'][key]=span(values(c,key))
        rows.append(row)
    # A typical row is selected by standardized distance to the working-set
    # medians, before viewing its candidate performance.
    scale=np.std(pool[screen],axis=0);scale[scale<1e-12]=1
    distance=np.sum(((pool-np.median(pool[screen],axis=0))/scale)**2,axis=1)
    distance[~screen]=np.inf;idx=int(np.argmin(distance))
    chosen=[CURRENT,config(100,12.5,1.5),config(100,12.5,2.5),config(100,14,1.5)]
    labels=['D0: current','A: low 12.5, 1.5 Hz','C: low 12.5, 2.5 Hz','B: low 14, 1.5 Hz']
    matrices=plant_matrices(pool[[idx]],'actuator')
    unit=pulse_array(1,[.15],np.ones((1,1)))
    unit_result=simulate(matrices,CURRENT,unit,limited=False)
    impulse=.8/unit_result['angle_peak_deg'];pulses=pulse_array(1,[.15],impulse)
    traces=[]
    for c in chosen:traces.append(simulate(matrices,c,pulses,keep=True)['trajectories'][:,0,0])
    tt=np.arange(len(traces[0]))*.01
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True,layout='constrained')
    for trace,label in zip(traces,labels):
        for ax,col,scale_value in zip(axes,[0,3,2],[DEG,1,30/np.pi]):ax.plot(tt,trace[:,col]*scale_value,label=label,lw=1.4)
    axes[0].axhspan(-.05,.05,color='gray',alpha=.12)
    for limit in [-1.6,1.6]:axes[1].axhline(limit,color='gray',ls='--',lw=.8)
    for ax,label in zip(axes,['Model reported roll (deg)','Command (nominal Nm)','Wheel excursion (rpm)']):
        ax.set_ylabel(label);ax.grid(alpha=.2);ax.set_xlim(0,8)
    axes[0].legend(fontsize=9,ncol=2)
    axes[0].set_title(f'Same 150 ms pulse, typical model #{idx}; simulated, not measured')
    axes[-1].set_xlabel('Time from pulse start (s)')
    fig.savefig(HERE/'pulse_comparison.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    use=[next(r for r in rows if r['controller']['name']==c['name']) for c in chosen[1:]]
    short=['A: 12.5 / 1.5 Hz','C: 12.5 / 2.5 Hz','B: 14 / 1.5 Hz']
    for ax,key,title in zip(axes,['angle_peak_deg','reverse_peak_deg'],['Largest angle','Reverse swing']):
        for i,(row,label) in enumerate(zip(use,short)):
            lo,mid,hi=np.array(row['ratios'][key]['full'])*100-100
            ax.errorbar(mid,i,xerr=[[mid-lo],[hi-mid]],fmt='o',capsize=5)
        ax.axvline(0,color='gray',ls='--');ax.set_yticks(range(3),short);ax.set_xlabel('Change from current controller (%)')
        ax.set_title(title);ax.grid(axis='x',alpha=.2)
    fig.suptitle('Full 524-model scenario envelopes; not confidence intervals')
    fig.savefig(HERE/'candidate_ranges.png',dpi=150);plt.close(fig)
    theta=np.linspace(0,2.5,251)
    q=(1.6-pool[:,0,None]*theta[None,:]/DEG)/np.sqrt(pool[:,0,None]*pool[:,1,None])*DEG
    lo,mid,hi=np.maximum(np.quantile(q,[0,.5,1],axis=0),0)
    fig,ax=plt.subplots(figsize=(8,5),layout='constrained')
    ax.fill_between(theta,lo,hi,alpha=.2,label='524-model boundary spread')
    ax.plot(theta,lo,label='Smallest ideal margin');ax.plot(theta,mid,ls='--',label='Median ideal margin')
    ax.set(xlabel='Model lean angle away from equilibrium (deg)',ylabel='Outward angular speed (deg/s)',
           title='Ideal braking upper bound: instantaneous 1.6 nominal Nm',xlim=(0,2.5),ylim=(0,7))
    ax.legend();ax.grid(alpha=.2)
    fig.savefig(HERE/'ideal_braking_bound.png',dpi=150);plt.close(fig)
    for c in chosen:
        fc=c['shelf_hz'];b=np.tan(np.pi*fc*DT)/(1+np.tan(np.pi*fc*DT))
        c['implementation']=dict(rate_add=c['Rlow']-c['R'],b=float(b),a=float(1-2*b),
                                  firmware_available=c['name']=='D0_current')
    phase_path=ROOT/'experiments/2026-11-4_amplitude/analysis/phase/DYN100_p21_blocks.json'
    part=json.loads(phase_path.read_text())['fourier']['rate_rad_s']['by_amplitude']['0.018']
    h=complex(part['h_real'],part['h_imag'])/DEG
    empirical=[]
    for c in chosen:
        term=(prior.cf(c,2j*np.pi*.55)-prior.cf(CURRENT,2j*np.pi*.55))*h
        den=1-term;radius=.1*abs(term)
        empirical.append(dict(name=c['name'],frequency_hz=.55,amplitude_ratio=float(1/abs(den)),
            phase_change_deg=float(-np.angle(den,deg=True)),
            extra_10pct_complex_H_error_ratio_bounds=[float(1/(abs(den)+radius)),float(1/(abs(den)-radius))]))
    save('summary.json',dict(rows=rows,selected=chosen,typical_model_original_index=idx,
        typical_model_parameters=pool[idx],typical_scenario_equivalent_impulse=float(impulse[0,0]),
        recommended='K100_L12.5_F2.5',screen_count=int(screen.sum()),
        trajectories_count=len(configs)*len(pool)*2*3*2,
        empirical_profile21_feedback_check=empirical,
        empirical_check_source_sha256=hashlib.sha256(phase_path.read_bytes()).hexdigest(),
        empirical_check_equation='q_new/q_old=1/(1-DeltaCq*Hq_from_motor_injection), same K/W/plant. Applies to same-frequency local linear q response to a fixed disturbance; not full transient peak.',
        interpretation='Finite model/input envelopes, not confidence intervals. A typical model is only used for the illustrative plot.'))
    print('SUMMARY typical model',idx,'recommend K100_L12.5_F2.5',flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--stage',choices=['grid','sim','validate','replay','summary','all'],default='all');args=parser.parse_args()
    pool=np.load(POOL)['relaxed'];screen=np.load(SCREEN)['joint_max_error']<=.1
    hashes={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in [POOL,SCREEN,MANUAL]}
    if args.stage in ['grid','all']:grid(pool,screen)
    if args.stage in ['sim','all']:simulation_stage(pool,screen)
    if args.stage in ['validate','all']:validate_and_braking(pool,screen)
    if args.stage in ['replay','all']:replay()
    if args.stage in ['summary','all']:summarize(pool,screen)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())
    save('sources.json',dict(sha256=hashes,unchanged=True))


if __name__=='__main__':main()
