"""Observed HF constraints, feedback shaping, and explicitly hypothetical stress modes.

No firmware changes. Nominal pole calculations are continuous approximations;
digital filter frequency responses use the actual bilinear mapping at 500 Hz.
"""
from pathlib import Path
import io,json,re,itertools
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
SOURCE=OUT.parent/'model_ensemble_20261102'
ensemble=json.loads((SOURCE/'results.json').read_text())
pool=np.load(SOURCE/'model_members.npz')['relaxed']
names=['G','J','Jw','Tq','Tw','alpha','Tzero','Tpole']
reps=np.array([[r['parameters'][k] for k in names] for r in ensemble['representatives']])
EXP=ROOT/'experiments/2026-11-2_gain_scan'
outcomes=json.loads((EXP/'analysis/outcomes.json').read_text())
K=104.04;W=K*.00005;DT=.002

def model_parts(p):
    g,j,jw,tq,tw,a,tz,tp=p
    body=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
    wheel=np.polymul([jw,0],[tw,1])
    theta=a*np.array([tz,1]);rate=np.polymul([1,0],[tp,1])
    return body,wheel,theta,rate

def components(p,f):
    p=np.atleast_2d(p);s=2j*np.pi*np.asarray(f)[None,:]
    g,j,jw,tq,tw,a,tz,tp=[p[:,i,None] for i in range(8)]
    q=s/((g-j*s*s)*(1+tq*s));wheel=1/(jw*s*(1+tw*s))
    theta=q/s*a*(1+tz*s)/(1+tp*s)
    return q,wheel,theta

def filt(name,r,num,den):
    return dict(name=name,R=r,num=np.array(num,dtype=float),den=np.array(den,dtype=float))

def lp(fc):
    wc=2/DT*np.tan(np.pi*fc*DT) # prewarp prototype pole
    return np.array([wc]),np.array([1,wc])

wn=2/DT*np.tan(np.pi*23.4*DT)
notch_num=np.array([1,2*.04*wn,wn*wn]);notch_den=np.array([1,2*.30*wn,wn*wn])
filters=[filt('A_raw_R9',9,[1],[1]),filt('S2_raw_R11',11,[1],[1]),
    filt('R9_LP8',9,*lp(8)),filt('R10_LP5',10,*lp(5)),filt('R10_LP8',10,*lp(8)),
    filt('R10_LP12',10,*lp(12)),filt('R10_notch',10,notch_num,notch_den),
    filt('R10_notch_LP12',10,np.polymul(notch_num,lp(12)[0]),np.polymul(notch_den,lp(12)[1]))]

def filter_h(c,f,digital=False):
    f=np.asarray(f)
    s=1j*2/DT*np.tan(np.pi*f*DT) if digital else 2j*np.pi*f
    return np.polyval(c['num'],s)/np.polyval(c['den'],s)

def char_poly(p,c):
    b,w,t,q=model_parts(p);n,d=c['num'],c['den']
    out=np.polymul(np.polymul(b,w),d)
    out=np.polyadd(out,-K*np.polymul(np.polymul(t,w),d))
    out=np.polyadd(out,-c['R']*np.polymul(np.polymul(q,w),n))
    return np.trim_zeros(np.polyadd(out,-W*np.polymul(b,d)),'f')

def denominator(p,f,c,digital_filter=False):
    q,w,t=components(p,f)
    return 1-K*t-c['R']*filter_h(c,f,digital_filter)*q-W*w

# Characterize observed strong oscillation windows; these are NOT performance
# comparison windows and are selected solely to describe the mode and feedback path.
observed=[]
for row in outcomes['records']:
    name=row['name'];lines=(EXP/'raw'/(name+'.csv')).read_text(encoding='utf-8-sig').splitlines()
    cols=next(l for l in lines if l.startswith('tick,')).split(',')
    arr=np.loadtxt(io.StringIO('\n'.join(l for l in lines if l and l[0].isdigit())),delimiter=',')
    d=dict(zip(cols,arr.T));start=np.flatnonzero(d['run_id']>0)[0];time=(d['tick']-d['tick'][start])*.002
    if row['state']=='ABORTED':lo,hi=row['exit_time_s']-2,row['exit_time_s']
    else:
        win=max([v for v in row['rolling_5s'] if v['high_band']],key=lambda v:v['high_band']['rate_rms_20_200_deg_s'])
        lo,hi=win['start_s'],win['end_s']
    mask=(time>=lo)&(time<hi)&(d['mode']==2)&(d['faults']==0)
    tt=time[mask];tt=tt-tt.mean()
    keys=['rate_rad_s','roll_rad','wheel_rpm','base_nm','iq_ma','applied_nm']
    scales=np.array([1,1,np.pi/30,1,.001,1])
    y=np.column_stack([d[k][mask] for k in keys])*scales
    best=None
    for f in np.arange(20.,28.0001,.01):
        x=np.column_stack([np.ones(len(tt)),tt,np.cos(2*np.pi*f*tt),np.sin(2*np.pi*f*tt)])
        beta=np.linalg.lstsq(x,y[:,0],rcond=None)[0]
        error=np.mean((y[:,0]-x@beta)**2)
        if best is None or error<best[0]:best=(error,f,x)
    error,f,x=best;beta=np.linalg.lstsq(x,y,rcond=None)[0];h=beta[2]-1j*beta[3]
    rate,theta,wheel,u,iq,inj=h;tu=row['tuning'];k=tu['rate_kp']*tu['roll_kp'];w=k*tu['speed_kp']
    contributions=np.array([tu['rate_kp']*rate,k*theta,w*(wheel+rate)])
    assert abs(sum(contributions)/u-1)<.01
    rec=dict(name=name,window_s=[lo,hi],selected_for='Strong oscillation characterization only; not unbiased run performance.',
        frequency_hz=float(f),rate_sine_peak_deg_s=float(abs(rate)*180/np.pi),
        base_sine_peak_nm=float(abs(u)),iq_sine_peak_a=float(abs(iq)),
        injection_at_mode_peak_nm=float(abs(inj)),
        rate_sine_explained_fraction=float(1-error/np.var(y[:,0])),
        controller_complex_closure_error=float(abs(sum(contributions)/u-1)),
        rate_term_over_base=float(abs(contributions[0]/u)),angle_term_over_base=float(abs(contributions[1]/u)),
        wheel_term_over_base=float(abs(contributions[2]/u)),
        base_over_rate_magnitude=float(abs(u/rate)),base_over_rate_phase_deg=float(np.angle(u/rate,deg=True)),
        iq_over_base_phase_deg=float(np.angle(iq/u,deg=True)),
        iq_over_base_gain_A_per_nominal_Nm=float(abs(iq/u)),
        shaping_fixed_trace=[])
    for c in filters:
        # Hold the measured trajectory fixed: algebraic feedback contribution only.
        v=K*theta+c['R']*filter_h(c,[f],True)[0]*rate+W*(wheel+rate)
        rec['shaping_fixed_trace'].append(dict(name=c['name'],base_phasor_ratio=float(abs(v/u))))
    observed.append(rec)

freq=np.unique(np.r_[np.geomspace(.15,150,1000),.55,.7,3,20,22,23.4,25,30])
q,pw,pt=components(pool,freq)
base_den=denominator(pool,freq,filters[0]);base_q=q/base_den
low=freq<=3;hf=(freq>=20)&(freq<=30)
results=[]
for c in filters:
    poles=[np.roots(char_poly(p,c)) for p in pool]
    decay=np.array([-max(p.real) for p in poles])
    den=denominator(pool,freq,c);hq=q/den
    ratio=abs(hq[:,low]).max(axis=1)/abs(base_q[:,low]).max(axis=1)
    # Assumed additive uncertainty: an extra measured-q response also enters
    # absolute-wheel approximation via +q. Allowance is a frequency-local budget.
    fd=filter_h(c,freq,True);den_d=denominator(pool,freq,c,True)
    allowance=abs(den_d)/abs(c['R']*fd+W)
    points=[.55,.7,3,20,23.4,30,100]
    fh=filter_h(c,points,True)
    results.append(dict(name=c['name'],R=c['R'],analog_num=c['num'].tolist(),analog_den=c['den'].tolist(),
        nominal_stable_members=int(np.sum(decay>0)),nominal_total_members=len(pool),min_decay=float(decay.min()),
        low_band_rate_peak_ratio_range=[float(ratio.min()),float(ratio.max())],
        digital_filter_points=[dict(frequency_hz=float(f),gain=float(abs(v)),phase_deg=float(np.angle(v,deg=True)),
             rate_feedback_coefficient=float(abs(c['R']*v+W))) for f,v in zip(points,fh)],
        additive_q_uncertainty_budget_20_30_min=float(allowance[:,hf].min()),
        budget_interpretation='Frequency-local |Dnom|/|R*F+W| for a specified additive q channel. Not an identified uncertainty bound or all-frequency certificate.',
        continuous_vs_digital_filter_den_relative_max_low=float(np.max(abs(den_d[:,low]/den[:,low]-1)))))

# Hypothetical frozen operating-point resonances, not fitted physical parameters.
# dq/du = a * 2*zeta*wn*s / [(s^2+2*zeta*wn*s+wn^2)*(1+delay*s)]
# dtheta = beta*dq/s; dwheel_abs = eta*dq. Low-point perturbation gate keeps
# these scenarios close to the original low-frequency observations.
scenarios=[];kept=[];lowf=np.array([.55,.7])
for pi,p in enumerate(reps):
    q0,w0,t0=components(p,lowf);d0=denominator(p,lowf,filters[0]);h0=q0/d0
    for a,zeta,delay,fr,beta,eta in itertools.product([.06,.08,.10,.12,.16],[.02,.05,.10],[0.,.002,.005],[22.,23.5,25.],[0.,1.],[0.,1.]):
        z=2j*np.pi*lowf;wr=2*np.pi*fr;c0=a*2*zeta*wr
        dd=c0*z/((z*z+2*zeta*wr*z+wr*wr)*(1+delay*z))
        hh=(q0+dd)/(1-K*(t0+beta*dd/z)-9*(q0+dd)-W*(w0+eta*dd))
        err=float(np.max(abs(hh/h0-1)))
        if err>.10:continue
        b,w,theta,rate=model_parts(p)
        extra_den=np.polymul([1,2*zeta*wr,wr*wr],[delay,1])
        margins=[]
        for c in filters:
            # The s in the bandpass numerator analytically cancels dtheta's 1/s.
            feedback=np.polyadd(c['R']*np.polymul([1,0],c['num']),np.polymul([eta*W,beta*K],c['den']))
            poly=np.polyadd(np.polymul(char_poly(p,c),extra_den),-c0*np.polymul(np.polymul(b,w),feedback))
            margins.append(float(-max(np.roots(np.trim_zeros(poly,'f')).real)))
        kept.append(margins)
        scenarios.append(dict(representative=pi+1,a=a,zeta=zeta,lag_s=delay,f_hz=fr,beta=beta,eta=eta,
            low_point_relative_change=err,decay_by_filter=margins))
kept=np.array(kept)
for i,row in enumerate(results):
    row['stress_stable_scenarios']=int(np.sum(kept[:,i]>0));row['stress_total']=len(kept)
    row['stress_min_decay']=float(kept[:,i].min())

# Independent algebra checks and exact digital response checks.
p=reps[0]
for c in filters:
    b,w,t,qnum=model_parts(p)
    for f in [.55,23.4,80]:
        z=2j*np.pi*f
        value=np.polyval(char_poly(p,c),z)/(np.polyval(b,z)*np.polyval(w,z)*np.polyval(c['den'],z))
        assert np.allclose(value,denominator(p,[f],c)[0,0])
        zz=np.exp(2j*np.pi*f*DT);mapped=2/DT*(1-1/zz)/(1+1/zz)
        assert np.allclose(filter_h(c,[f],True)[0],np.polyval(c['num'],mapped)/np.polyval(c['den'],mapped))
assert np.isclose(abs(filter_h(filters[-2],[23.4],True)[0]),.04/.30)
for sc in scenarios[::max(1,len(scenarios)//12)]:
    p=reps[sc['representative']-1];b,w,tt,qn=model_parts(p);wr=2*np.pi*sc['f_hz'];cc=sc['a']*2*sc['zeta']*wr
    ed=np.polymul([1,2*sc['zeta']*wr,wr*wr],[sc['lag_s'],1])
    for c in [filters[0],filters[-1]]:
        fb=np.polyadd(c['R']*np.polymul([1,0],c['num']),np.polymul([sc['eta']*W,sc['beta']*K],c['den']))
        poly=np.polyadd(np.polymul(char_poly(p,c),ed),-cc*np.polymul(np.polymul(b,w),fb))
        for f in [.7,sc['f_hz']]:
            z=2j*np.pi*f;delta=cc*z/np.polyval(ed,z)
            value=np.polyval(poly,z)/(np.polyval(b,z)*np.polyval(w,z)*np.polyval(c['den'],z)*np.polyval(ed,z))
            expected=denominator(p,[f],c)[0,0]-(c['R']*filter_h(c,[f])[0]+sc['eta']*W+sc['beta']*K/z)*delta
            assert np.allclose(value,expected)

completed=json.loads((EXP/'analysis/completed/summary.json').read_text())['records']
excitation=[dict(name=r['name'],points=[{k:v[k] for k in ['frequency_hz','input_peak_nm','coherent_output_peak','relative_period_scatter','repeat_consistency','tone_to_adjacent']} for v in r['fourier']['rate_rad_s']]) for r in completed]
future_waveforms=[]
wave_time=np.arange(10000)*DT
for target in [1.6,2.2]:
    for amp in [.006,.009]:
        signal=.006*np.sin(2*np.pi*.55*wave_time)+amp*np.sin(2*np.pi*target*wave_time)
        spectrum=2*abs(np.fft.rfft(signal))/len(signal)
        bins=[11,round(target*20)]
        assert np.allclose(spectrum[bins],[.006,amp],rtol=0,atol=1e-12)
        other=spectrum.copy();other[bins]=0
        assert other.max()<1e-12
        future_waveforms.append(dict(frequencies_hz=[.55,target],tone_peaks_nm=[.006,amp],period_s=20,
            nominal_peak_bound_nm=.006+amp,ideal_sampled_peak_nm=float(max(abs(signal))),
            ideal_rms_nm=float(np.sqrt(np.mean(signal*signal))),
            status='Offline waveform proposal only, no new firmware profile. After feedback shaping validation, not authorized by this analysis as a current hardware test.'))
result=dict(observed_modes=observed,feedback_candidates=results,hypothetical_stress_scenarios=scenarios,
    hypothetical_stress_definition=dict(a=[.06,.08,.10,.12,.16],zeta=[.02,.05,.10],lag_s=[0,.002,.005],frequency_hz=[22,23.5,25],
        beta=[0,1],eta=[0,1],low_point_relative_change_limit=.10,
        warning='Scenario ranges are assumptions, not identified bounds or model probabilities. Frozen linear scenarios do not explain switching between growth and decay.'),
    excitation_quality=excitation,future_two_tone_waveforms=future_waveforms,
    checks='Nominal and augmented characteristic polynomials checked against direct frequency equations; bilinear mapping and exact notch center attenuation checked.',
    limitations=['Spontaneous closed-loop phasor ratios do not identify open-loop plant response.',
        'Fixed-trace feedback calculations do not predict the changed closed-loop trajectory.',
        'Continuous approximate poles and exact digital filter responses are not a complete sampled-data stability proof.',
        'No controller filter or excitation profile implemented onboard.'])
(OUT/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
fig,axes=plt.subplots(2,2,figsize=(13,8),layout='constrained')
for c in filters:
    if c['name'] in ['A_raw_R9','S2_raw_R11','R10_LP8','R10_notch','R10_notch_LP12']:
        fd=filter_h(c,freq,True)
        axes[0,0].semilogx(freq,20*np.log10(abs(c['R']*fd+W)),label=c['name'])
        axes[1,0].semilogx(freq,np.angle(fd,deg=True),label=c['name'])
        den=denominator(pool,freq,c);hq=components(pool,freq)[0]/den
        axes[0,1].plot(freq[low],np.median(abs(hq[:,low])*180/np.pi,axis=0),label=c['name'])
        den_d=denominator(pool,freq,c,True)
        allowance=abs(den_d)/abs(c['R']*fd+W)
        axes[1,1].plot(freq[hf],allowance[:,hf].min(axis=0),label=c['name'])
axes[0,0].set_ylabel('Rate feedback coefficient (dB, nominal units)');axes[0,0].legend(fontsize=7)
axes[1,0].set_ylabel('Digital filter phase (deg)');axes[1,0].set_xlabel('Frequency (Hz)')
axes[0,1].set_ylabel('Nominal rate / injection ((deg/s)/Nm)');axes[0,1].set_xlabel('Frequency (Hz)')
axes[1,1].set_ylabel('Local additive-q uncertainty budget');axes[1,1].set_xlabel('Frequency (Hz)')
for ax in axes.flat:ax.grid(alpha=.2)
for ax in axes[:,0]:ax.axvspan(22,25,color='red',alpha=.08)
fig.suptitle('Offline frequency shaping: nominal predictions and conditional uncertainty budgets')
fig.savefig(OUT/'feedback_frequency.png',dpi=145);plt.close(fig)
print('Observed',json.dumps(observed,indent=2))
print('Candidates',json.dumps(results,indent=2))
