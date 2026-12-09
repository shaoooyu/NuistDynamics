"""Continue design from measured R85_V35 without waiting for profile 17.

Two levels: existing-PID candidates and an offline frequency-shaped rate path.
Retains all 524 frozen model rows; exact digital filter FRFs and measured 2 ms
wheel alignment. Poles use continuous filter prototypes and delay Pade(1,1).
"""
from pathlib import Path
import sys
import json
import itertools
from math import comb
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
sys.path.insert(0,str(OUT.parent/'joint_gain_design_20261103'))
import analyze_joint_design as prior

FS=500.
FREQ=np.unique(np.r_[np.geomspace(.15,3,1000),.55,.7,1.6,2.2])
BASE=dict(name='B_R85_V35',K=104.04,R=8.5,V=.000035)


def cf_poly(c):
    wc=1000*np.tan(np.pi*8/FS)
    n=np.array([c['R']*wc]);d=np.array([1.,wc])
    if 'Rlow' in c:
        wb=1000*np.tan(np.pi*c['shelf_hz']/FS)
        n=wc*np.array([c['R'],c['Rlow']*wb])
        d=np.polymul([1.,wc],[1.,wb])
    if 'notch_hz' in c:
        wn=1000*np.tan(np.pi*c['notch_hz']/FS)
        n=np.polymul(n,[1,2*.04*wn,wn*wn])
        d=np.polymul(d,[1,2*.30*wn,wn*wn])
    return n,d


def cf(c,s,digital=True):
    a=1000*np.tanh(s*.001) if digital else s
    n,d=cf_poly(c)
    return np.polyval(n,a)/np.polyval(d,a)


def components(p,s):
    p=np.atleast_2d(p);s=np.atleast_1d(s)[None,:]
    g,j,jw,tq,tw,a,tz,tp=[p[:,k,None] for k in range(8)]
    q=s/((g-j*s*s)*(1+tq*s));w=1/(jw*s*(1+tw*s))
    th=q/s*a*(1+tz*s)/(1+tp*s)
    return q,w,th


def response(p,f,c,digital=True,pade=False):
    s=2j*np.pi*np.atleast_1d(f)
    q,w,th=components(p,s)
    lag=(1-.001*s)/(1+.001*s) if pade else np.exp(-.002*s)
    cw=lag*(w-q)+q
    K,R,V=c['K'],c['R'],c['V'];W=K*V
    C=cf(c,s,digital)
    D=1-K*th-C*q-W*cw
    E=-K*th-C*q+W*(lag-1)*q
    return dict(q=q/D,w=w/D,u=1/D,external_q=-q*(1-W*lag*w)/D,
        external_theta=-q*(1-W*lag*w)/(s*D),external_w=w*E/D,D=D,
        gyro_noise_to_u=(C+W)/D,angle_noise_to_u=K/D)


def poles(p,c):
    g,j,jw,tq,tw,a,tz,tp=p;K,W=c['K'],c['K']*c['V']
    b=np.polymul([-j,0,g],np.polymul([tq,1],[tp,1]))
    wd=np.polymul([jw,0],[tw,1]);qn=np.polymul([1,0],[tp,1]);tn=a*np.array([tz,1])
    n,d=cf_poly(c);nl=np.array([-.001,1]);dl=np.array([.001,1])
    den=np.polymul(np.polymul(b,wd),np.polymul(d,dl))
    den=np.polyadd(den,-K*np.polymul(np.polymul(tn,wd),np.polymul(d,dl)))
    den=np.polyadd(den,-np.polymul(np.polymul(qn,wd),np.polymul(n,dl)))
    den=np.polyadd(den,-W*np.polymul(b,np.polymul(d,nl)))
    den=np.polyadd(den,-W*np.polymul(np.polymul(qn,wd),np.polymul(d,np.polysub(dl,nl))))
    return np.roots(np.trim_zeros(den,'f')),(den,b,wd,d,dl)


def span(v):return [float(np.min(v)),float(np.median(v)),float(np.max(v))]


def bilinear(n,d):
    degree=max(len(n),len(d))-1
    def transform(coeff):
        out=np.zeros(degree+1)
        for i,coeff_i in enumerate(coeff):
            power=len(coeff)-1-i
            minus=np.array([comb(power,k)*(-1)**k for k in range(power+1)])
            plus=np.array([comb(degree-power,k) for k in range(degree-power+1)])
            out+=coeff_i*(2*FS)**power*np.polynomial.polynomial.polymul(minus,plus)
        return out
    bz,az=transform(n),transform(d)
    return bz/az[0],az/az[0]


def evaluate(p,c,base):
    rr=response(p,FREQ,c)
    metrics={key:span(np.max(abs(rr[key]),axis=1)/np.max(abs(base[key]),axis=1))
             for key in ['q','external_q','external_theta','w','external_w','u']}
    roots=[poles(pp,c)[0] for pp in p]
    slow=np.array([-max(z.real) for z in roots]);mode=[]
    for z in roots:
        zz=[v for v in z if 1<v.imag<15]
        if zz:
            v=max(zz,key=lambda v:v.real)
            mode.append([-v.real,v.imag/(2*np.pi),-v.real/abs(v)])
    return dict(count=len(p),stable_count=int(sum(slow>0)),slowest_decay=span(slow),
                ratios=metrics,mode_min=np.min(mode,axis=0).tolist(),mode_max=np.max(mode,axis=0).tolist(),
                q_peak_frequency=span(FREQ[np.argmax(abs(rr['q']),axis=1)]))


def main():
    pool=np.load(OUT.parent/'model_ensemble_20261102/model_members.npz')['relaxed']
    narrow=np.load(OUT.parent/'phase_block_design_20261103/compatible_models.npz')['members']
    bp=response(pool,FREQ,BASE);bn=response(narrow,FREQ,BASE)
    configs=[BASE,
        dict(name='N1_R85_V30',K=104.04,R=8.5,V=.000030),
        dict(name='N2_R80_V30',K=104.04,R=8.0,V=.000030),
        dict(name='N3_K100_R85_V30',K=100.,R=8.5,V=.000030),
        dict(name='N4_K108_R85_V30',K=108.,R=8.5,V=.000030),
        dict(name='N5_R85_V25',K=104.04,R=8.5,V=.000025),
        dict(name='N6_R80_V35',K=104.04,R=8.0,V=.000035),
        dict(name='DYN1_R105_R80_fc15',K=104.04,R=8.0,Rlow=10.5,shelf_hz=1.5,V=.000035),
        dict(name='DYN2_R115_R80_fc15',K=104.04,R=8.0,Rlow=11.5,shelf_hz=1.5,V=.000035),
        dict(name='DYN3_R105_R80_fc08',K=104.04,R=8.0,Rlow=10.5,shelf_hz=.8,V=.000035),
        dict(name='DYN4_R105_R80_fc25',K=104.04,R=8.0,Rlow=10.5,shelf_hz=2.5,V=.000035),
        dict(name='notch225',K=104.04,R=8.5,V=.000035,notch_hz=22.5)]
    for c in configs:
        for p in pool[::150]:
            zz,(den,b,wd,d,dl)=poles(p,c)
            for f in [.03,.55,2.2,22.]:
                s=2j*np.pi*f
                v=np.polyval(den,s)/(np.polyval(b,s)*np.polyval(wd,s)*np.polyval(d,s)*np.polyval(dl,s))
                assert np.allclose(v,response(p,[f],c,False,True)['D'][0,0],rtol=1e-9,atol=1e-9)
    grid=[]
    for K,R,V in itertools.product([96.,100.,104.04,108.,112.],[7.5,8.,8.5,9.],[25e-6,30e-6,35e-6,40e-6]):
        c=dict(K=K,R=R,V=V)
        grid.append(dict(**c,**evaluate(narrow,c,bn)))
    rows=[]
    points=[p for p in prior.old.measured_points() if p['name'] in ['A_lp8_p17','A_lp8_p19']]
    for c in configs:
        e=evaluate(pool,c,bp)
        hf=np.linspace(20,30,401);sf=2j*np.pi*hf
        ratio=abs(cf(c,sf)+c['K']*c['V'])/abs(cf(BASE,sf)+BASE['K']*BASE['V'])
        phase=np.angle((cf(c,sf)+c['K']*c['V'])/(cf(BASE,sf)+BASE['K']*BASE['V']),deg=True)
        small_f=np.array([.55,.7,1.6,2.2,3.,21.9,22.5,23.4,25.])
        ratio_points=abs(cf(c,2j*np.pi*small_f))/abs(cf(BASE,2j*np.pi*small_f))
        phases=np.angle(cf(c,2j*np.pi*small_f)/cf(BASE,2j*np.pi*small_f),deg=True)
        # Verify exact sampled-filter + pure-delay low poles on five pool rows.
        differences=[]
        for p in pool[::130]:
            z,_=poles(p,c)
            for z0 in [v for v in z if (1<v.imag<15 and abs(v)<15) or (abs(v.imag)<1e-7 and -.9<v.real<0)]:
                def residual(ss):
                    qq,ww,tt=components(p,ss)
                    used=np.exp(-.002*ss)*(ww-qq)+qq
                    dd=1-c['K']*tt-cf(c,ss)*qq-c['K']*c['V']*used
                    return dd[0,0]
                zr=complex(z0)
                for _ in range(30):
                    value=residual(zr)
                    if abs(value)<1e-11:break
                    step=1e-5*max(1,abs(zr))
                    deriv=(residual(zr+step)-residual(zr-step))/(2*step)
                    zr-=value/deriv
                assert abs(residual(zr))<1e-7
                differences.append(float(abs(zr-z0)))
        n,d=cf_poly(c);bz,az=bilinear(n,d)
        zz=np.exp(-2j*np.pi*small_f/FS)
        assert np.allclose(np.polynomial.polynomial.polyval(zz,bz)/np.polynomial.polynomial.polyval(zz,az),cf(c,2j*np.pi*small_f),rtol=1e-7)
        empirical=[]
        for point in points:
            sp=2j*np.pi*point['f']
            hw=np.exp(-.002*sp)*(point['wp']-point['qp'])+point['qp']
            base_den=1-(BASE['K']-104.04)*point['tp']-(cf(BASE,sp)-9*prior.old.filt(point['f']))*point['qp']-(BASE['K']*BASE['V']-104.04*.00005)*hw
            terms=np.array([(c['K']-BASE['K'])*point['tp']/base_den,
                (cf(c,sp)-cf(BASE,sp))*point['qp']/base_den,
                (c['K']*c['V']-BASE['K']*BASE['V'])*hw/base_den])
            dd=1-np.sum(terms,axis=0)
            sensitivity={}
            for eta in [.2,.4]:
                rad=eta*np.sum(abs(terms),axis=0)
                sensitivity[str(eta)]=[float(np.min(1/(abs(dd)+rad))),
                    float(np.max(1/(abs(dd)-rad))) if np.all(abs(dd)>rad) else None]
            empirical.append(dict(source=point['name'],frequency_hz=point['f'],
                ratio_to_estimated_B=span(1/abs(dd)),extra_relative_error_sensitivity=sensitivity))
        row=dict(**c,roll_P=c['K']/c['R'],metrics=e,
            high_q_feedback_ratio=span(ratio),high_q_feedback_phase_change_deg=span(phase),
            fixed_offset_wheel_ratio=BASE['V']/c['V'],angle_coefficient_ratio=c['K']/BASE['K'],
            cf_point_frequencies=small_f.tolist(),cf_point_ratios=ratio_points.tolist(),cf_point_phase_change_deg=phases.tolist(),
            low_pole_continuous_approx_error_max=float(max(differences)),
            digital_full_rate_path_b=bz.tolist(),digital_full_rate_path_a=az.tolist())
        row['estimated_B_frequency_check']=empirical
        if 'Rlow' in c:
            wb=1000*np.tan(np.pi*c['shelf_hz']/FS)
            row['shelf_implementation']=dict(lowpass_b=wb/(1000+wb),lowpass_a=(1000-wb)/(1000+wb),
                extra_rate_gain=c['Rlow']-c['R'],rate_high=c['R'],
                equation='qb[n]=b*(qf[n]+qf[n-1])+a*qb[n-1]; u=u_B+(Rhigh-8.5)*qf+(Rlow-Rhigh)*qb')
        rows.append(row)
        print(c['name'],'q',np.round(e['ratios']['q'],3),'angle',np.round(e['ratios']['external_theta'],3),
              'HF',np.round(span(ratio),3),'slow',np.round(e['slowest_decay'],3),flush=True)
    # Check grid resolution for every named controller once.
    fine=np.geomspace(.15,3,4000);b=response(pool,fine,BASE)
    for c,row in zip(configs,rows):
        rr=response(pool,fine,c)
        for key in ['q','external_theta']:
            pp=np.max(abs(rr[key]),axis=1)/np.max(abs(b[key]),axis=1)
            assert np.allclose(span(pp),row['metrics']['ratios'][key],rtol=.003)
    out=dict(reference=BASE,grid=grid,candidates=rows,
        interpretation=['All ratios refer to measured-working-point gains R85_V35, not original A.',
            'Model scenarios describe 0.15..3 Hz forced-response peaks, not autonomous RMS.',
            'Shelf/notch variants are offline designs: no such board command has been implemented.',
            'No nonlinear/HF plant stability probability inferred from finite low-frequency model roots.',
            '20..30 Hz numbers are controller coefficient changes; resulting vehicle vibration is not measured.'])
    (OUT/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    ff=np.geomspace(.15,100,1500)
    for idx in [0,1,2,7,8,11]:
        c=configs[idx];rr=response(pool,FREQ,c)
        axes[0].plot(FREQ,np.median(abs(rr['q']),axis=0)*180/np.pi,label=c['name'])
        axes[1].semilogx(ff,20*np.log10(abs(cf(c,2j*np.pi*ff))/abs(cf(BASE,2j*np.pi*ff))),label=c['name'])
    axes[0].set(xlabel='Hz',ylabel='Median q / injection (deg/s)/Nm',xlim=(.25,1.2))
    axes[1].set(xlabel='Hz',ylabel='Rate feedback / B (dB)',ylim=(-20,4))
    axes[1].axvspan(20,30,color='red',alpha=.06)
    for ax in axes:ax.grid(alpha=.25);ax.legend(fontsize=7)
    fig.suptitle('Next candidates relative to R85_V35: finite model predictions and exact controller response')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print('Grid',len(grid),'Full pool',len(pool),'Validated',len(rows),flush=True)


if __name__=='__main__':main()
