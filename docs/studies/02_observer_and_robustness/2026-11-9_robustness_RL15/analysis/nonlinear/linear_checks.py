"""Sampled local plant/controller poles and rate-feedback sensitivity.

Frozen slow reference, ideal angle measurement, ZOH actuator + exact 2 ms
plant, digital filters and encoder delay. No high-frequency flexible modes
are claimed to have been identified by this low-frequency grey-box model.
"""
import json
import numpy as np
import analyze_nonlinear as sim
from scipy.linalg import expm

def transition(p,K,W,Rl):
    G,J,Jw,tq,tw,*_=p
    A=np.zeros((5,5));A[0,1]=1;A[1,0]=G/J;A[1,3]=-1/J
    A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw
    B=np.array([0,0,0,1/tq,1/tw])
    augmented=np.zeros((6,6));augmented[:5,:5]=A;augmented[:5,5]=B
    zoh=expm(augmented*sim.DT);Ad=zoh[:5,:5];Bd=zoh[:5,5]
    # x=[theta,q,Omega,tau_b,tau_w,q_LP8,q_LP2.5,previous_relative_wheel]
    X=np.eye(8);u=K*X[0]+W*(X[7]+X[1])+8*X[5]+(Rl-8)*X[6]
    Y=np.empty((8,8));Y[:5]=Ad@X[:5]+Bd[:,None]*u
    b,a=sim.lp(8);Y[5]=b*(Y[1]+X[1])+a*X[5]
    b,a=sim.lp(2.5);Y[6]=b*(Y[5]+X[5])+a*X[6]
    Y[7]=X[2]-X[1]
    return Y

def main():
    old=sim.read(sim.OUT/'frozen_validation.json');new=sim.read(sim.OUT/'refined_validation.json')
    models=np.unique(np.vstack([old['frozen_models'],new['revised_models']]),axis=0)
    configs={'baseline':(106,.0036414,15),'RL16':(106,.0036414,16),'RL18':(106,.0036414,18),
        'K112':(112,.0036414,15),'K112_RL16':(112,.0036414,16),'K112_RL18':(112,.0036414,18),'W0032':(106,.0032,15)}
    out={'assumption':'Local ideal angle + frozen slow reference; unmodeled high-frequency mechanics excluded','model_count':len(models),'candidates':{}}
    freq=np.array([.55,1,2.5,8,10,20,30,50])
    def feedback(Rl):
        z=np.exp(-2j*np.pi*freq*sim.DT)
        b,a=sim.lp(8);lp8=b*(1+z)/(1-a*z)
        b,a=sim.lp(2.5);lps=b*(1+z)/(1-a*z)
        return abs(lp8*(8+(Rl-8)*lps))
    for name,(K,W,Rl) in configs.items():
        eig=[np.linalg.eigvals(transition(p,K,W,Rl)) for p in models]
        poles=[np.log(z.astype(complex))/sim.DT for z in eig]
        sigmas=[-max(z.real) for z in poles]
        oscillatory=[max((v for v in z if .5<v.imag<20),key=lambda v:v.real,default=complex(np.nan,np.nan)) for z in poles]
        out['candidates'][name]=dict(stable_count=int(sum(s>0 for s in sigmas)),slowest_decay_per_s=sim.span(sigmas),
            oscillatory_sigma_per_s=sim.span([-v.real for v in oscillatory]),oscillatory_hz=sim.span([v.imag/(2*np.pi) for v in oscillatory]),
            rate_feedback_frequency_hz=freq.tolist(),rate_feedback_magnitude_ratio=(feedback(Rl)/feedback(15)).tolist())
    (sim.OUT/'local_checks.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(out,indent=2))

if __name__=='__main__':main()
