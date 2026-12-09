"""Independent scipy generalized DARE check of every fresh LQR candidate."""
import sys,json
import numpy as np
from pathlib import Path
import design as d
sys.path.insert(0,str(d.ROOT/'build/lqr_design_deps'))
import scipy
from scipy.linalg import solve_discrete_are,expm


def main():
    data=json.loads((d.OUT/'synthesis.json').read_text());worst=0;zoh=0;count=0
    for row in data['candidates']:
        if not row['kind'].startswith('DARE'):continue
        G,J,Jw=row['design_model'];angle,rate,wheel,force,change=row['weights']
        A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]])
        B=np.array([[0],[-1/J],[1/Jw]])
        aug=np.zeros((4,4));aug[:3,:3]=A;aug[:3,3:]=B
        e=expm(aug*.002);zoh=max(zoh,float(np.max(abs(e-d.j.s.r.v2.exponential(aug*.002)))))
        Aa=np.zeros((4,4));Aa[:3,:3]=e[:3,:3];Aa[:3,3:]=e[:3,3:];Aa[3,3]=1
        Ba=np.vstack((e[:3,3:],[[1]]))
        Q=np.diag([1/np.deg2rad(angle)**2,1/np.deg2rad(rate)**2,1/(wheel*np.pi/30)**2,1/force**2])
        R=np.array([[(1+change)/force**2]]);N=np.array([[0],[0],[0],[1/force**2]])
        P=solve_discrete_are(Aa,Ba,Q,R,s=N);F=np.linalg.solve(R+Ba.T@P@Ba,Ba.T@P@Aa+N.T).ravel()
        gain=np.r_[1-F[3],-F[:3]];err=float(np.max(abs(gain-np.array(row['gains']))/np.maximum(abs(gain),1e-10)))
        worst=max(worst,err);count+=1
    assert worst<1e-6 and zoh<1e-12,(worst,zoh)
    result=dict(cases=count,scipy_version=scipy.__version__,max_relative_gain_difference=worst,max_absolute_zoh_difference=zoh)
    (d.OUT/'synthesis_verification.json').write_text(json.dumps(result,indent=2),encoding='utf8');print(result)


if __name__=='__main__':main()
