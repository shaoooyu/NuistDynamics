"""Short held-out push validation of alternative delay/damping explanations.
Frozen measured initial state only; no measured future signal drives prediction.
"""
import analyze_bridge as b
import analyze_ident_bridge as a
import numpy as np
from scipy.linalg import expm

def simulate(r,e,offset,models,damping,horizon=2.):
    state=b.sim.initialize(r,e,offset,models);x0=state['x'];eq=state['thetaeq'];M=len(models)
    x=x0[:,:5].copy();x[:,0]-=eq
    AA=[];BB=[]
    for m,D in zip(models,damping):
        G,J,Jw,tq,tw=m[:5];A=np.zeros((5,5));B=np.zeros((5,1))
        A[0,1]=1;A[1,0]=G/J;A[1,1]=-D/J;A[1,3]=-1/J;A[2,4]=1/Jw;A[3,3]=-1/tq;A[4,4]=-1/tw;B[3]=1/tq;B[4]=1/tw
        aug=np.zeros((6,6));aug[:5,:5]=A;aug[:5,5:]=B;E=expm(aug*.002);AA.append(E[:5,:5]);BB.append(E[:5,5])
    AA=np.array(AA);BB=np.array(BB);bp,ap=b.sim.lp(8);bs,ass=b.sim.lp(2.5);rows=[]
    for i in range(round(horizon/.002)+1):
        u,ur,rr=b.sim.controller(r['c'],state,{})
        rows.append(np.column_stack([state['estimate'],state['qf'],(x[:,2]-x[:,1])*30/np.pi,u]))
        oldq=x[:,1].copy();oldrel=x[:,2]-oldq;oldf=state['qf'].copy()
        x=np.einsum('mij,mj->mi',AA,x)+BB*u[:,None]
        state['estimate']+=x[:,1]*.002;state['qf']=bp*(x[:,1]+oldq)+ap*oldf
        state['qs']=bs*(state['qf']+oldf)+ass*state['qs'];state['omega_used']=oldrel+x[:,1]
    return state['start']+np.arange(len(rows))*.002,np.array(rows)

def main():
    fitted=a.read(a.OUT/'identified_models.json');old=b.read(b.sim.OUT/'frozen_validation.json')['frozen_models'][0]
    models=[old,fitted['center']];Ds=[0.,0.];names=['old_center','new_center_no_damping']
    for v in fitted['damping_delay_sensitivity']:
        m=fitted['center'].copy();m[0]=v['G'];m[1]=v['J'];m[3]=v['tq'];models.append(m);Ds.append(v['D']);names.append('new_damping_tau_'+str(v['tq']))
    d=dict(np.load(a.OUT/'bridge_arrays.npz'));r=dict(d=d,c=a.read(a.OUT/'bridge_results.json')['config']);events=a.read(a.OUT/'bridge_results.json')['events'];rows=[]
    for e in events:
        for off in [.15,.3,.6]:
            t,y=simulate(r,e,off,np.array(models),np.array(Ds));mask=d['valid']&(d['t']>=t[0])&(d['t']<=t[-1]);actual=np.column_stack([d[k][mask] for k in ['observer_estimate_rad','rate_filtered_rad_s','wheel_rpm','torque_cmd_nm']])
            for j,name in enumerate(names):
                pred=np.column_stack([np.interp(d['t'][mask],t,y[:,j,k]) for k in range(4)]);er=np.sqrt(np.mean((pred-actual)**2,axis=0))
                rows.append(dict(event=e['number'],offset=off,name=name,rate_nrmse=float(er[1]*b.DEG/e['q_initial_deg_s']),angle_rmse_deg=float(er[0]*b.DEG),wheel_rmse_rpm=float(er[2])))
    summary={name:{str(off):a.span([r['rate_nrmse'] for r in rows if r['name']==name and r['offset']==off]) for off in [.15,.3,.6]} for name in names}
    a.write('model_family_validation.json',dict(names=names,models=models,damping=Ds,rows=rows,summary=summary,
        interpretation='All new families fitted only to p21/p22. Selection based on these six held-out pushes turns them into validation/tuning data for future choices, not an independent final test.'))
    for name in names:print(name,summary[name]['0.3'])

if __name__=='__main__':main()
