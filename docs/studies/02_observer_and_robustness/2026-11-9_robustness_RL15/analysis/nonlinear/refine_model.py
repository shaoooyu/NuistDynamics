"""Train G/J only on previous small pushes, validate on new graded pushes.

No graded outcome selects parameters. Fixed torques, lags, inertia and sensor
assumptions retain traceability to the old independently identified ensemble.
"""
import json
import numpy as np
import analyze_nonlinear as sim
import matplotlib.pyplot as plt

def score(r,e,t,y):
    actual=sim.measured_at(r,t)
    rmse=np.sqrt(np.mean((y[:,:,:4]-actual[:,None,:])**2,axis=0))
    q0=e['q_initial_deg_s']
    # Fixed engineering weights: rate, angle converted at 2 /s, wheel at 250 rpm/(deg/s).
    # Scores dimensionless; not a log likelihood or probability.
    return (rmse[:,1]*sim.DEG/q0)**2+(2*rmse[:,0]*sim.DEG/q0)**2+(rmse[:,2]/(250*q0))**2

def main():
    records=sim.load_records();small,graded=records
    old=sim.read(sim.OUT/'frozen_validation.json');center=np.array(old['frozen_models'][0])
    gs=np.linspace(29.5,94,44);js=np.linspace(2,6,51)
    GG,JJ=np.meshgrid(gs,js);models=np.tile(center,(GG.size,1));models[:,0]=GG.ravel();models[:,1]=JJ.ravel()
    scores=[]
    for e in small['events']:
        t,y,_=sim.simulate(small,e,.3,models)
        scores.append(score(small,e,t,y));print('train',e['number'],flush=True)
    scores=np.array(scores);mean=scores.mean(axis=0);best=int(np.argmin(mean))
    # Near-minimum set is an engineering tolerance, NOT a confidence region.
    keep=np.flatnonzero(mean<=mean[best]*1.25)
    loo=[]
    for k,e in enumerate(small['events']):
        idx=int(np.argmin(np.delete(scores,k,axis=0).mean(axis=0)))
        loo.append(dict(event=e['number'],model=models[idx].tolist(),held_out_score=float(scores[k,idx])))
    # Widen uncertainty using all pre-existing lag/wheel parameter combinations,
    # while using the new best G/J. Also retain ALL original models separately.
    best_variants=np.array(old['frozen_models']);best_variants[:,0]=models[best,0];best_variants[:,1]=models[best,1]
    revised=np.vstack([best_variants,models[keep]])
    validation=[]
    for r in records:
        for e in r['events']:
            for off in [.15,.3,.6]:
                t,y,_=sim.simulate(r,e,off,revised)
                validation.append(dict(dataset=r['label'],event=e['number'],offset_s=off,**sim.errors(r,e,t,y)))
            print('validate',r['label'],e['number'],flush=True)
    result=dict(training_dataset='previous small Rlow15 six pushes only',training_offset_s=.3,horizon_s=2,
        score_definition='mean[(q_RMSE/q0)^2+(2*angle_RMSE/q0)^2+(wheel_RMSE/(250*q0))^2]',
        best_model=models[best].tolist(),best_training_score=float(mean[best]),
        grid_G=[float(gs[0]),float(gs[-1]),len(gs)],grid_J=[float(js[0]),float(js[-1]),len(js)],
        best_on_grid_boundary=bool(models[best,0] in [gs[0],gs[-1]] or models[best,1] in [js[0],js[-1]]),
        near_best_touches_boundary=bool(np.any(np.isin(models[keep,0],[gs[0],gs[-1]])) or np.any(np.isin(models[keep,1],[js[0],js[-1]]))),
        near_best_definition='score <= 1.25 * minimum, engineering scenario selection, not CI',
        near_best_count=len(keep),near_best_G=sim.span(models[keep,0]),near_best_J=sim.span(models[keep,1]),
        leave_one_event_out=loo,validation=validation,revised_models=revised.tolist())
    (sim.OUT/'refined_validation.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    point_comparison={}
    for r in records:
        values=[]
        for e in r['events']:
            t,y,_=sim.simulate(r,e,.3,np.array([center,models[best]]))
            actual=sim.measured_at(r,t)
            values.append(np.sqrt(np.mean((y[:,:,1]-actual[:,None,1])**2,axis=0))*sim.DEG/e['q_initial_deg_s']*100)
        values=np.array(values)
        point_comparison[r['label']]=dict(old_q_percent=sim.span(values[:,0]),new_q_percent=sim.span(values[:,1]))
    (sim.OUT/'point_model_comparison.json').write_text(json.dumps(point_comparison,indent=2),encoding='utf8')
    np.savez_compressed(sim.OUT/'training_grid.npz',G=GG,J=JJ,mean_score=mean.reshape(GG.shape),per_event_scores=scores,models=models)
    fig,ax=plt.subplots(figsize=(8,6),layout='constrained')
    im=ax.pcolormesh(GG,JJ,np.sqrt(mean.reshape(GG.shape)),shading='auto');fig.colorbar(im,ax=ax,label='Root training score (dimensionless)')
    ax.contour(GG,JJ,mean.reshape(GG.shape),levels=[mean[best]*1.25],colors='white')
    ax.plot(center[0],center[1],'kx',ms=10,label='Old center');ax.plot(models[best,0],models[best,1],'r*',ms=12,label='Small-push training optimum')
    ax.set_xlabel('Effective G (nominal Nm/rad)');ax.set_ylabel('Effective J (command-equivalent)');ax.legend();fig.savefig(sim.OUT/'training_grid.png',dpi=150);plt.close(fig)
    print(json.dumps({k:v for k,v in result.items() if k not in ['revised_models','validation','leave_one_event_out']},indent=2))
    for label in ['small','graded']:
        rr=[v for v in validation if v['dataset']==label and v['offset_s']==.3]
        print(label,'q percent',sim.span([v['rate_rmse_over_initial'][1]*100 for v in rr]),'angle',sim.span([v['angle_rmse_deg'][1] for v in rr]),'wheel',sim.span([v['wheel_rmse_rpm'][1] for v in rr]))

if __name__=='__main__':main()
