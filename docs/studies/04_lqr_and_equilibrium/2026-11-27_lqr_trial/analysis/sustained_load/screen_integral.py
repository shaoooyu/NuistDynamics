"""Fair integral-only comparator: same reference limit/slew search envelope."""
import json,itertools
import numpy as np
import study as s

def main():
    grid=[dict(ki=2.2e-6*mul,fc=fc,slew=slew) for mul,fc,slew in itertools.product([1,2,4,8],[.1,.2,.3],[.02,.04,.08])]
    sch=dict(s.schemes[2]);ns=len(s.SCENARIOS)
    for key in ['ki','fc','slew']:sch[key]=np.repeat([g[key] for g in grid],ns)
    met,_=s.simulate(np.repeat(s.nom[None,:],len(grid),axis=0),sch);rows=[]
    for i,g in enumerate(grid):
        rec=met['recovery_s'][i];wheel=met['wheel_peak'][i];held=met['loaded_wheel_rms_rpm'][i]
        score=float(np.mean(wheel/np.array([400,700,1200,700,700,850]))+.5*np.mean(held/100)+.5*np.mean(np.nan_to_num(rec,nan=80)/20))
        rows.append(dict(index=i,**g,score=score,all_recovered=bool(np.all(np.isfinite(rec)))))
    choice=min([r for r in rows if r['all_recovered']],key=lambda r:r['score'])
    sch=dict(s.schemes[2],name='integral_selected',**{k:choice[k] for k in ['ki','fc','slew']})
    met,_=s.simulate(s.models,sch);cm,tr=s.simulate(s.nom[None,:],sch,True)
    np.savez_compressed(s.OUT/'integral_selected_metrics.npz',**met);np.savez_compressed(s.OUT/'integral_selected_center_trace.npz',trace=tr,time=np.arange(len(tr))*.1)
    rs=np.array([max(abs(np.linalg.eigvals(s.linear_matrix(m,sch)))) for m in s.models]);res=[]
    for j,scene in enumerate(s.SCENARIOS):
        alive=~np.isfinite(met['trip_s'][:,j]);res.append(dict(scenario=scene,trip_models=int(sum(~alive)),recovered_models=int(np.sum(np.isfinite(met['recovery_s'][:,j]))),static_ref_feasible_models=int(sum(met['static_ref_feasible'][:,j])),metrics_surviving={k:s.clean(v[alive,j]) for k,v in met.items() if k not in ['trip_s','static_ref_feasible']},center={k:(float(v[0,j]) if np.isfinite(v[0,j]) else None) for k,v in cm.items()}))
    out=dict(grid=rows,selected=dict(scheme=sch,nominal_selection=choice,stable_models=int(sum(rs<1)),max_radius=float(max(rs)),results=res))
    (s.OUT/'integral_scan.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8');print(json.dumps(out['selected'],indent=2),flush=True)

if __name__=='__main__':main()
