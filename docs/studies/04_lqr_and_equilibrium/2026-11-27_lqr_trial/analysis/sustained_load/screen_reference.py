"""Nominal reference-estimator tuning, followed by model-family validation."""
import json,itertools
import numpy as np
import study as s
def main():
 grid=[dict(ki=ki,est_fc=fc,slew=slew) for ki,fc,slew in itertools.product([0,2.2e-7,5.5e-7,1.1e-6,2.2e-6],[.1,.2,.4],[.02,.04,.08])]
 scheme=dict(s.schemes[3]);ns=len(s.SCENARIOS)
 for key in ['ki','est_fc','slew']:scheme[key]=np.repeat([g[key] for g in grid],ns)
 met,_=s.simulate(np.repeat(s.nom[None,:],len(grid),axis=0),scheme)
 rows=[]
 for i,g in enumerate(grid):
  rec=met['recovery_s'][i];wheel=met['wheel_peak'][i];loaded=met['loaded_wheel_rms_rpm'][i]
  score=float(np.mean(wheel/np.array([400,700,1200,700,700,850]))+.5*np.mean(loaded/100)+.5*np.mean(np.nan_to_num(rec,nan=80)/20))
  rows.append(dict(index=i,**g,score=score,all_recovered=bool(np.all(np.isfinite(rec))),wheel_peak_rpm=wheel.tolist(),loaded_wheel_rms_rpm=loaded.tolist(),recovery_s=[float(v) if np.isfinite(v) else None for v in rec]))
 # Keep a low-bandwidth and a faster comparison, chosen by same objective.
 choices=[min([r for r in rows if r['ki']>0 and r['est_fc']==fc and r['all_recovered']],key=lambda r:r['score']) for fc in [.1,.2,.4]]
 results=[]
 for row in choices:
  sch=dict(s.schemes[3],name=f"eq_fc{row['est_fc']:g}",**{k:row[k] for k in ['ki','est_fc','slew']});met,tr=s.simulate(s.models,sch);cm,trace=s.simulate(s.nom[None,:],sch,True)
  np.savez_compressed(s.OUT/(sch['name']+'_metrics.npz'),**met);np.savez_compressed(s.OUT/(sch['name']+'_center_trace.npz'),trace=trace,time=np.arange(len(trace))*.1)
  rs=np.array([max(abs(np.linalg.eigvals(s.linear_matrix(m,sch)))) for m in s.models]);res=[]
  for j,scene in enumerate(s.SCENARIOS):
   alive=~np.isfinite(met['trip_s'][:,j]);res.append(dict(scenario=scene,trip_models=int(sum(~alive)),recovered_models=int(np.sum(np.isfinite(met['recovery_s'][:,j]))),static_ref_feasible_models=int(sum(met['static_ref_feasible'][:,j])),metrics_surviving={k:s.clean(v[alive,j]) for k,v in met.items() if k not in ['trip_s','static_ref_feasible']},center={k:(float(v[0,j]) if np.isfinite(v[0,j]) else None) for k,v in cm.items()}))
  results.append(dict(scheme=sch,nominal_selection=row,stable_models=int(sum(rs<1)),max_radius=float(max(rs)),results=res));print('VALIDATED',sch,[(r['scenario']['name'],r['recovered_models'],r['metrics_surviving']['wheel_peak']['median'],r['center']['recovery_s']) for r in res],flush=True)
 out=dict(grid=rows,selected=results,selection='Nominal-model score = mean(peak rpm/scenario scale) + 0.5*mean(last5s held rpm RMS/100) + 0.5*mean(postrelease recovery/20). Require nominal recovery in all six scenarios; one winner per observer bandwidth. Weights/scales are engineering choices, not global optimality. Then all 255 models checked; no measured load training.')
 (s.OUT/'reference_scan.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
if __name__=='__main__':main()
