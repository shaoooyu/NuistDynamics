"""Persist deterministic sensitivity checks and verify the explicit exclusion."""
import json,hashlib
import numpy as np
import analyze_candidates as a
import matplotlib.pyplot as plt

def main():
    result=a.read(a.OUT/'results.json');audit=a.read(a.OUT/'audit.json');validation=a.read(a.OUT/'validation.json')
    m1,m2=result['records'][2:]
    assert [e['number'] for e in m1['events']]==[1,2,3,4,6]
    assert [e['number'] for e in m2['events']]==[1,2,3,4,5,6]
    for key in ['rollouts','controller_discrimination','conditional_R18_to_R16']:
        assert not any(v['group']=='M1' and v['event']==5 for v in validation[key])
    assert {k for k,v in m1['config'].items() if m2['config'][k]!=v}=={'dynamic.rate_low'}
    counts=0
    for row in audit['records']:
        for ext,digest in row['hashes'].items():
            assert hashlib.sha256((a.OUT.parent/row['file']).with_suffix(ext).read_bytes()).hexdigest()==digest
            counts+=1
    out=dict(raw_files_hash_verified=counts,effective_event_counts={'M1':5,'M2':6},
             excluded_event_absent_from_all_performance_and_model_results=True,
             only_between_candidate_config_difference='dynamic.rate_low',reference_sensitivity={},leave_one_out={},direction_equal_weight={},after_assistance_sensitivity={})
    for ref in ['pre','post','bridge']:
        out['reference_sensitivity'][ref]={k:100*(m2['summary']['references'][ref][k][1]/m1['summary']['references'][ref][k][1]-1) for k in ['ratio','iae3_per_q','iae8_per_q','recovery_s']}
    for key in ['reverse_ratio','iae3_per_q','wheel_per_initial_q','recovery_s']:
        vals=[100*(np.median([e[key] for j,e in enumerate(m2['events']) if j!=jj])/np.median([e[key] for i,e in enumerate(m1['events']) if i!=ii])-1) for ii in range(5) for jj in range(6)]
        out['leave_one_out'][key]=a.span(vals)
        out['after_assistance_sensitivity'][key]=100*(np.median([e[key] for e in m2['events']])/np.median([e[key] for e in m1['events'] if e['number']!=6])-1)
    for key in ['reverse_ratio','iae3_per_q','first_per_q_s','wheel_per_initial_q']:
        out['direction_equal_weight'][key]=100*(np.mean([m2['by_direction'][str(s)][key][1] for s in [-1,1]])/np.mean([m1['by_direction'][str(s)][key][1] for s in [-1,1]])-1)
    out['matched_event4_reference_sensitivity']={ref:{key:100*(m2['events'][3]['references'][ref][key]/m1['events'][3]['references'][ref][key]-1) for key in ['ratio','iae3_per_q','first_per_q','recovery_s']} for ref in ['pre','post','bridge']}
    out['old_center_actual_controller_lower_error_count']=sum(v['old_center_wrong_to_correct']>1 for v in validation['controller_discrimination'])
    out['old_center_actual_controller_comparisons']=len(validation['controller_discrimination'])
    out['model_forecast_R18_R16_reverse_change_pct']=a.span([100*(x-1) for v in validation['conditional_R18_to_R16'] for x in [v['ratios']['reverse_deg'][0],v['ratios']['reverse_deg'][2]]])
    # User confirmed event 6 normal; leave it in all main analyses. The optional
    # after-assistance sensitivity above is not a new exclusion.
    fig,axes=plt.subplots(3,1,figsize=(10,10),layout='constrained')
    for r,row in zip(a.load_all()[2:],[m1,m2]):
        e=next(e for e in row['events'] if e['number']==4);d=r['d'];t=d['t'];tt=t-e['anchor_s'];q0=e['q_initial_deg_s'];sg=e['direction']
        mask=d['valid']&(tt>=-.25)&(tt<6)
        ys=[sg*(d['observer_estimate_rad']*a.DEG-e['pre_roll_deg'])/q0,
            sg*d['rate_filtered_rad_s']*a.DEG/q0,
            sg*(d['wheel_rpm']-e['pre_rpm'])/q0]
        for ax,y in zip(axes,ys):ax.plot(tt[mask][::2],y[mask][::2],label=r['label'],lw=1)
    for ax,lab in zip(axes,['Angle change / initial rate (s)','Rate / initial rate','Wheel change / initial rate (rpm per deg/s)']):ax.set_ylabel(lab);ax.grid(alpha=.2);ax.legend()
    axes[-1].set_xlabel('Seconds after initial LP8 rate peak')
    axes[0].set_title('Event 4: M1 3.093 deg/s, -0.8 rpm; M2 2.988 deg/s, +23.6 rpm')
    fig.savefig(a.OUT/'matched_event4.png',dpi=150);plt.close(fig)
    out['input_hashes']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [a.OUT/'audit.json',a.OUT/'results.json',a.OUT/'validation.json',a.OUT/'audited_arrays.npz']}
    (a.OUT/'sensitivity_and_verification.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(out,indent=2))

if __name__=='__main__':main()
