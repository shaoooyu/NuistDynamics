"""Read-only independent spot checks of hold60 raw CSV and response algebra.

Writes only this review directory. Does not import or rerun previous analyzers.
"""
from pathlib import Path
import hashlib,json,math
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[3]
DATA=ROOT/'experiments/2026-11-29_equilibrium_v2_hold60'

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def recovery(t,good,start,stop):
    # Replicate the report's RECEIVED-sample rule, not a proof about lost ticks.
    begin=None
    for k in np.flatnonzero((t>=start)&(t<stop)):
        if not good[k] or (k>0 and t[k]-t[k-1]>.1):begin=None;continue
        if begin is None:begin=t[k]
        if t[k]-begin>=5:
            ii=np.flatnonzero((t>=begin)&(t<=t[k]))
            return dict(start_after_release_s=float(begin-start),observed_span_s=float(t[k]-begin),
                        missing_ticks_in_confirmation=int(round((t[k]-begin)/.002)+1-len(ii)),
                        largest_gap_ms=float(max(np.diff(t[ii]))*1000))
    return None

def main():
    audit=json.loads((DATA/'analysis/audit.json').read_text(encoding='utf8'))
    hashes={ext:digest(DATA/(audit['source']+ext)) for ext in audit['sha256']}
    assert hashes==audit['sha256']
    path=DATA/(audit['source']+'.csv');coeff=None
    with path.open(encoding='utf-8-sig') as f:
        for line_no,line in enumerate(f):
            if line.startswith('# lqr '):
                coeff={k:float(v) for s in line.split() if '=' in s for k,v in [s.split('=',1)] if k in ['memory','angle','rate','wheel']}
            if line.startswith('tick,'):header=line.strip().split(',');skip=line_no+1;break
    fields=['tick','mode','faults','wheel_rpm','rate_filtered_rad_s','observer_estimate_rad',
            'lqr_reference_rad','torque_cmd_nm','lqr_flags','lqr_raw_nm','lqr_previous_nm','lqr_wheel_rad_s']
    a=np.loadtxt(path,delimiter=',',comments='#',skiprows=skip,usecols=[header.index(k) for k in fields],ndmin=2)
    d=dict(zip(fields,a.T));t=(d['tick']-d['tick'][0])*.002;deg=180/np.pi
    cache=np.load(DATA/'analysis/main.npz')
    assert all(np.array_equal(d[k],cache[k]) for k in fields)
    good=(abs(d['wheel_rpm'])<=100)&(abs(d['rate_filtered_rad_s'])*deg<=.3)&(abs(d['observer_estimate_rad']-d['lqr_reference_rad'])*deg<=.05)
    old=json.loads((DATA/'analysis/metrics.json').read_text(encoding='utf8'));events=[]
    for j,(start,end) in enumerate([(59.48,122.52),(161.14,228.92)]):
        m=(t>=end-20.5)&(t<end-.5);v=d['wheel_rpm'][m];w=(t>=start)&(t<end+15)
        clip=w&((d['lqr_flags'].astype(int)&8)>0)
        row=dict(side=j+1,terminal_p95_rpm=float(np.quantile(abs(v),.95)),terminal_slope_rpm_s=float(np.polyfit(t[m]-(end-20.5),v,1)[0]),
                 event_peak_rpm=float(max(abs(d['wheel_rpm'][w]))),observed_clipped_samples=int(sum(clip)),
                 recovery=recovery(t,good,end,160.14 if j==0 else t[-1]-1))
        prior=old['events'][j]
        assert abs(row['terminal_p95_rpm']-prior['terminal20']['abs_rpm_p95'])<1e-9
        assert abs(row['terminal_slope_rpm_s']-prior['terminal20']['slope_rpm_s'])<1e-9
        assert abs(row['event_peak_rpm']-prior['event_peak_abs_rpm'])<1e-9
        assert abs(row['recovery']['start_after_release_s']-prior['recovery_5s_absolute'])<1e-9
        events.append(row)
    valid=(d['mode']==2)&(d['faults']==0)&((d['lqr_flags'].astype(int)&1)>0)
    raw=coeff['memory']*d['lqr_previous_nm']+coeff['angle']*(d['observer_estimate_rad']-d['lqr_reference_rad'])+coeff['rate']*d['rate_filtered_rad_s']+coeff['wheel']*d['lqr_wheel_rad_s']
    residual=float(max(abs(raw[valid]-d['lqr_raw_nm'][valid])));assert residual<2e-6
    a0=.9624025050933873;s=1.5;a1=1-s*(1-a0)
    gains={str(hz):float(20*np.log10(abs(s*(1-a0*np.exp(-2j*np.pi*hz*.002))/(1-a1*np.exp(-2j*np.pi*hz*.002))))) for hz in [.5,3,20]}
    design=ROOT/'experiments/2026-11-29_transient_design/analysis'
    parity=json.loads((design/'response_checks.json').read_text())
    result=dict(raw_sha256=hashes,raw_csv_equals_cached_selected_fields=True,events=events,raw_lqr_max_error_nm=residual,
                missing_fraction=float((d['tick'][-1]-d['tick'][0]+1-len(t))/(d['tick'][-1]-d['tick'][0]+1)),
                response=dict(scale=s,dc_ratio=float(s*(1-a0)/(1-a1)),tau_ms_old=float(-2/math.log(a0)),tau_ms_new=float(-2/math.log(a1)),gain_db=gains),
                current_balance_source_matches_saved_production_validation=digest(ROOT/'User/app_balance.c')==parity['source_sha256'],
                caveat='Recovery follows received samples and permits <=100ms gaps as the original method. Missing intervals are unobserved; no continuous-time recovery proof or peak upper bound.')
    assert abs(result['response']['dc_ratio']-1)<1e-12
    (OUT/'snapshot_checks.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
