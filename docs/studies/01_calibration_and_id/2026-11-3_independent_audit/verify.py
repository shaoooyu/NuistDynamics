"""Numerical/provenance checks of the independent scientific calculations."""
from audit import *


def main():
    audits=json.loads((OUT/'raw_audit.json').read_text())
    checked=0
    for a in audits:
        p=ROOT/a['source']
        for path,key in [(p,'csv_sha256'),(p.with_suffix('.bin'),'bin_sha256')]:
            assert hashlib.sha256(path.read_bytes()).hexdigest()==a[key],path
            checked+=1
    rng=np.random.default_rng(73031)
    t=np.arange(10000)*.002
    t=np.delete(t,rng.choice(len(t),29,replace=False))
    y=np.column_stack([np.sin(2*np.pi*.55*t),
        .4*np.cos(2*np.pi*.55*t)+.7*np.sin(2*np.pi*.55*t)+.13*t+2,
        rng.normal(size=len(t))])
    ang=2*np.pi*t[:,None]*FREQ[None,:]
    X=np.column_stack([np.ones(len(t)),(t-t.mean())/20,np.cos(ang),np.sin(ang)])
    b,_,rank,_=linalg.lstsq(X,y,lapack_driver='gelsy')
    qr=b[2:102]-1j*b[102:202]
    normal=harmonic(t,y)
    qr_error=float(np.max(abs(qr-normal)))
    assert rank==202 and qr_error<1e-9
    shifted=harmonic(t+17.25,y)
    phase_error=float(abs(shifted[10,1]/shifted[10,0]-normal[10,1]/normal[10,0]))
    assert phase_error<1e-9
    m=json.loads((OUT/'model_checks.json').read_text())
    g,j,tq=m['channel_models']['body_lag']['parameters']
    s=2j*np.pi*np.linspace(.1,10,100)
    origin=s/((g-j*s*s)*(1+tq*s))
    errs=[]
    for scale in np.logspace(-3,3,7):
        changed=scale*s/((scale*g-scale*j*s*s)*(1+tq*s))
        errs.append(np.max(abs(changed/origin-1)))
    assert max(errs)<1e-12
    phases=json.loads((OUT/'phase_statistics.json').read_text())['grouped']
    limit_errors=[]
    for d in phases.values():
        limit_errors.append(abs(d['denominator_block_test']['p']-
            d['arbitrarily_large_Pq_moment_tests'][-1]['test']['p']))
    assert max(limit_errors)<1e-6
    assert phases['0.7']['joint95_projection']['phase_unidentified']
    assert phases['0.7']['joint95_projection']['phase95_deg'] is None
    timing=json.loads((OUT/'timing_statistics.json').read_text())
    worst=max(x['previous_wheel_reference_error']['max'] for x in timing['records'])
    assert worst<1e-9
    md=(OUT/'report.md').read_text(encoding='utf-8')
    links=re.findall(r'\]\(([^)]+)\)',md)
    missing=[v for v in links if not v.startswith('http') and not (OUT/v).exists()]
    assert not missing,missing
    report=dict(raw_files_hash_verified=checked,audited_records=len(audits),
        total_samples=sum(v['samples'] for v in audits),
        full_harmonic_design_rank=int(rank),gram_vs_independent_pivoted_QR_max_error=qr_error,
        phase_origin_normalized_response_error=phase_error,
        physical_scale_invariance_max_relative_error=float(max(errs)),
        weak_instrument_large_ratio_limit_p_error=float(max(limit_errors)),
        corrected_feedback_reference_max_error=worst,report_links_verified=len(links),
        numerical_versions=dict(numpy=np.__version__,matplotlib=matplotlib.__version__))
    write('verification.json',report)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
