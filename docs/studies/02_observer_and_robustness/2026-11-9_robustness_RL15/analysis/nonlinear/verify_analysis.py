"""Numerical and information-flow checks for the offline simulator."""
import json, hashlib
import numpy as np
import analyze_nonlinear as sim

def main():
    records=sim.load_records();saved=sim.read(sim.OUT/'frozen_validation.json')
    models=np.array(saved['frozen_models'])
    for rel,digest in saved['hashes'].items():
        assert hashlib.sha256((sim.ROOT/rel).read_bytes()).hexdigest()==digest,rel
    raw_count=0
    for r in records:
        metadata=sim.read(r['source']/('results.json' if r['label']=='small' else 'audit.json'))
        if r['label']=='small':metadata=metadata['records'][1]
        for ext,digest in metadata['hashes'].items():
            path=(r['source'].parent/metadata['file']).with_suffix(ext)
            assert hashlib.sha256(path.read_bytes()).hexdigest()==digest,str(path)
            raw_count+=1
    initial=[];starts_gated=[]
    for r in records:
        sim.replay_audit(r)
        for e in r['events']:
            for off in [.15,.3,.6]:
                s=sim.initialize(r,e,off,models[:1]);idx=s['index'];c=r['c']
                gated=(abs(s['qf'][0])*sim.DEG>c['slow.rate_gate_deg_s'] or abs(s['estimate'][0]-r['d']['dynamic_roll_ref_rad'][idx])*sim.DEG>c['slow.angle_gate_deg'])
                starts_gated.append(bool(gated))
                u,ur,rr=sim.controller(c,s,{})
                initial.append(float(abs(u[0]-r['d']['base_nm'][idx])))
    assert max(initial)<1e-6
    # A future-data mutation must leave every predicted sample identical.
    r=records[1];e=r['events'][5];t,y,_=sim.simulate(r,e,.15,models[:2])
    n=np.searchsorted(r['d']['t'],t[0])
    changed=dict(r);changed['d']={k:v.copy() for k,v in r['d'].items()}
    for key in ['roll_rad','observer_estimate_rad','rate_rad_s','rate_filtered_rad_s','rate_slow_rad_s','wheel_rpm','torque_cmd_nm','slow','omega']:
        changed['d'][key][n+1:]=12345.678
    t2,y2,_=sim.simulate(changed,e,.15,models[:2])
    assert np.array_equal(y,y2) and np.array_equal(t,t2)
    assert np.max(abs(y[:,:,3]))<=r['c']['limit.torque_nm']
    assert saved['numerical_half_step_max_difference']['q_deg_s']<1e-5
    # Inputs used for all three initial offsets are under a motion freeze,
    # so resetting quiet counter and slow filter state is causally justified.
    assert all(starts_gated)
    result=dict(source_hashes_verified=len(saved['hashes']),raw_capture_files_verified=raw_count,initial_output_max_error_nm=max(initial),
        motion_gated_initializations=sum(starts_gated),initialization_count=len(starts_gated),
        future_measurement_mutation_leaves_prediction_identical=True,
        actuator_limit_passed=True,plant_half_step_check=saved['numerical_half_step_max_difference'])
    (sim.OUT/'verification.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
