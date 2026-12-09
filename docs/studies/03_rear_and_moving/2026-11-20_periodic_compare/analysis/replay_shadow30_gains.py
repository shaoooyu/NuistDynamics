"""Measured-input C replay, NOT a simulated closed-loop bicycle response.

Rear input reconstructed by hold/linear alternatives (20 Hz telemetry vs
faster live feedback); lost main samples interpolated. Report baseline mismatch.
"""
import ctypes as ct
import subprocess, json, hashlib
import numpy as np
import analyze_shadow30_compare as cmp
import analyze_good_30_40 as common

def main():
    here=cmp.HERE;root=common.ROOT
    dll=here/'shadow30_gain_replay.dll'
    subprocess.run(['gcc','-shared','-std=c11','-O2','-Wall','-Wextra','-Werror','-IUser',
                    str(here/'periodic_gain_replay.c'),'User/app_periodic.c','-lm','-o',str(dll)],cwd=root,check=True)
    lib=ct.CDLL(str(dll));lib.replay_reset.restype=None
    lib.replay_step.argtypes=[ct.c_float]*7+[ct.c_uint,ct.POINTER(ct.c_float)]
    lib.replay_step.restype=None
    x=common.load(common.DATA/(cmp.STEM+'.csv'))
    d,m,p=[x[k] for k in ('main','motion','periodic')]
    t=np.arange(0,float(d.t.iloc[-1])+.001,.002)
    di=np.maximum(0,np.searchsorted(d.t,t,side='right')-1)
    mi=np.maximum(0,np.searchsorted(m.t,t,side='right')-1)
    values=[np.interp(t,d.t,d[k]) for k in ('observer_estimate_rad','rate_rad_s','rate_filtered_rad_s','base_nm','dynamic_roll_ref_rad','wheel_rpm')]
    angle,raw,filt,base,ref,wheel=values
    flags=m['flags'].to_numpy(int)[mi];dynamic=d.dynamic_flags.to_numpy(int)[di]
    eligible=((flags&79)==79)&(t-m.t.to_numpy()[mi]<.1)&(d['mode'].to_numpy()[di]==2)&(d.faults.to_numpy()[di]==0)&(abs(angle-ref)<=.01308996939)&(abs(wheel)<1200)&((dynamic&30)==0)
    target=m.rear_target_rpm.to_numpy()[mi]
    moving=(t>=130.128)&(t<171.98)  # rear enable+17: ready in recorded run
    snap=p[(p.t>=130.128)&(p.t<171.98)]
    si=np.rint(snap.t.to_numpy()/.002).astype(int)
    results={}
    for reconstruction in ('hold','linear'):
        rpm=m.rear_actual_rpm.to_numpy()[mi] if reconstruction=='hold' else np.interp(t,m.t,m.rear_actual_rpm)
        stats={}
        for gain in (3,4.5,6):
            lib.replay_reset();out=(ct.c_float*4)();a=np.zeros((len(t),4))
            for i in range(len(t)):
                lib.replay_step(gain,float(rpm[i]),float(target[i]),float(angle[i]),float(raw[i]),float(filt[i]),float(base[i]),int(eligible[i]),out)
                a[i]=out
            u=a[:,0];q=filt[moving]
            assert np.isfinite(a).all() and np.all(a[:,3]==0)
            assert np.max(abs(u))<=.030001
            assert np.all(u*raw>=-1e-9) and np.all(u*filt>=-1e-9)
            stats[str(gain)]=dict(rms_mnm=float(np.sqrt(np.mean(u[moving]**2))*1000),
                peak_mnm=float(abs(u[moving]).max()*1000),
                equivalent_damping=float(np.dot(u[moving],q)/np.dot(q,q)),
                abs_cap_pct=float(np.mean(abs(u[moving])>=.03-1e-6)*100),
                ready_pct=float(np.mean((a[moving,1].astype(int)&8)!=0)*100))
            if gain==3:
                diff=a[si,0]-snap.candidate_nm.to_numpy()
                stats[str(gain)]['telemetry_candidate_rmse_mnm']=float(np.sqrt(np.mean(diff**2))*1000)
                stats[str(gain)]['telemetry_candidate_rms_mnm']=float(np.sqrt(np.mean(snap.candidate_nm**2))*1000)
        results[reconstruction]=stats
    result=dict(source=cmp.STEM,window=[130.128,171.98],
        interpretation='Recorded-input actuator candidates only; cannot predict change in roll/rate, stability or closed-loop benefit.',
        c_sha256=hashlib.sha256((root/'User/app_periodic.c').read_bytes()).hexdigest(),results=results)
    (here/'shadow30_gain_replay_results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
