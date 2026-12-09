"""Local stability, fixed-trajectory noise sensitivity, production/scenario parity."""
from pathlib import Path
import ctypes,json,subprocess,math,hashlib
import numpy as np
import screen as s
from validate_plant import uniform

OUT=s.OUT;ROOT=s.ROOT

def matrix(model,response):
    a,b,_=s.v.plant(model)
    alpha=1-response*(1-.9624025050933873)
    kt=4.814332377644679*response;kr=1.1485699847787554*response;kw=.00014253052374603898*1.5*response
    ae=-np.expm1(-2*np.pi*.4*.002);aw=-np.expm1(-2*np.pi*.1*.002)
    def step(x):
        y=np.zeros(17);w=x[7]+x[1]
        u=alpha*x[6]+kt*(x[0]-x[8])+kr*x[5]+kw*w
        y[:8]=a@x[:8]+b*u;y[6]=u
        measurement=np.array([x[0],x[1],w]);y[9:12]=x[9:12]+ae*(measurement-x[9:12])
        delta=ae*(y[9:12]-x[12:15]);y[12:15]=x[12:15]+delta
        beta=y[12]-s.v.NOM[1]/s.v.NOM[0]*delta[1]/.002-s.v.NOM[2]/s.v.NOM[0]*delta[2]/.002
        y[16]=x[16]+aw*(w-x[16]);y[15]=x[15]+.002*(-4.4e-6*y[16]-.10*x[15]);y[8]=beta+y[15]
        return y
    return np.column_stack([step(x) for x in np.eye(17)])

def main():
    result=dict(local=[],frequency=[],noise=[])
    for response in [1,1.25,1.5,1.75,2]:
        rad=np.array([max(abs(np.linalg.eigvals(matrix(m,response)))) for m in s.v.MODELS])
        result['local'].append(dict(response=response,stable=int(sum(rad<1)),count=len(rad),max_radius=float(max(rad))))
        a0=.9624025050933873;a1=1-response*(1-a0)
        row=dict(response=response,time_constant_ms=float(-2/np.log(a1)),relative_gain_db={})
        for hz in [.5,1,3,5,10,20,80,250]:
            z=np.exp(-2j*np.pi*hz*.002);ratio=response*(1-a0*z)/(1-a1*z)
            row['relative_gain_db'][str(hz)]=float(20*np.log10(abs(ratio)))
        result['frequency'].append(row)
    # Same measured reference/state trajectory, separate clipped memories.
    # This is a noise-drive sensitivity check, NOT counterfactual closed loop.
    sources={
      'quiet_baseline':(ROOT/'experiments/2026-11-29_equilibrium_v2/analysis/first_hardware/on_baseline_arrays.npz',30,150),
      'hold60_preload':(ROOT/'experiments/2026-11-29_equilibrium_v2_hold60/analysis/main.npz',35,55)}
    for label,(path,lo,hi) in sources.items():
        d=uniform(path);i=np.flatnonzero((d['t']>=lo-1)&(d['t']<hi));mask=d['t'][i]>=lo
        x=4.814332377644679*(d['observer_estimate_rad'][i]-d['lqr_reference_rad'][i])+1.1485699847787554*d['rate_filtered_rad_s'][i]+.00014253052374603898*1.5*d['lqr_wheel_rad_s'][i]
        for response in [1,1.25,1.5,2]:
            u=float(d['lqr_previous_nm'][i[0]]);arr=[];a=1-response*(1-.9624025050933873)
            for force in x:u=float(np.clip(a*u+response*force,-1.6,1.6));arr.append(u)
            arr=np.array(arr)[mask];sp=np.fft.rfft(arr-arr.mean());freq=np.fft.rfftfreq(len(arr),.002)
            # Parseval RMS of the >=8 Hz components, same length for each scale.
            ps=abs(sp)**2/len(arr)**2;ps[1:-1]*=2
            result['noise'].append(dict(source=label,response=response,rms_nm=float(np.sqrt(np.mean(arr**2))),hf8_rms_nm=float(np.sqrt(sum(ps[freq>=8])))))
    # Production C, actual runtime parameter, all models/scenarios.
    harness=(OUT/'scenario.c').read_text()
    harness=harness.replace('c.lqr_wheel_scale=(float)cfg[6];','c.lqr_wheel_scale=(float)cfg[6];c.lqr_response_scale=(float)cfg[7];')
    hp=OUT/'production_scenario.c';hp.write_text(harness)
    dll=OUT/'production.dll'
    subprocess.run(['gcc','-O2','-std=c11','-Wall','-Wextra','-Werror','-shared','-IUser',str(hp),'User/app_balance.c','User/app_observer.c','User/pid.c','-lm','-o',str(dll)],cwd=ROOT,check=True)
    lib=ctypes.CDLL(str(dll));fn=lib.equilibrium_scenario;ptr=ctypes.POINTER(ctypes.c_double);fn.argtypes=[ptr]*7
    prior=json.loads((OUT/'full.json').read_text());index={(r['candidate'],r['scene'],r['model']):r for r in prior['rows']}
    rows=[];parity=[]
    for response,name in [(1,'baseline'),(1.5,'response1.5')]:
        differences=[];changed_trips=0
        for scene,sc in s.SCENES.items():
            for mi,m in enumerate(s.v.MODELS):
                args=[*s.v.plant(m),np.array([2,.4,4.4e-6,1,1.5,.04,1.5,response],float),np.array(sc,float),np.zeros(16)]
                fn(*[a.ctypes.data_as(ptr) for a in args],None)
                met={k:(float(v) if np.isfinite(v) else None) for k,v in zip(s.v.METRICS,args[-1])}
                rows.append(dict(response=response,scene=scene,model=mi,**met));old=index[name,scene,mi]
                differences.append(abs(met['peak_rpm']-old['peak_rpm']))
                changed_trips+=int((met['trip_s']>=0)!=(old['trip_s']>=0))
        parity.append(dict(response=response,max_peak_rpm_difference=max(differences),changed_trip_classifications=changed_trips))
        print('production parity',parity[-1],flush=True)
    result.update(production_parity=parity,production_rows=rows,source_sha256=hashlib.sha256((ROOT/'User/app_balance.c').read_bytes()).hexdigest())
    (OUT/'response_checks.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print(json.dumps({k:v for k,v in result.items() if k!='production_rows'},indent=2))

if __name__=='__main__':main()
