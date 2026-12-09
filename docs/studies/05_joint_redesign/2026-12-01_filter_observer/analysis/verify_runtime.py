"""Production coefficient parity and explicit observer sensitivity scenarios."""
import ctypes,hashlib,json,tempfile
from pathlib import Path
import numpy as np
import screen
j=screen.j
OUT=screen.OUT
ROOT=screen.ROOT
PTR=j.PTR

def harness():
    h=screen.harness().replace('extern float research_filter_hz(void);','#include "app_observer.h"')
    h=h.replace('c.filter.cutoff_hz=research_filter_hz();',
                'c.filter.cutoff_hz=(float)cfg[9];c.lqr_feedback_profile=(float)cfg[8];')
    h=h.replace('double u_fifo[16] = {0};',
        'double u_fifo[16] = {0};float angle_fifo[32]={0},raw=0;unsigned seq=0;')
    h=h.replace('double u = app_balance_update(&in, 2U);',r'''
        if(cfg[10]>0) {
            unsigned interval=(unsigned)cfg[10],delay=(unsigned)cfg[11];
            float truth=in.roll_rad;
            if(k%interval==0) {
                float next_raw=delay?angle_fifo[delay-1]:truth;
                if(cfg[13]<=0 || fabsf(next_raw-raw)>=cfg[13]) raw=next_raw;
                ++seq; /* New packet may contain the same held Euler angle. */
            }
            for(unsigned z=31;z>0;--z)angle_fifo[z]=angle_fifo[z-1];
            angle_fifo[0]=truth;
            in.roll_rate_rad_s+=(float)cfg[12];
            in.roll_rad=app_observer_update(&c.observer,raw,in.roll_rate_rad_s,seq,false,clipped,2);
        }
        double u = app_balance_update(&in, 2U);''')
    return h

def main():
    full=json.loads((OUT/'full.json').read_text())
    lookup={(r['candidate'],r['scene'],r['model']):r for r in full['rows']}
    mm,families=j.models();nold=len(j.s.r.v2.MODELS)
    ids=j.s.representative_ids(mm[:nold],17)+[nold+i for i in j.s.representative_ids(mm[nold:],12)]
    plants=[j.s.r.v2.plant(m) for m in mm]
    changed=mm.copy();changed[:,0]+=12;changed[:,1]+=.635
    loaded=[j.s.r.v2.plant(m) for m in changed]
    modes={'ideal':[0,0,0,0],'fresh2ms':[1,0,0,0],'update10_delay10':[5,5,0,0],
           'update20_delay20':[10,10,0,0],'bias_plus':[5,5,np.deg2rad(.005),0],
           'bias_minus':[5,5,-np.deg2rad(.005),0],
           'held005_bias_plus':[1,5,np.deg2rad(.005),np.deg2rad(.005)],
           'held020_bias_minus':[1,10,-np.deg2rad(.005),np.deg2rad(.02)]}
    rows=[];parity=[]
    hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/app_observer.c','User/config.h']}
    with tempfile.TemporaryDirectory(prefix='filter_runtime_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness(),encoding='utf8')
        lib,fn=j.s.r.build_variant(tmp,'runtime')
        for name,profile,response,fc,wheel,ref in [('P2_current',0,1,8,1.5,.4),('J1_LP8',1,1,8,1.75,.5),('J1_f6_s1.2',1,1.2,6,1.75,.5)]:
            maxerr={k:0. for k in ['peak_rpm','peak_deg','clip_s','trip_s','release_peak_rpm']};mismatches=[]
            for mode,sensor in modes.items():
                cfg=np.array([2,ref,4.4e-6,1,1.5,.04,wheel,response,profile,fc,*sensor],float)
                for scene,sc in j.SCENES.items():
                    sc=np.asarray(sc,float)
                    for mi in range(len(mm)) if mode=='ideal' else ids:
                        out=np.zeros(16)
                        fn(*[v.ctypes.data_as(PTR) for v in (*plants[mi],*loaded[mi],cfg,sc,out)],None)
                        if mode=='ideal':
                            old=lookup[name,scene,mi]
                            if (out[8]>=0)!=(old['trip_s']>=0):mismatches.append([scene,mi])
                            for i,key in [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(8,'trip_s'),(13,'release_peak_rpm')]:maxerr[key]=max(maxerr[key],abs(float(out[i])-old[key]))
                        if mi in ids:rows.append(dict(candidate=name,sensor=mode,scene=scene,model=mi,peak_rpm=float(out[0]),peak_deg=float(out[1]),trip_s=float(out[8]),recovery_s=float(out[5]) if np.isfinite(out[5]) else None))
            parity.append(dict(candidate=name,cases=3070,max_absolute_difference=maxerr,trip_mismatches=mismatches))
            print(parity[-1],flush=True)
        j.s.r._ctypes.FreeLibrary(lib._handle)
    result=dict(parity=parity,sensitivity_rows=rows,model_ids=ids,sensors=modes,hashes=hashes,
        caveats=['Sensor cases are hypotheses, not identified CH040 latency; 29 representative models, not all307.',
                 'Gyro is current with zero noise except stated constant bias. Euler has periodic updates/delay; held cases apply an assumed amplitude deadband, not an identified CH040 mechanism.',
                 'C observer runs in loop with unchanged production gates and correction limits; bias learning remains default off.'])
    assert hashes=={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in hashes}
    (OUT/'runtime_verification.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    for p in parity:
        assert not p['trip_mismatches'],p
        if p['candidate']!='J1_f6_s1.2':assert all(x==0 for x in p['max_absolute_difference'].values())
        else:
            e=p['max_absolute_difference']
            assert e['peak_rpm']<.5 and e['peak_deg']<.01 and e['clip_s']<.00401 and e['trip_s']==0,p
    for mode in modes:
        print(mode,{name:sum(r['trip_s']>=0 for r in rows if r['sensor']==mode and r['candidate']==name) for name in full['summary'] if name in ('P2_current','J1_LP8','J1_f6_s1.2')},flush=True)
if __name__=='__main__':main()
