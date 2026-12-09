"""Handover stress test using stationary roll models, NOT a calibrated moving bicycle model."""
from pathlib import Path
import ctypes,json,tempfile
import numpy as np
from screen import r2,OUT,clean

def main():
    harness=r2.ROUND2_HARNESS_C.replace('    app_balance_configure(&c);',
        '    c.equilibrium_moving_mode=(float)cfg[8];\n    app_balance_configure(&c);')
    harness=harness.replace('.previous_final_clipped = clipped',
        '.previous_final_clipped = clipped, .moving_reference_selected=t>=4 && t<32, .moving_feedback_valid=!(t>=20 && t<20.5)')
    plants=[r2.v2.plant(m) for m in r2.v2.MODELS]
    scenes={'bias008':[0,0,.08,.5,25,.5,65,-1,0,0,0,0,0,0,0,0],
            'bias020':[0,0,.20,.5,25,.5,65,-1,0,0,0,0,0,0,0,0],
            'reverse_bias020':[-.2,300,-.20,.5,25,.5,65,-1,0,0,0,0,0,0,0,0]}
    rows=[];ptr=ctypes.POINTER(ctypes.c_double)
    with tempfile.TemporaryDirectory(prefix='moving_handover_') as tmp:
        tmp=Path(tmp);(tmp/'round2_harness.c').write_text(harness,encoding='utf8')
        lib,fn=r2.build_variant(tmp,'moving_production')
        for sn,sv in scenes.items():
            for mode in (0,1,2):
                cfg=np.array([2,.4,4.4e-6,1,1.5,.04,1.5,1,mode],float);sc=np.array(sv,float)
                for mi,p in enumerate(plants):
                    out=np.zeros(16)
                    fn(*[a.ctypes.data_as(ptr) for a in (*p,*p,cfg,sc,out)],None)
                    rows.append(dict(scene=sn,mode=mode,model=mi,peak_rpm=out[0],held_rpm=out[3],trip=out[8],peak_deg=out[1]))
                print(sn,mode,'fail',sum(r['trip']>=0 for r in rows if r['scene']==sn and r['mode']==mode),flush=True)
        r2._ctypes.FreeLibrary(lib._handle)
    summaries=[]
    for sn in scenes:
        modes=[[r for r in rows if r['scene']==sn and r['mode']==mode] for mode in (0,1,2)]
        assert all(all(x[k]==y[k] for k in ('peak_rpm','held_rpm','trip','peak_deg')) for x,y in zip(*modes[:2]))
        a,b=modes[0],modes[2]
        summaries.append(dict(scene=sn,fail=[sum(r['trip']>=0 for r in rs) for rs in modes],
            newly_failed=[x['model'] for x,y in zip(a,b) if x['trip']<0<=y['trip']],
            hold_abs_mean_median=[np.median([r['held_rpm'] for r in rs if r['trip']<0]) for rs in modes],shadow_exact=True))
    (OUT/'moving_screen.json').write_text(json.dumps(clean(dict(rows=rows,summaries=summaries)),indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(clean(summaries),indent=2))

if __name__=='__main__':main()
