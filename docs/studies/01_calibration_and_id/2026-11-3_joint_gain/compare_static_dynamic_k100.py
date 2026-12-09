"""Separate angle-gain changes from the added dynamic rate-feedback branch."""
from pathlib import Path
import importlib.util
import json
import numpy as np

BASE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('validation',BASE/'analyze_validation_20261104.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
OUT=BASE/'analysis/static_dynamic_k100_20261104'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    pool=np.load(v.ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    selected=np.load(BASE/'analysis/N1_p17_validation_20261104/local_compatibility.npz')['original_pool_indices']
    B=dict(K=104.04,R=8.5,V=35e-6)
    configs=[
        dict(name='static_K100_keep_speedP35',K=100.,R=8.5,V=35e-6),
        dict(name='static_K100_fixed_W',K=100.,R=8.5,V=.0036414/100),
        dict(name='static_K100_UI_speedP36',K=100.0025,R=8.5,V=36e-6),
        dict(name='static_K100_UI_speedP35',K=100.0025,R=8.5,V=35e-6),
        dict(name='dynamic_K100_fixed_W',K=100.,R=8.,Rlow=10.5,shelf_hz=1.5,V=.0036414/100)]
    bp=v.design.response(pool,v.design.FREQ,B)
    observations=[
        (v.read(BASE/'analysis/validation_20261104/phase/R85_V35_p17_blocks.json'),B),
        (v.read(BASE/'analysis/N1_p17_validation_20261104/phase/N1_R85_V30_p17_blocks.json'),dict(K=104.04,R=8.5,V=30e-6))]
    rows=[]
    for c in configs:
        e=v.design.evaluate(pool,c,bp)
        rr=v.design.response(pool,v.design.FREQ,c)
        ratio=np.max(abs(rr['q']),axis=1)/np.max(abs(bp['q']),axis=1)
        empirical=[]
        for r,original in observations:
            s=2j*np.pi*r['schedule']['frequency_hz'];lag=np.exp(-.002*s)
            q,t,w,u=v.channels(r,True);used=lag*(w-q)+q
            den=1-(c['K']-original['K'])*t-(v.design.cf(c,s)-v.design.cf(original,s))*q-(c['K']*c['V']-original['K']*original['V'])*used
            denB=1-(B['K']-original['K'])*t-(v.design.cf(B,s)-v.design.cf(original,s))*q-(B['K']*B['V']-original['K']*original['V'])*used
            empirical.append(dict(source=r['name'],ratio_to_same_plant_B=v.span(abs(denB/den)),
                B_reference='measured' if original['V']==B['V'] else 'inferred from N1'))
        points=np.array([.55,1.6,2.2,22.])
        fc=v.design.cf(c,2j*np.pi*points)/v.design.cf(B,2j*np.pi*points)
        rows.append(dict(**c,W=c['K']*c['V'],base_rate_P=8.5,roll_P=c['K']/8.5,
            W_ratio=c['K']*c['V']/(B['K']*B['V']),K_ratio=c['K']/B['K'],
            model_full_q_peak_ratio=e['ratios']['q'],model_local106_q_peak_ratio=v.span(ratio[selected]),
            model_external_angle_peak_ratio=e['ratios']['external_theta'],
            model_slowest_decay=e['slowest_decay'],low_model_stable_count=e['stable_count'],
            empirical=empirical,rate_path_frequencies_hz=points.tolist(),
            rate_path_magnitude_ratio=abs(fc).tolist(),rate_path_phase_change_deg=np.angle(fc,deg=True).tolist()))
    out=dict(reference=B,candidates=rows,
        notes=['K is constant in all configurations. Dynamic means an added first-order rate-feedback state.',
            'Full-pool and single-frequency predictions are not baseline RMS measurements or HF stability guarantees.',
            'The UI smallest adjustment is 1e-6; exact fixed-W speedP36.414e-6 is a theoretical comparison, not attainable by those steps from current settings.',
            'All prior source files and frozen predictions remain unchanged.'])
    (OUT/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(out,indent=2))


if __name__=='__main__':main()
