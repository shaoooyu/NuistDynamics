"""Analyze second D50 independently; retain the first-pair report unchanged."""
import json
import numpy as np
import analyze as s
import sensitivity as sen

def main():
    base=s.OUT;first=json.loads((base/'metrics.json').read_text())
    s.OUT=base/'repeat';s.OUT.mkdir(exist_ok=True)
    s.FILES['D50']=base.parent/'20261202_222748_585621_D50_hold60_67d376.csv'
    s.WINDOWS={'RF2':s.WINDOWS,'D50':[(64,75),(122,135),(182,197),(244,258)]}
    s.main();sen.main()
    result=json.loads((s.OUT/'metrics.json').read_text());result['conditions']='User confirmed same previous heavy object, same position, left/right about60s, no other touch, configuration unchanged. Order RF2/D50_1/D50_2.'
    result['first_D50']=first['files']['D50']
    result['config_diff_D50_repeats']={k:[v,result['files']['D50']['config'][k]] for k,v in first['files']['D50']['config'].items() if result['files']['D50']['config'][k]!=v}
    assert not result['config_diff_D50_repeats']
    d=s.a.load(s.FILES['D50']);t=s.a.time(d)
    result['preload_activity_58_63s']=s.h.state(d,58,63)
    result['preload_activity_58_63s']['reference_change_deg']=float(np.rad2deg(d['lqr_reference_rad'][np.searchsorted(t,63)]-d['lqr_reference_rad'][np.searchsorted(t,58)]))
    # Larger-window sensitivity includes the earlier excursion without inferring its cause.
    result['load_L_earlier_onset']=s.event(d,58,70)
    result['comparisons_to_first_D50']={}
    for en in s.h.EVENTS:
        a=first['files']['D50']['events'][en];b=result['files']['D50']['events'][en]
        result['comparisons_to_first_D50'][en]={k:100*(b[k]/a[k]-1) for k in ['wheel_peak_rpm','wheel_increment_peak_rpm','wheel_increment_per_reference_deg','angle_excursion_peak_deg']}
    (s.OUT/'metrics.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
    print('repeat first-load earlier activity',result['preload_activity_58_63s'])

if __name__=='__main__':main()
