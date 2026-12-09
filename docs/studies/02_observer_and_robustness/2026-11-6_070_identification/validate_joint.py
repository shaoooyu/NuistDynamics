"""Within-record held-phase checks and older-frequency extrapolation audit."""
import json
import numpy as np
import analyze_joint as a
from analyze_identification import fourier_fit

def plant_phase(r,phase):
    h=lambda ch:complex(a.part(r,ch)['by_phase'][phase]['h_real'],a.part(r,ch)['by_phase'][phase]['h_imag'])
    q=h('rate_rad_s')/a.DEG;w=h('wheel_rpm')*np.pi/30;t=h('roll_rad')/a.DEG;u=h('torque_cmd_nm')
    return np.array([q/u,(w+q)/u,t/u])

def main():
    new=json.loads((a.OUT/'phase/phase_blocks_summary.json').read_text())[0]
    old=json.loads((a.ROOT/'experiments/2026-11-6_CB_p21/analysis/phase/phase_blocks_summary.json').read_text())
    old.sort(key=lambda r:'_B_p21_' in r['name'])
    result=json.loads((a.OUT/'joint_results.json').read_text());center=np.array(result['common_model']['center'])
    checks=[]
    for i in range(2):
        for phase,opposite in [('A','B'),('B','A')]:
            target=np.column_stack([a.plants(old[i],False),plant_phase(new,phase)])
            p,_=a.fit(target)
            held=np.column_stack([a.plants(old[1-i],False),plant_phase(new,opposite)])
            q,w,t=a.prior.components(p,1j*a.OM)
            errors=abs(np.vstack([q,w,t])/held-1)
            c=a.cfg('C' if i==1 else 'B',low=12.5 if i==1 else 14,fc=2.5 if i==1 else 1.5)
            pred055=a.prior.response(p,[.55],c)['q'][0,0]
            measured055=a.hm(old[1-i],'rate_rad_s')/a.DEG
            pp=a.part(new,'rate_rad_s')['by_phase'][opposite]
            measured070=complex(pp['h_real'],pp['h_imag'])/a.DEG
            pred070=a.prior.response(p,[.7],a.cfg('C'))['q'][0,0]
            checks.append(dict(train055=old[i]['name'],train070_phase=phase,
                plant_complex_error=errors.tolist(),
                closed_rate055_error=float(abs(pred055/measured055-1)),
                closed_rate070_error=float(abs(pred070/measured070-1))))
    historical=[]
    base=a.ROOT/'experiments/2026-11-2_rate_filter/analysis'
    for folder in ['identification_20261103','amplitude_20261103','phase_check_20261103']:
        for r in json.loads((base/folder/'summary.json').read_text())['records']:
            for q,u in zip(r['fourier']['rate_rad_s'],r['fourier']['torque_cmd_nm']):
                f=q['frequency_hz']
                if f<1:continue
                measured=complex(q['h_real'],q['h_imag'])/a.DEG/complex(u['h_real'],u['h_imag'])
                pred=a.prior.components(center,2j*np.pi*f)[0].item()
                historical.append(dict(name=r['name'],f=f,complex_error=float(abs(pred/measured-1)),
                    gain_error=float(abs(pred/measured)-1),phase_error_deg=float(np.angle(pred/measured,deg=True))))
    # Quantify nuisance-trend dependence of the q/u ratio that determines J.
    raw=next(a.BASE.glob('*.csv'));_,d,_,_=a.load_audited(raw)
    t=d['ident_tick']*.002;channels=['applied_nm','rate_rad_s','torque_cmd_nm']
    ys=np.column_stack([d[k] for k in channels]);p_untrend=[];p_trend=[];closures=[]
    for start in new['schedule']['period_starts_s']:
        m=(d['run_id']>0)&(d['mode']==2)&(t>=start)&(t<start+20)
        p0=fourier_fit(t[m],ys[m],trend=False)[13];p1=fourier_fit(t[m],ys[m],trend=True)[13]
        p_untrend.append(p0[1]/p0[2]);p_trend.append(p1[1]/p1[2])
    p_untrend=np.array(p_untrend);p_trend=np.array(p_trend)
    deltaA=-a.OM[1]*((1/p_untrend).imag-(1/p_trend).imag)
    q=a.hs(new,'rate_rad_s')/a.DEG;th=a.hs(new,'roll_rad')/a.DEG;w=a.hs(new,'wheel_rpm')*np.pi/30;u=a.hs(new,'torque_cmd_nm')
    closure=u-(1+100*th+a.prior.cf(a.cfg('C'),1j*a.OM[1])*q+.0036414*(np.exp(-.002j*a.OM[1])*w+q))
    oldextras=json.loads((a.ROOT/'experiments/2026-11-6_CB_p21/analysis/comparison.json').read_text())['extra']['C']
    hfcomp={n:result['extra']['hf']['background'][n]['band20_30']['q_deg_s']/oldextras['hf']['background'][n]['band20_30']['q_deg_s']-1 for n in ['512','1024']}
    out=dict(held_phase_checks=checks,historical_extrapolation=historical,
        nuisance_sensitivity=dict(plant_relative_difference=a.span(abs(p_untrend/p_trend-1)),delta_J_if_A055_fixed=a.span(deltaA/a.DELTA)),
        control_closure_relative_error=a.span(abs(closure/u)),background_hf20_30_change_vs_C_p21=hfcomp,
        interpretation='Held phases and controllers are excluded from the corresponding fit but are not independent days. Old higher-frequency data have 9..64% deembedded scatter; extrapolation errors include run differences.')
    (a.OUT/'validation.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    models=np.vstack([center,np.load(a.OUT/'two_frequency_models.npz')['members']])
    matrices=a.impact.plant_matrices(models,'sensor');rows=[]
    for c in [a.cfg('C'),a.cfg('B',low=14,fc=1.5),a.cfg('F',low=14),a.cfg('E',low=15.5,fc=1.5),a.cfg('G',k=108,low=14,fc=1.5)]:
        F,*_=a.impact.closed_discrete(matrices,c)
        z=np.linalg.eigvals(F).astype(complex);z[abs(z)<1e-15]=1e-15
        poles=np.log(z)/.002;values=[]
        for ss in poles:
            low=[x for x in ss if .15<x.imag/(2*np.pi)<1.5];r=max(low,key=lambda x:x.real)
            values.append([r.imag/(2*np.pi),-r.real/abs(r),-max(ss.real)])
        values=np.array(values)
        rows.append(dict(controller=c,center=values[0].tolist(),ranges=[a.span(values[1:,i]) for i in range(3)]))
    (a.OUT/'modes.json').write_text(json.dumps(dict(columns=['oscillatory_frequency_hz','damping_ratio','slowest_decay_per_s'],rows=rows),indent=2),encoding='utf-8')
    print(json.dumps(out,indent=2))

if __name__=='__main__':main()
