"""Held-out E prediction, using unchanged F/C captures and frozen models."""
from pathlib import Path
import hashlib
import importlib.util
import json
import numpy as np

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
OUT = BASE / 'analysis'
spec = importlib.util.spec_from_file_location('f_reference', BASE.parent/'2026-11-6_F_p21/analyze_f.py')
ref = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ref)
old, joint, DEG = ref.old, ref.joint, ref.DEG
import matplotlib.pyplot as plt


def main():
    paths = {k: BASE.parent/f'2026-11-6_{k}_p21/analysis/phase/phase_blocks_summary.json' for k in ['E', 'F']}
    records = {k: json.loads(p.read_text())[0] for k,p in paths.items()}
    cpath = BASE.parent/'2026-11-6_CB_p21/analysis/phase/phase_blocks_summary.json'
    records['C'] = next(r for r in json.loads(cpath.read_text()) if '_C_p21_' in r['name'])
    modelpath = BASE.parent/'2026-11-6_070_identification/analysis/two_frequency_models.npz'
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in [*paths.values(), cpath, modelpath]}
    comparison = {}
    for ch in ['rate_rad_s','roll_rad','wheel_rpm','torque_cmd_nm','iq_ma']:
        e,f = [ref.hm(records[k],ch) for k in ['E','F']]
        ee,ff = [ref.hs(records[k],ch) for k in ['E','F']]
        comparison[ch] = dict(E_over_F=old.pack_complex(e/f), E_over_C=old.pack_complex(e/ref.hm(records['C'],ch)),
            peaks={k:ref.part(records[k],ch)['phase_normalized_output_peak'] for k in records},
            phase_matched_ratios={ph: old.pack_complex(old.complex_part(ref.part(records['E'],ch)['by_phase'][ph])/old.complex_part(ref.part(records['F'],ch)['by_phase'][ph])) for ph in ['A','B']},
            delete_one_each_ratio_range=ref.span([abs(np.mean(np.delete(ee,i)))/abs(np.mean(np.delete(ff,j))) for i in range(4) for j in range(4)]),
            all_window_pair_ratio_range=[float(min(abs(ee))/max(abs(ff))),float(max(abs(ee))/min(abs(ff)))])
    hf,he=[ref.hm(records[k],'rate_rad_s')/DEG for k in ['F','E']]
    delta=old.coeff(.55,15.5,1.5)-old.coeff(.55,14,2.5)
    pred=hf/(1-delta*hf)
    assert np.isclose(abs(pred)*DEG*.018, .1094739564, atol=1e-9)
    models=np.load(modelpath)
    cfg=joint.cfg('E',low=15.5,fc=1.5)
    rr=joint.prior.response(models['members'],[.55],cfg)
    q,w,th=joint.prior.components(models['members'],2j*np.pi*.55)
    values=np.stack([rr['q'][:,0],(th/rr['D'])[:,0],(rr['w']-rr['q'])[:,0],rr['u'][:,0]],axis=1)
    measured=np.array([he,ref.hm(records['E'],'roll_rad')/DEG,ref.hm(records['E'],'wheel_rpm')*np.pi/30,ref.hm(records['E'],'torque_cmd_nm')])
    errors=abs(values/measured[None,:]-1)
    center=joint.prior.response(models['center'],[.55],cfg)['q'].item()
    each=ref.hs(records['E'],'rate_rad_s')/DEG
    prediction=dict(F_based=old.pack_complex(pred*DEG), observed=old.pack_complex(he*DEG),
        predicted_peak_deg_s=float(abs(pred)*DEG*.018), observed_peak_deg_s=float(abs(he)*DEG*.018),
        observed_over_predicted_gain_error=float(abs(he/pred)-1), phase_error_deg=float(np.angle(he/pred,deg=True)),
        complex_error=float(abs(he/pred-1)),
        window_observed_over_predicted_errors=[float(abs(x/pred)-1) for x in each],
        delete_one_prediction_errors=ref.span([abs(np.mean(np.delete(each,i))/pred)-1 for i in range(4)]),
        frozen_center=old.pack_complex(center*DEG), frozen_center_complex_error=float(abs(center/he-1)),
        frozen_models_errors=errors.tolist(), frozen_models_four_channel_max_error=ref.span(errors.max(axis=1)),
        frozen_models_pass_counts={str(b):int(sum(errors.max(axis=1)<=b)) for b in [.05,.1]})
    plants={k:dict(q=old.pack_complex(joint.plants(r,False)[0]),
        equivalents=joint.equivalent(joint.plants(r,False),2*np.pi*.55),
        period_equivalents=[joint.equivalent(x,2*np.pi*.55) for x in joint.plants(r).T]) for k,r in records.items()}
    details={}; wins={}; spectra={}
    for key in ['E','F']:
        r=records[key];raw=Path(r['source'])
        for ext in ['.csv','.bin','.quality.json','.config.json','.run.json']:
            p=raw.with_suffix(ext);hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
        lines,data,qual,end=ref.load_audited(raw)
        config=ref.ConfigMetadata()
        for line in lines:config.feed(line)
        assert config.complete()
        assert all(x in lines for x in json.loads(raw.with_suffix('.config.json').read_text())['metadata'])
        expected={'dynamic.mode':2,'dynamic.k':100,'dynamic.w':.0036414,'dynamic.rate_high':8,
            'dynamic.rate_low':15.5 if key=='E' else 14,'dynamic.cutoff_hz':1.5 if key=='E' else 2.5,'filter.rate.cutoff_hz':8}
        assert all(np.isclose(config.values[k],v) for k,v in expected.items())
        active=(data['run_id']>0)&np.isin(data['ident_phase'],[2,3,4]);t=data['ident_tick']*.002
        assert ((data['mode'][active]==2)&(data['faults'][active]==0)&(data['filter_valid'][active]==1)).all()
        blocks={'background':[(b['start_s'],b['end_s']) for b in r['blocks'] if 'phase' not in b],
            'high':[(p['start_s'],p['end_s']) for p in r['periods'] if p['tone_peak_nm']==.018]}
        hfparts={};wins[key]={};spectra[key]={}
        for label,bs in blocks.items():
            mask=np.zeros(len(t),bool)
            for lo,hi in bs:mask|=active&(t>=lo)&(t<hi)
            hfparts[label]={str(n):old.hf(data,mask,n) for n in [512,1024]}
            wins[key][label],spectra[key][label],frequencies=ref.windows(data,t,active,bs,label)
        bg=[b['motion'] for b in r['blocks'] if 'motion' in b]
        details[key]=dict(config=config.values,quality=qual,end=end,loss_fraction=qual['unavailable_transmitted']/end['samples'],
            max_gap_ms=float(np.diff(data['ms'][active]).max()), work_max_us=end['work_max_cycles']/170,
            wheel_peak_rpm=float(abs(data['wheel_rpm'][active]).max()), command_peak_nm=float(abs(data['torque_cmd_nm'][active]).max()),
            hf=hfparts,background_low_q_rms=float(np.sqrt(np.mean([b['low_q_rms_deg_s']**2 for b in bg]))),
            background_off_q_rms=float(np.sqrt(np.mean([b['off_target_low_q_rms_deg_s']**2 for b in bg]))),
            steady_motion=r['motion_by_amplitude']['0.018'],dynamic_audit=r['dynamic'])
        print(key,'raw audit and spectra complete',flush=True)
    hf_compare={label:{n:{band:{ch:details['E']['hf'][label][n][band][ch]/details['F']['hf'][label][n][band][ch]-1 for ch in ['q_deg_s','u_nm','iq_A']} for band in ['band20_30','band20_200']} for n in ['512','1024']} for label in ['background','high']}
    def select(label,predicate):
        groups={k:[x for x in wins[k][label] if predicate(x)] for k in wins}
        counts={k:len(v) for k,v in groups.items()}
        if not all(counts.values()):return dict(counts=counts,ratio=None)
        rms={k:np.sqrt(np.mean([v['powers'] for v in vs],axis=0)) for k,vs in groups.items()}
        return dict(counts=counts,rms={k:v.tolist() for k,v in rms.items()},ratio=(rms['E']/rms['F']).tolist())
    selections={}
    for label in ['background','high']:
        selections[label]={'all':select(label,lambda x:True),'rpm150_250':select(label,lambda x:150<=x['rpm']<250)}
        if label=='background':
            selections[label]['quiet']=select(label,lambda x:x['lp_rms_deg_s']<=.1)
            selections[label]['quiet_rpm150_250']=select(label,lambda x:x['lp_rms_deg_s']<=.1 and 150<=x['rpm']<250)
    result=dict(comparison=comparison,prediction=prediction,plant=plants,
        plant_E_over_F=old.pack_complex(joint.plants(records['E'],False)[0]/joint.plants(records['F'],False)[0]),
        details=details,hf_comparison=hf_compare,state_conditioned_hf=selections,hf_windows=wins,
        background_leave_one_out=[select('background',lambda x:x['block']!=j) for j in range(5)],source_sha256=hashes,
        user_confirmation='E profile21 hands off after Enter; unchanged mechanics, motor and IMU; no obvious abnormality.')
    (OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for key,col in [('F','tab:blue'),('E','tab:orange')]:
        axes[0].plot(range(4),abs(ref.hs(records[key],'rate_rad_s'))*.018,'o-',label=key,color=col)
        for i,label in enumerate(['background','high']):axes[i+1].semilogy(frequencies,spectra[key][label][:,0],label=key,color=col)
    axes[0].axhline(abs(pred)*DEG*.018,color='green',label='E prior prediction')
    axes[0].axhspan(.1094739564*.95,.1094739564*1.05,color='green',alpha=.1,label='Prediction +/-5%')
    axes[0].set_xticks(range(4),['A1','A2','B1','B2']);axes[0].set_ylabel('0.55 Hz rate peak (deg/s)')
    for i,label in enumerate(['No-injection background','18 mNm steady']):
        axes[i+1].set(title=label,xlabel='Frequency (Hz)',ylabel='Rate PSD (deg/s)^2/Hz',xlim=(10,60));axes[i+1].axvspan(20,30,color='gray',alpha=.1)
    for ax in axes:ax.grid(alpha=.25);ax.legend()
    fig.suptitle('E profile21: frozen prediction and separate high-frequency comparison')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==v for p,v in hashes.items())
    print(json.dumps(dict(prediction=prediction,plant_E_over_F=result['plant_E_over_F'],hf=hf_compare,selection=selections),indent=2))


if __name__=='__main__':main()
