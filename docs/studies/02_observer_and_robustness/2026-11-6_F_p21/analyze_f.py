"""Held-out F profile21: prespecified C->F prediction and state-aware HF check."""
from pathlib import Path
import sys,json,hashlib,importlib.util
import numpy as np
BASE=Path(__file__).resolve().parent;ROOT=BASE.parents[1];OUT=BASE/'analysis'
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
old=module('cb_f',ROOT/'experiments/2026-11-6_CB_p21/analyze_cb.py')
joint=module('joint_f',ROOT/'experiments/2026-11-6_070_identification/analyze_joint.py')
import matplotlib.pyplot as plt
DEG=180/np.pi
def part(r,ch):return r['fourier'][ch]['by_amplitude']['0.018']
def hm(r,ch):return old.complex_part(part(r,ch))
def hs(r,ch):
    p=part(r,ch);return np.array(p['period_h_real'])+1j*np.array(p['period_h_imag'])
def span(x):return np.quantile(x,[0,.5,1]).tolist()

def windows(d,t,valid,blocks,label,n=1024):
    rows=[];spectra=[];w=np.hanning(n);f=np.fft.rfftfreq(n,.002)
    for b,(lo,hi) in enumerate(blocks):
        ids=np.flatnonzero(valid&(t>=lo)&(t<hi));pieces=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
        for piece in pieces:
            for start in range(0,len(piece)-n+1,n):
                ix=piece[start:start+n]
                y=np.column_stack([d['rate_rad_s'][ix]*DEG,d['torque_cmd_nm'][ix],d['iq_ma'][ix]*.001])
                p=abs(np.fft.rfft((y-y.mean(axis=0))*w[:,None],axis=0))**2/(500*sum(w*w));p[1:-1]*=2
                band=(f>=20)&(f<=30);bp=p[band].sum(axis=0)*500/n
                rows.append(dict(label=label,block=b,time_s=float(t[ix].mean()),rpm=float(d['wheel_rpm'][ix].mean()),
                    lp_rms_deg_s=float(np.sqrt(np.mean((d['rate_filtered_rad_s'][ix]*DEG)**2))),
                    powers=bp.tolist()))
                spectra.append(p)
    return rows,np.mean(spectra,axis=0),f

def main():
    path=next(BASE.glob('*.csv'));frec=json.loads((OUT/'phase/phase_blocks_summary.json').read_text())[0]
    cbpath=ROOT/'experiments/2026-11-6_CB_p21/analysis/phase/phase_blocks_summary.json'
    records=json.loads(cbpath.read_text());D={('C' if '_C_p21_' in r['name'] else 'B'):r for r in records};D['F']=frec
    modelpath=ROOT/'experiments/2026-11-6_070_identification/analysis/two_frequency_models.npz'
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [cbpath,modelpath,OUT/'phase/phase_blocks_summary.json']}
    comparisons={}
    for ch in ['rate_rad_s','roll_rad','wheel_rpm','torque_cmd_nm','iq_ma']:
        c,f=hm(D['C'],ch),hm(D['F'],ch);cc,ff=hs(D['C'],ch),hs(D['F'],ch)
        comparisons[ch]=dict(ratio=old.pack_complex(f/c),C_peak=part(D['C'],ch)['phase_normalized_output_peak'],F_peak=part(D['F'],ch)['phase_normalized_output_peak'],
            all_pair_gain_ratio_range=[float(min(abs(ff))/max(abs(cc))),float(max(abs(ff))/min(abs(cc)))],
            phase_matched_ratios={ph:old.pack_complex(old.complex_part(part(D['F'],ch)['by_phase'][ph])/old.complex_part(part(D['C'],ch)['by_phase'][ph])) for ph in ['A','B']},
            delete_one_each_ratio_range=span([abs(np.mean(np.delete(ff,i)))/abs(np.mean(np.delete(cc,j))) for i in range(4) for j in range(4)]))
    hc,hf=hm(D['C'],'rate_rad_s')/DEG,hm(D['F'],'rate_rad_s')/DEG
    delta=old.coeff(.55,14,2.5)-old.coeff(.55,12.5,2.5)
    pred=hc/(1-delta*hc)
    models=np.load(modelpath);cf=joint.cfg('F',low=14)
    rr=joint.prior.response(models['members'],[.55],cf)
    q,w,th=joint.prior.components(models['members'],2j*np.pi*.55)
    values=np.stack([rr['q'][:,0],(th/rr['D'])[:,0],(rr['w']-rr['q'])[:,0],rr['u'][:,0]],axis=1)
    measured=np.array([hf,hm(D['F'],'roll_rad')/DEG,hm(D['F'],'wheel_rpm')*np.pi/30,hm(D['F'],'torque_cmd_nm')])
    errors=abs(values/measured[None,:]-1)
    center=joint.prior.response(models['center'],[.55],cf)['q'].item()
    prediction=dict(C_based_predicted_rate=old.pack_complex(pred*DEG),observed_rate=old.pack_complex(hf*DEG),
        predicted_peak_deg_s=float(abs(pred)*DEG*.018),gain_error=float(abs(pred/hf)-1),phase_error_deg=float(np.angle(pred/hf,deg=True)),complex_error=float(abs(pred/hf-1)),
        frozen_center_prediction=old.pack_complex(center*DEG),frozen_center_complex_error=float(abs(center/hf-1)),
        frozen_models_four_channel_max_error=span(errors.max(axis=1)),frozen_models_pass_counts={str(b):int(sum(errors.max(axis=1)<=b)) for b in [.05,.1]})
    plants={}
    for key,r in D.items():
        p=joint.plants(r,False);pp=joint.plants(r)
        plants[key]=dict(q=old.pack_complex(p[0]),wheel_abs=old.pack_complex(p[1]),roll=old.pack_complex(p[2]),
            equivalents=joint.equivalent(p,2*np.pi*.55),period_equivalents=[joint.equivalent(x,2*np.pi*.55) for x in pp.T])
    plant_ratio=old.pack_complex(joint.plants(D['F'],False)[0]/joint.plants(D['C'],False)[0])
    details={};allwindows={};spectra={}
    for key in ['C','F']:
        r=D[key];raw=Path(r['source'])
        for ext in ['.csv','.bin','.config.json','.quality.json','.run.json']:
            p=raw.with_suffix(ext);hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
        lines,data,qual,end=load_audited(raw);cfg=ConfigMetadata()
        for line in lines:cfg.feed(line)
        assert cfg.complete();assert all(x in lines for x in json.loads(raw.with_suffix('.config.json').read_text())['metadata'])
        expected={'dynamic.mode':2,'dynamic.k':100,'dynamic.w':.0036414,'dynamic.rate_high':8,'dynamic.rate_low':12.5 if key=='C' else 14,'dynamic.cutoff_hz':2.5,'filter.rate.cutoff_hz':8}
        assert all(np.isclose(cfg.values[k],v) for k,v in expected.items())
        active=(data['run_id']>0)&np.isin(data['ident_phase'],[2,3,4]);t=data['ident_tick']*.002
        assert ((data['mode'][active]==2)&(data['faults'][active]==0)&(data['filter_valid'][active]==1)).all()
        blocks={'background':[(b['start_s'],b['end_s']) for b in r['blocks'] if 'phase' not in b],
                'high':[(p['start_s'],p['end_s']) for p in r['periods'] if p['tone_peak_nm']==.018]}
        hfparts={};allwindows[key]={};spectra[key]={}
        for label,bs in blocks.items():
            mask=np.zeros(len(t),bool)
            for lo,hi in bs:mask|=active&(t>=lo)&(t<hi)
            hfparts[label]={str(n):old.hf(data,mask,n) for n in [512,1024]}
            wins,psd,frequencies=windows(data,t,active,bs,label)
            allwindows[key][label]=wins;spectra[key][label]=psd
        bg=[b['motion'] for b in r['blocks'] if 'motion' in b]
        details[key]=dict(config=cfg.values,quality=qual,loss_fraction=qual['unavailable_transmitted']/end['samples'],
            work_max_us=end['work_max_cycles']/170,max_gap_ms=float(np.diff(data['ms'][active]).max()),
            wheel_peak_rpm=float(abs(data['wheel_rpm'][active]).max()),command_peak_nm=float(abs(data['torque_cmd_nm'][active]).max()),
            hf=hfparts,background_low_q_rms=float(np.sqrt(np.mean([b['low_q_rms_deg_s']**2 for b in bg]))),
            background_off_q_rms=float(np.sqrt(np.mean([b['off_target_low_q_rms_deg_s']**2 for b in bg]))),
            background_rpm=span([b['mean_rpm'] for b in bg]),steady_motion=r['motion_by_amplitude']['0.018'])
    hf_compare={}
    for label in ['background','high']:
        hf_compare[label]={}
        for n in ['512','1024']:
            hf_compare[label][n]={band:{ch:details['F']['hf'][label][n][band][ch]/details['C']['hf'][label][n][band][ch]-1 for ch in ['q_deg_s','u_nm','iq_A']} for band in ['band20_30','band20_200']}
    selections={}
    def select(label,predicate):
        groups={k:[v for v in allwindows[k][label] if predicate(v)] for k in ['C','F']}
        counts={k:len(v) for k,v in groups.items()}
        if not all(counts.values()):return dict(counts=counts,ratio=None)
        rms={k:np.sqrt(np.mean([v['powers'] for v in vs],axis=0)) for k,vs in groups.items()}
        return dict(counts=counts,rms={k:v.tolist() for k,v in rms.items()},ratio=(rms['F']/rms['C']).tolist())
    for label in ['background','high']:
        selections[label]={'all':select(label,lambda x:True),'quiet_01':select(label,lambda x:x['lp_rms_deg_s']<=.1)}
        for lo,hi in [(150,200),(200,250),(150,250),(250,350)]:
            selections[label][f'rpm_{lo}_{hi}']=select(label,lambda x:lo<=x['rpm']<hi)
            selections[label][f'quiet_rpm_{lo}_{hi}']=select(label,lambda x:lo<=x['rpm']<hi and x['lp_rms_deg_s']<=.1)
    # Five matched schedule backgrounds; show whether any one block dominates.
    leave_one=[]
    for j in range(5):leave_one.append(select('background',lambda x:x['block']!=j))
    result=dict(comparison=comparisons,prediction=prediction,plant=plants,plant_F_over_C=plant_ratio,
        details=details,hf_comparison=hf_compare,state_conditioned_hf=selections,hf_windows=allwindows,background_leave_one_out=leave_one,source_sha256=hashes,
        interpretation=['18 mNm blocks are primary. 6 mNm F scatter is ~148%, not evidence for a nonlinear gain ratio.',
            'Frozen two-frequency models predate F data; this is controller holdout validation, not a newly fitted model.',
            'HF state groups are observational sensitivity analyses; frequency-band RMS ratios are not stability margins.',
            'Short-push slow-tail evidence remains separate; profile21 cannot certify recovery from unmeasured physical impulses.'])
    (OUT/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for key,col in [('C','tab:blue'),('F','tab:orange')]:
        q=hs(D[key],'rate_rad_s');axes[0].plot(np.arange(4),abs(q)*.018,'o-',label=key,color=col)
        for i,label in enumerate(['background','high']):axes[i+1].semilogy(frequencies,spectra[key][label][:,0],label=key,color=col)
    axes[0].axhspan(.122,.125,color='green',alpha=.12,label='Prior peak forecast');axes[0].set_xticks(range(4),['A1','A2','B1','B2']);axes[0].set_ylabel('0.55 Hz rate peak (deg/s)')
    for i,label in enumerate(['No-injection background','18 mNm steady']):
        axes[i+1].set(title=label,xlabel='Frequency (Hz)',ylabel='Rate PSD (deg/s)^2/Hz',xlim=(10,60));axes[i+1].axvspan(20,30,color='gray',alpha=.1)
    for ax in axes:ax.grid(alpha=.25);ax.legend()
    fig.suptitle('F profile21: held-out low-frequency prediction and separate HF states')
    fig.savefig(OUT/'comparison.png',dpi=160);plt.close(fig)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==v for p,v in hashes.items())
    print(json.dumps(dict(prediction=prediction,plant_ratio=plant_ratio,hf=hf_compare,selection=selections),indent=2))

if __name__=='__main__':main()
