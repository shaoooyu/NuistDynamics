"""Compare C/B profile21 and test the prespecified closed-loop prediction.

Run analyze_phase_blocks.py first. Original captures and model pool are immutable.
"""
from pathlib import Path
import sys,json,hashlib,importlib.util
import numpy as np
BASE=Path(__file__).resolve().parent;ROOT=BASE.parents[1];OUT=BASE/'analysis'
sys.path.insert(0,str(ROOT/'tools'))
from analyze_phase_blocks import load_audited
from config_contract import ConfigMetadata
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
DEG=180/np.pi

def complex_part(x):return complex(x['h_real'],x['h_imag'])
def pack_complex(h):return dict(real=float(h.real),imag=float(h.imag),gain=float(abs(h)),phase_deg=float(np.angle(h,deg=True)))
def lp(f,fc):
    b=np.tan(np.pi*fc*.002)/(1+np.tan(np.pi*fc*.002));z=np.exp(-2j*np.pi*f*.002)
    return b*(1+z)/(1-(1-2*b)*z)
def coeff(f,low,fc):return (8+(low-8)*lp(f,fc))*lp(f,8)

def hf(d,mask,n=512):
    ids=np.flatnonzero(mask);segments=np.split(ids,np.flatnonzero(np.diff(d['tick'][ids])!=1)+1)
    w=np.hanning(n);f=np.fft.rfftfreq(n,.002);spectra=[];covered=set()
    for seg in segments:
        for start in range(0,len(seg)-n+1,n//2):
            ix=seg[start:start+n];covered.update(ix.tolist())
            y=np.column_stack([d['rate_rad_s'][ix]*DEG,d['torque_cmd_nm'][ix],d['iq_ma'][ix]*.001])
            p=abs(np.fft.rfft((y-y.mean(axis=0))*w[:,None],axis=0))**2/(500*sum(w*w));p[1:-1]*=2;spectra.append(p)
    if not spectra:return dict(windows=0)
    p=np.mean(spectra,axis=0);r=dict(windows=len(spectra),covered_fraction=len(covered)/len(ids))
    for lo,hi in [(20,30),(20,200)]:r[f'band{lo}_{hi}']=dict(zip(['q_deg_s','u_nm','iq_A'],np.sqrt(p[(f>=lo)&(f<=hi)].sum(axis=0)*500/n).tolist()))
    return r

def main():
    records=json.loads((OUT/'phase/phase_blocks_summary.json').read_text())
    D={'C' if '_C_p21_' in r['name'] else 'B':r for r in records};extra={};hashes={}
    for key,r in D.items():
        path=BASE/(r['name']+'.csv')
        for ext in ['.csv','.bin','.quality.json','.config.json','.run.json']:
            p=path.with_suffix(ext);hashes[str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
        lines,d,q,end=load_audited(path)
        assert all(x in lines for x in json.loads(path.with_suffix('.config.json').read_text())['metadata'])
        cfg=ConfigMetadata()
        for line in lines:cfg.feed(line)
        assert cfg.complete()
        savedq=json.loads(path.with_suffix('.quality.json').read_text())
        for k in ['received_samples','mcu_dropped','crc_errors','unavailable_transmitted']:assert q[k]==savedq[k]
        t=d['ident_tick']*.002;run=d['run_id']>0;valid=run&(d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)
        assert valid[run].all()
        high=np.zeros(len(t),bool);bg=np.zeros(len(t),bool)
        for p in r['periods']:
            if p['tone_peak_nm']==.018:high|=valid&(t>=p['start_s'])&(t<p['end_s'])
        for b in r['blocks']:
            if 'phase' not in b:bg|=valid&(t>=b['start_s'])&(t<b['end_s'])
        bg_motion=[b['motion'] for b in r['blocks'] if 'phase' not in b]
        extra[key]=dict(config=cfg.values,loss_fraction=q['unavailable_transmitted']/end['samples'],work_max_us=end['work_max_cycles']/170,
            max_gap_ms=float(np.max(np.diff(d['ms'][run]))),
            active_command_peak_nm=float(max(abs(d['torque_cmd_nm'][run]))),wheel_peak_rpm=float(max(abs(d['wheel_rpm'][run]))),
            background_low_q_rms=float(np.sqrt(np.mean([b['low_q_rms_deg_s']**2 for b in bg_motion]))),
            background_off_q_rms=float(np.sqrt(np.mean([b['off_target_low_q_rms_deg_s']**2 for b in bg_motion]))),
            background_roll_std=float(np.sqrt(np.mean([b['roll_std_deg']**2 for b in bg_motion]))),
            background_low_q_by_block=[b['low_q_rms_deg_s'] for b in bg_motion],
            hf={label:{str(n):hf(d,mask,n) for n in [512,1024]} for label,mask in [('background',bg),('high',high)]},
            raw_guard=dict(faults=np.unique(d['faults']).tolist(),reference_clipped=r['dynamic']['reference_clipped_samples'],torque_clipped=r['dynamic']['candidate_torque_clipped_samples']))
    results={}
    for channel in ['rate_rad_s','roll_rad','wheel_rpm','torque_cmd_nm','iq_ma']:
        c,b=[D[k]['fourier'][channel]['by_amplitude']['0.018'] for k in ['C','B']]
        hc,hb=complex_part(c),complex_part(b);ce=np.array(c['period_h_real'])+1j*np.array(c['period_h_imag']);be=np.array(b['period_h_real'])+1j*np.array(b['period_h_imag'])
        results[channel]=dict(ratio=pack_complex(hb/hc),C_peak=c['phase_normalized_output_peak'],B_peak=b['phase_normalized_output_peak'],
            all_period_pair_gain_ratio_range=[float(min(abs(be))/max(abs(ce))),float(max(abs(be))/min(abs(ce)))],
            phase_matched_ratios={p:pack_complex(complex_part(b['by_phase'][p])/complex_part(c['by_phase'][p])) for p in ['A','B']},
            period_gains_C=abs(ce).tolist(),period_gains_B=abs(be).tolist(),
            leave_one_period_ratio_range=[float(min(abs(np.mean(np.delete(be,i)))/abs(np.mean(np.delete(ce,j))) for i in range(4) for j in range(4))),float(max(abs(np.mean(np.delete(be,i)))/abs(np.mean(np.delete(ce,j))) for i in range(4) for j in range(4)))])
    prior_path=ROOT/'experiments/2026-11-4_amplitude/analysis/phase/DYN100_p21_blocks.json'
    old=json.loads(prior_path.read_text());h0=complex_part(old['fourier']['rate_rad_s']['by_amplitude']['0.018'])/DEG
    hc=complex_part(D['C']['fourier']['rate_rad_s']['by_amplitude']['0.018'])/DEG
    hb=complex_part(D['B']['fourier']['rate_rad_s']['by_amplitude']['0.018'])/DEG
    c0=coeff(.55,10.5,1.5);cc=coeff(.55,12.5,2.5);cb=coeff(.55,14,1.5)
    predicted_c=h0/(1-(cc-c0)*h0);predicted_b=h0/(1-(cb-c0)*h0)
    cross=hc/(1-(cb-cc)*hc)
    pred=dict(old_D0_predicted_B_over_C=pack_complex(predicted_b/predicted_c),observed_B_over_C=pack_complex(hb/hc),
        historical_prediction_C=pack_complex(predicted_c*DEG),historical_prediction_B=pack_complex(predicted_b*DEG),
        C_based_prediction_B=pack_complex(cross*DEG),C_based_B_complex_error=float(abs(hb-cross)/abs(hb)),
        C_based_B_gain_error=float(abs(cross)/abs(hb)-1),C_based_B_phase_error_deg=float(np.angle(cross/hb,deg=True)),
        observed_inverse_difference=pack_complex(1/hb-1/hc),expected_inverse_difference=pack_complex(-(cb-cc)),
        inverse_difference_relative_error=float(abs((1/hb-1/hc)+(cb-cc))/abs(cb-cc)))
    # Instrumental harmonic ratio: use injection as common reference, NOT a
    # time-domain regression of feedback-correlated command against motion.
    plant={};omega=2*np.pi*.55
    for key,r in D.items():
        part=lambda ch:r['fourier'][ch]['by_amplitude']['0.018']
        hs=lambda ch:np.array(part(ch)['period_h_real'])+1j*np.array(part(ch)['period_h_imag'])
        hu=complex_part(part('torque_cmd_nm'));hq=complex_part(part('rate_rad_s'))/DEG
        hw=complex_part(part('wheel_rpm'))*2*np.pi/60;ht=complex_part(part('roll_rad'))/DEG
        pq,pw=hq/hu,hw/hu
        def equivalent(pq,pw):
            lagq=np.pi/2-np.angle(pq);lagw=-np.pi/2-np.angle(pw)
            return dict(G_plus_omega2J=float(omega*np.cos(lagq)/abs(pq)),Tq_s=float(np.tan(lagq)/omega),
                Jwe=float(np.cos(lagw)/(omega*abs(pw))),Tw_s=float(np.tan(lagw)/omega))
        periods=[equivalent(a,b) for a,b in zip(hs('rate_rad_s')/DEG/hs('torque_cmd_nm'),hs('wheel_rpm')*2*np.pi/60/hs('torque_cmd_nm'))]
        plant[key]=dict(q_from_command=pack_complex(pq),wheel_from_command=pack_complex(pw),angle_from_command=pack_complex(ht/hu),
            angle_over_integrated_rate=pack_complex(ht*1j*omega/hq),equivalent_at_point=equivalent(pq,pw),period_equivalents=periods)
    plant['cross_controller_difference']={channel:pack_complex(complex(plant['B'][channel]['real'],plant['B'][channel]['imag'])/complex(plant['C'][channel]['real'],plant['C'][channel]['imag'])) for channel in ['q_from_command','wheel_from_command','angle_from_command']}
    plant['eight_period_ranges']={k:[min(p[k] for key in ['C','B'] for p in plant[key]['period_equivalents']),max(p[k] for key in ['C','B'] for p in plant[key]['period_equivalents'])] for k in ['G_plus_omega2J','Tq_s','Jwe','Tw_s']}
    plant['interpretation']='Local command-equivalent transfer at 0.55Hz under 18mNm excitation, conditional on negligible injection-correlated background. Algebraic parameter combinations assume the existing first-order-lag plant forms. Eight-period ranges are sensitivity, not confidence intervals; no COM or calibrated inertia claim.'
    # Candidate consistency only; keep the frozen pool and earlier screen untouched.
    spec=importlib.util.spec_from_file_location('prior_models',ROOT/'docs/research/next_controller_20261103/analyze_next.py')
    prior=importlib.util.module_from_spec(spec);spec.loader.exec_module(prior)
    poolpath=ROOT/'docs/research/model_ensemble_20261102/model_members.npz';pool=np.load(poolpath)['relaxed']
    oldscreenpath=ROOT/'experiments/2026-11-4_amplitude/analysis/validation_20261104/conditional_model_errors.npz'
    oldscreen=np.load(oldscreenpath)['joint_max_error']<=.1
    errors=[]
    for key,low,fc in [('C',12.5,2.5),('B',14,1.5)]:
        c=dict(K=100.,R=8.,Rlow=low,shelf_hz=fc,V=.0036414/100)
        model=prior.response(pool,[.55],c);pq,pw,pth=prior.components(pool,2j*np.pi*np.array([.55]))
        theta=pth/model['D']
        channels=[('rate_rad_s',model['q'][:,0]*DEG),('roll_rad',theta[:,0]*DEG),('wheel_rpm',model['w'][:,0]*60/(2*np.pi)),('torque_cmd_nm',model['u'][:,0])]
        errors.append(np.column_stack([abs(v-complex_part(D[key]['fourier'][ch]['by_amplitude']['0.018']))/abs(complex_part(D[key]['fourier'][ch]['by_amplitude']['0.018'])) for ch,v in channels]))
    err=np.stack(errors,axis=1);joint=err.max(axis=(1,2))
    modelcheck=dict(pool_size=len(pool),old_working_count=int(oldscreen.sum()),channels=['q','roll','wheel','command'],
        max_error_min_median_max=np.quantile(joint,[0,.5,1]).tolist(),budget_counts={str(b):dict(full=int((joint<=b).sum()),old_working=int(((joint<=b)&oldscreen).sum())) for b in [.05,.1,.15,.2]},
        note='Two new controller records at ONE frequency; deterministic complex-error budgets, not probabilities or physical calibration. No frozen models removed.')
    np.savez(OUT/'candidate_consistency.npz',relative_complex_errors=err,joint_max_error=joint,previous_working_mask=oldscreen)
    for p in [prior_path,poolpath,oldscreenpath]:hashes[str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
    summary=dict(extra=extra,channel_comparison=results,prediction=pred,local_plant=plant,model_consistency=modelcheck,source_sha256=hashes)
    (OUT/'comparison.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    for key,color,dx in [('C','tab:blue',-.06),('B','tab:orange',.06)]:
        part=D[key]['fourier']['rate_rad_s']['by_amplitude']['0.018'];h=np.array(part['period_h_real'])+1j*np.array(part['period_h_imag'])
        axes[0].plot(np.arange(4)+dx,abs(h),'o-',color=color,label=key)
        axes[1].plot(np.arange(4)+dx,np.angle(h,deg=True),'o-',color=color,label=key)
    axes[0].set_ylabel('Rate gain ((deg/s)/nominal Nm)');axes[1].set_ylabel('Phase (deg)')
    for ax in axes[:2]:ax.set_xticks(range(4),['A1','A2','B1','B2']);ax.set_xlabel('20 s steady period');ax.legend();ax.grid(alpha=.2)
    centers=[abs(predicted_b/predicted_c),abs(hb/hc)];axes[2].bar(['Prior prediction','Measured B / C'],centers,color=['gray','tab:orange']);axes[2].axhline(1,color='black',ls='--',lw=.7)
    for i,v in enumerate(centers):axes[2].text(i,v+.015,f'{v:.3f}',ha='center')
    axes[2].set_ylim(0,1.12);axes[2].set_ylabel('Rate amplitude ratio');axes[2].grid(axis='y',alpha=.2)
    fig.suptitle('0.55 Hz, 18 mNm: B reduces the repeatable rate response')
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in hashes.items())
    print(json.dumps(dict(prediction=pred,model=modelcheck,channels=results),indent=2))

if __name__=='__main__':main()
