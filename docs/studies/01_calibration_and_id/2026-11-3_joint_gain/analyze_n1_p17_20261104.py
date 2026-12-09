"""Validate N1 profile 17 against predictions frozen before this run.

Retain all four periods, including the internally generated excursion. Compare
background and tone windows separately; do not interpret injection as a baseline.
Raw files, old predictions, and firmware are never changed.
"""
from pathlib import Path
import argparse
import importlib.util
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('validation',BASE/'analyze_validation_20261104.py')
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
OUT=BASE/'analysis/N1_p17_validation_20261104'
OLD=BASE/'analysis/validation_20261104'
TARGET='N1_R85_V30_p17'
REFERENCE='R85_V35_p17'
WINDOWS=[('BG1',0),('A1',40),('A2',60),('BG2',82),('B1',122),('B2',142),('REC',164)]


def rms(x): return float(np.sqrt(np.mean(np.square(x))))


def window_analysis(d,valid):
    t=d['ident_tick']*.002
    active=valid&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
    freqs=np.arange(1,101)/20
    band=(freqs>=.15)&(freqs<=3)
    off_tone=band&(np.abs(freqs-.55)>1e-8)
    windows=[]
    for label,start in WINDOWS:
        mask=active&(t>=start)&(t<start+20)
        assert mask.sum()>=9900
        c=v.fourier_fit(t[mask],d['rate_rad_s'][mask,None]*180/np.pi)[:,0]
        hf=v.bm.hf_metrics(d,mask)
        windows.append(dict(label=label,start_s=start,samples=int(mask.sum()),
            low_q=rms(abs(c[band]))*np.sqrt(band.sum()/2),
            off_tone_q=float(np.sqrt(np.sum(abs(c[off_tone])**2)/2)),
            q_tone_peak_deg_s=float(abs(c[10])),
            roll_std_deg=float(np.std(d['roll_rad'][mask])*180/np.pi),
            iq_rms_A=rms(d['iq_ma'][mask]*.001),torque_rms_nm=rms(d['torque_cmd_nm'][mask]),
            hf20_30=hf['bands']['20-30']['rms']['rate_rad_s'],
            hf20_200=hf['bands']['20-200']['rms']['rate_rad_s'],
            hf50_200=hf['bands']['50-200']['rms']['rate_rad_s'],
            mean_rpm=float(np.mean(d['wheel_rpm'][mask])),
            mean_roll_deg=float(np.mean(d['roll_rad'][mask])*180/np.pi),
            q_spectrum_peak_deg_s=abs(c).tolist()))
    grouped={}
    for name,labels in [('tone_steady',['A1','A2','B1','B2']),('background',['BG1','BG2','REC'])]:
        ws=[w for w in windows if w['label'] in labels]
        grouped[name]={k:float(np.sqrt(np.mean([w[k]**2 for w in ws]))) for k in
            ['low_q','off_tone_q','roll_std_deg','iq_rms_A','torque_rms_nm','hf20_30','hf20_200','hf50_200']}
        grouped[name]['mean_rpm']=float(np.mean([w['mean_rpm'] for w in ws]))
    grouped['tone_over_background']={k:grouped['tone_steady'][k]/grouped['background'][k] for k in grouped['tone_steady'] if k!='mean_rpm'}
    hf=[]
    for start in range(0,180,5):
        m=active&(t>=start)&(t<start+5)
        metrics=v.bm.hf_metrics(d,m)
        hf.append(dict(start_s=start,rms_deg_s=metrics['bands']['20-200']['rms']['rate_rad_s'],
            mean_rpm=float(np.mean(d['wheel_rpm'][m]))))
    return dict(windows=windows,grouped=grouped,high5s=hf,
        active_mean_rpm=float(np.mean(d['wheel_rpm'][active])),
        active_mean_vbus_V=float(np.mean(d['vbus_mv'][active])*.001),
        active_peak_rpm=float(np.max(abs(d['wheel_rpm'][active]))),
        active_peak_base_nm=float(np.max(abs(d['base_nm'][active]))),
        active_peak_q_deg_s=float(np.max(abs(d['rate_rad_s'][active]))*180/np.pi))


def shadow_replay(d,valid,tbal,tuning):
    """DYN K100: full K/R/W changes, exact previous-tick wheel alignment."""
    ids=np.flatnonzero(valid)
    parts=np.split(ids,np.flatnonzero((np.diff(d['tick'][ids])!=1)|(np.diff(ids)!=1))+1)
    cutoff=1000*np.tan(np.pi*1.5/500)
    b=cutoff/(1000+cutoff);a=(1000-cutoff)/(1000+cutoff)
    state=np.zeros(len(tbal));keep=np.zeros(len(tbal),dtype=bool)
    for part in parts:
        if not len(part): continue
        y=xprev=d['rate_filtered_rad_s'][part[0]]
        for idx in part:
            x=d['rate_filtered_rad_s'][idx];y=b*(x+xprev)+a*y
            state[idx]=y;xprev=x
        keep[part[500:]]=True
    omega=np.r_[0,d['wheel_rpm'][:-1]]*np.pi/30+d['rate_rad_s']
    aligned=valid&np.r_[False,(np.diff(d['tick'])==1)&valid[:-1]]
    K=tuning['rate_kp']*tuning['roll_kp'];W=K*tuning['speed_kp']
    original=K*(d['roll_rad']-tuning['upright_rad'])+tuning['rate_kp']*d['rate_filtered_rad_s']+W*omega
    assert np.max(abs(original[aligned]-d['base_nm'][aligned]))<2e-7
    shadow=100*(d['roll_rad']-tuning['upright_rad'])+8*d['rate_filtered_rad_s']+2.5*state+.0036414*omega+d['applied_nm']
    injection=bool(np.any(d['applied_nm']!=0))
    if injection:
        ti=d['ident_tick']*.002
        masks=[('tone_steady',valid&(d['run_id']>0)&(((ti>=40)&(ti<80))|((ti>=122)&(ti<162)))),
               ('background',valid&(d['run_id']>0)&(((ti>=0)&(ti<20))|((ti>=82)&(ti<102))|((ti>=164)&(ti<184))))]
    else:
        masks=[('baseline20_140',valid&(tbal>=20)&(tbal<140)),('baseline20_200',valid&(tbal>=20)&(tbal<200))]
    rows=[]
    for label,mask in masks:
        m=mask&keep&aligned;actual=d['torque_cmd_nm'][m];candidate=shadow[m]
        sd=dict(d);sd['torque_cmd_nm']=shadow
        ha=v.bm.hf_metrics(d,m);hs=v.bm.hf_metrics(sd,m)
        rows.append(dict(window=label,coverage=float(m.sum()/mask.sum()),samples=int(m.sum()),
            actual_rms_nm=rms(actual),shadow_rms_nm=rms(candidate),rms_ratio=rms(candidate)/rms(actual),
            increment_rms_nm=rms(candidate-actual),increment_mean_nm=float(np.mean(candidate-actual)),
            increment_peak_nm=float(np.max(abs(candidate-actual))),
            shadow_peak_nm=float(np.max(abs(candidate))),actual_peak_nm=float(np.max(abs(actual))),
            above08_samples=int(np.sum(abs(candidate)>=.8)),above16_samples=int(np.sum(abs(candidate)>=1.6)),
            hf20_30_torque_ratio=hs['bands']['20-30']['rms']['torque_cmd_nm']/ha['bands']['20-30']['rms']['torque_cmd_nm']))
    return dict(K=100,W=.0036414,Rhigh=8,Rlow=10.5,shelf_hz=1.5,a=a,b=b,
        reset_after_gaps=True,warmup_s=1,remaining_state_error_factor=a**500,windows=rows,
        scope='Observed-trajectory arithmetic, not a new closed-loop trajectory or prediction of measured current.')


def main(rebuild=False):
    OUT.mkdir(parents=True,exist_ok=True)
    if rebuild:
        v.analyze_phase(BASE/'raw'/f'{TARGET}.csv',OUT/'phase')
        (OUT/'filter').mkdir(exist_ok=True)
        fa=v.analyze_filter(BASE/'raw'/f'{TARGET}.csv',OUT/'filter')
        (OUT/'filter/filter_summary.json').write_text(json.dumps({'records':[fa]},indent=2),encoding='utf-8')
    nr=v.read(OUT/'phase'/f'{TARGET}_blocks.json')
    br=v.read(OLD/'phase'/f'{REFERENCE}_blocks.json')
    frozen=v.read(OLD/'results.json')
    prediction=next(c for c in frozen['updated_conditional_predictions'] if c['name']=='N1_R85_V30')
    local=v.read(OLD/'local_update.json')
    candidate=next(c for c in local['dyn1_K_candidates'] if c['K']==100)
    cn=dict(K=candidate['K'],R=8.,Rlow=10.5,shelf_hz=1.5,V=candidate['static_speed_P'])
    s=2j*np.pi*.55;lag=np.exp(-s*.002)
    records={};datasets={};proxies={};shadows={}
    for name,r in [(REFERENCE,br),(TARGET,nr)]:
        a,d,t,valid=v.audit(BASE/'raw'/f'{name}.csv')
        records[name]=dict(audit=a,**window_analysis(d,valid))
        datasets[name]=(d,t,valid)
        proxies[name]=v.plant_proxies(r)
        shadows[name]=shadow_replay(d,valid,t,a['tuning'])
    q,t,w,u=v.channels(br);qp,tp,wp,up=v.channels(br,True)
    nq,nt,nw,nu=v.channels(nr);nqp,ntp,nwp,nup=v.channels(nr,True)
    deltaW=104.04*(30e-6-35e-6)
    pred=q/(1-deltaW*(lag*(w-q)+q))
    predp=qp/(1-deltaW*(lag*(wp-qp)+qp))
    assert np.allclose(v.span(abs(predp/qp)),prediction['ratio_new_B_period_span'],rtol=1e-10)
    measured=nq/q
    leave_out=[np.mean(np.delete(nqp,i))/q for i in range(4)]
    comparison=dict(measured_ratio=v.pack(measured),predicted_ratio=v.pack(pred/q),
        observed_q_gain=abs(nq)*180/np.pi,reference_q_gain=abs(q)*180/np.pi,
        predicted_q_gain=abs(pred)*180/np.pi,
        error_to_mean_prediction=v.pack(nq/pred),complex_prediction_error=float(abs(nq/pred-1)),
        period_gain_ratio_to_B_mean=abs(nqp/q).tolist(),
        leave_one_period_out_gain_ratio_span=v.span(abs(np.array(leave_out))),
        all_period_pair_gain_ratio_span=v.span(abs(nqp[:,None]/qp[None,:])),
        root_mean_square_period_gain_ratio=float(rms(abs(nqp))/rms(abs(qp))),
        magnitude_mean_period_gain_ratio=float(np.mean(abs(nqp))/np.mean(abs(qp))),
        group_ratios={p:v.pack(complex(nr['fourier']['rate_rad_s']['by_phase'][p]['h_real'],nr['fourier']['rate_rad_s']['by_phase'][p]['h_imag'])/
                         complex(br['fourier']['rate_rad_s']['by_phase'][p]['h_real'],br['fourier']['rate_rad_s']['by_phase'][p]['h_imag'])) for p in ['A','B']},
        decision='Weak improvement: frozen 0.93..0.95 interval; nominal prediction not met; N1 not promoted.',
        opposite_run_bias_to_reverse_mean_ratio=float((1-abs(measured))/(1+abs(measured))))
    pool=np.load(v.ROOT/'docs/research/model_ensemble_20261102/model_members.npz')['relaxed']
    cb=dict(K=104.04,R=8.5,V=35e-6);c_n1=dict(K=104.04,R=8.5,V=30e-6)
    eb=abs(v.design.response(pool,[.55],cb)['q'][:,0]/q-1)
    en=abs(v.design.response(pool,[.55],c_n1)['q'][:,0]/nq-1)
    joint_indices=np.flatnonzero((eb<=.2)&(en<=.2))
    np.savez(OUT/'local_compatibility.npz',original_pool_indices=joint_indices,
        members=pool[joint_indices],B_errors_full_pool=eb,N1_errors_full_pool=en,
        complex_error_threshold=.2,frequency_hz=.55)
    dyn=[]
    for r,c0 in [(br,cb),(nr,c_n1)]:
        a,b,c,uu=v.channels(r,True);used=lag*(c-a)+a
        den=1-(cn['K']-c0['K'])*b-(v.design.cf(cn,s)-v.design.cf(c0,s))*a-(cn['K']*cn['V']-c0['K']*c0['V'])*used
        denB=1-(cb['K']*cb['V']-c0['K']*c0['V'])*used
        ddyn=a/den;hB=a/denB
        dyn.append(dict(source=r['name'],absolute_gain_span=v.span(abs(ddyn)*180/np.pi),
            ratio_to_same_plant_B_span=v.span(abs(ddyn/hB)),
            B_reference='measured B' if r['name']==REFERENCE else 'B inferred from N1; not an extra B measurement'))
    a,d,t,valid=v.audit(BASE/'raw/N1_R85_V30.csv')
    shadows['N1_R85_V30_baseline']=shadow_replay(d,valid,t,a['tuning'])
    d,tbal,valid=datasets[TARGET];ti=d['ident_tick']*.002
    mask=valid&(ti>=122)&(ti<142)&(d['run_id']>0)
    i=np.flatnonzero(mask)[np.argmax(abs(d['torque_cmd_nm'][mask]))]
    event=dict(time_s=float(ti[i]),total_command_nm=float(d['torque_cmd_nm'][i]),
        applied_nm=float(d['applied_nm'][i]),raw_q_deg_s=float(d['rate_rad_s'][i]*180/np.pi),
        roll_deg=float(d['roll_rad'][i]*180/np.pi),rpm=float(d['wheel_rpm'][i]),
        ident_phase=int(d['ident_phase'][i]),reason=int(d['ident_reason'][i]),faults=int(d['faults'][i]),
        note='Largest command in period B1, retained in every primary result; no user contact.')
    fa=v.read(OUT/'filter/filter_summary.json')['records'][0]
    out=dict(operator_confirmation='User confirmed no contact after Enter and unchanged mechanical, motor and IMU configuration.',
        frozen_prediction=prediction,frozen_source_sha256=hashlib.sha256((OLD/'results.json').read_bytes()).hexdigest(),
        records=records,new_phase_summary=nr['fourier']['rate_rad_s'],comparison=comparison,
        channel_proxies=proxies,body_change_N1_over_B=v.pack((nq/nu)/(q/u)),wheel_change_N1_over_B=v.pack((nw/nu)/(w/u)),
        model_screen={str(e):dict(B=int(np.sum(eb<=e)),N1=int(np.sum(en<=e)),both=int(np.sum((eb<=e)&(en<=e)))) for e in [.1,.2,.3,.4]},
        local_20pct_compatible_model_indices=joint_indices.tolist(),
        dynamic_K100_conditional_predictions=dyn,dynamic_K100_shadow=shadows,
        event_in_steady_period=event,filter_recurrence_error=fa['filter_recurrence_max_error_rad_s'],
        interpretation=['All periods retained; leave-one-out values are sensitivity diagnostics, not independent trials or confidence intervals.',
            'Window RMS comparisons within injection records are not replacements for the frozen baseline comparison.',
            'Model/feedback predictions are command-equivalent local estimates; no physical COM inferred.',
            'DYN K100 has zero vehicle trials; shadow torque does not predict new motion.',
            'No further repetition of this static N1 branch required before structural-controller work.'])
    (OUT/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf-8')
    fig,axes=plt.subplots(3,2,figsize=(13,11),layout='constrained')
    x=np.arange(4)
    for color,r in [('C0',br),('C1',nr)]:
        p=v.h(r,'rate_rad_s',True);label='B: speedP35' if r['name']==REFERENCE else 'N1: speedP30'
        axes[0,0].plot(x,abs(p),'o-',color=color,label=label)
        phase=np.angle(p,deg=True);phase=np.where(phase>0,phase-360,phase)
        axes[0,1].plot(x,phase,'o-',color=color,label=label)
        rec=records[r['name']];xx=np.arange(len(WINDOWS))
        axes[1,0].plot(xx,[w['low_q'] for w in rec['windows']],'o-',color=color,label=label)
        axes[1,1].plot(xx,[w['iq_rms_A'] for w in rec['windows']],'o-',color=color,label=label)
        axes[2,0].plot([w['start_s']+2.5 for w in rec['high5s']],[w['rms_deg_s'] for w in rec['high5s']],'.-',color=color,label=label)
        axes[2,1].plot([w['start_s']+2.5 for w in rec['high5s']],[w['mean_rpm'] for w in rec['high5s']],'.-',color=color,label=label)
    axes[0,0].axhspan(*prediction['absolute_q_gain_period_span'],color='gray',alpha=.2,label='Frozen N1 prediction')
    axes[0,0].set(title='0.55 Hz response: all periods retained',ylabel='q / injection ((deg/s)/Nm)')
    axes[0,1].set(title='Unwrapped response phase',ylabel='deg')
    axes[1,0].set(title='Low-frequency motion in fixed 20 s windows',ylabel='0.15-3 Hz q RMS (deg/s)')
    axes[1,1].set(title='Measured current in the same windows',ylabel='Iq RMS (A)')
    axes[2,0].set(title='High-frequency motion',ylabel='20-200 Hz q RMS (deg/s)',xlabel='Identification time (s)')
    axes[2,1].set(title='Wheel operating point',ylabel='rpm',xlabel='Identification time (s)')
    for ax in axes[0]:ax.set_xticks(x,['A1','A2','B1','B2'])
    for ax in axes[1]:ax.set_xticks(np.arange(len(WINDOWS)),[w[0] for w in WINDOWS])
    for ax in axes[2]:
        for start in [20,102]:ax.axvspan(start,start+62,color='green',alpha=.07)
        ax.axvline(event['time_s'],color='black',ls=':',alpha=.5)
    for ax in axes.flat:ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(comparison=comparison,proxies=proxies,model_screen=out['model_screen'],
        event=event,dynamic_predictions=dyn,grouped={k:r['grouped'] for k,r in records.items()},
        windows={k:[{kk:vv for kk,vv in w.items() if kk!='q_spectrum_peak_deg_s'} for w in r['windows']] for k,r in records.items()},
        shadows=shadows),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--rebuild-inputs',action='store_true')
    main(parser.parse_args().rebuild_inputs)
