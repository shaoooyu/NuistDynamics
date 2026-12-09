"""Further raw-derived tests: controller transport, operating point, current.

Reuses the audited Fourier coefficients, not any historical fitted parameters.
Run after ../audit.py. Statistical units are complete experimental records.
"""
from pathlib import Path
import sys, json, hashlib, itertools
HERE=Path(__file__).resolve().parent
PARENT=HERE.parent
sys.path.insert(0,str(PARENT))
from audit import np, stats, optimize, plt, ROOT, pack, get_points, fields
from evaluate import read_records

RNG=np.random.default_rng(20261104)


def save(name,obj):
    (HERE/name).write_text(json.dumps(pack(obj),indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')


def feedback(record,f):
    """Coefficients multiplying [q,theta,Omega_csv]; exact wheel tick delay."""
    tu=record['tuning'];fm=record['rate_filter'];s=2j*np.pi*f;z=np.exp(-.002*s)
    filt=float(fm['b'])*(1+z)/(1-float(fm['a'])*z) if fm.get('mode')=='2' else 1
    K=tu['rate_kp']*tu['roll_kp'];W=K*tu['speed_kp']
    return np.array([tu['rate_kp']*filt+W*(1-z),K,W*z])


def transport(h,cold,cnew):
    return h/(1-np.sum((cnew-cold)*h,axis=-1))[...,None]


def ci(x):
    x=np.asarray(x);n=len(x);m=float(x.mean());se=float(x.std(ddof=1)/np.sqrt(n))
    delta=stats.t.ppf(.975,n-1)*se
    return dict(mean=m,n=n,sd=float(x.std(ddof=1)),ci95=[m-delta,m+delta])


def welch_difference(a,b):
    a=np.asarray(a);b=np.asarray(b)
    va=np.var(a,ddof=1)/len(a);vb=np.var(b,ddof=1)/len(b)
    df=(va+vb)**2/(va*va/(len(a)-1)+vb*vb/(len(b)-1))
    mean=float(a.mean()-b.mean());se=np.sqrt(va+vb);delta=stats.t.ppf(.975,df)*se
    return dict(difference=mean,ci95=[mean-delta,mean+delta],df=float(df),
        p=float(2*stats.t.sf(abs(mean/se),df)))


def regression(x,y):
    x=np.asarray(x);y=np.asarray(y)
    X=np.column_stack([np.ones(len(x)),x]);b=np.linalg.lstsq(X,y,rcond=None)[0]
    e=y-X@b;df=len(x)-2
    se=np.sqrt(np.diag(np.linalg.inv(X.T@X))*np.sum(e*e)/df)
    loo=[]
    for i in range(len(x)):
        ix=np.arange(len(x))!=i
        bb=np.linalg.lstsq(X[ix],y[ix],rcond=None)[0]
        loo.append(y[i]-X[i]@bb)
    return dict(coefficients=b,standard_errors=se,
        ci95=np.array([b-stats.t.ppf(.975,df)*se,b+stats.t.ppf(.975,df)*se]),
        slope_p=float(2*stats.t.sf(abs(b[1]/se[1]),df)),
        in_sample_rmse=float(np.sqrt(np.mean(e*e))),leave_record_out_rmse=float(np.sqrt(np.mean(np.array(loo)**2))),
        r_squared=float(1-np.sum(e*e)/np.sum((y-y.mean())**2)))


def main():
    rr=read_records();points=get_points(rr)
    raw=json.loads((PARENT/'raw_audit.json').read_text())
    # Check that the derived input is still anchored to exactly the same raw CSVs.
    for a in raw:
        assert hashlib.sha256((ROOT/a['source']).read_bytes()).hexdigest()==a['csv_sha256']
    manifest=dict(harmonics_sha256=hashlib.sha256((PARENT/'harmonics.json').read_bytes()).hexdigest(),
        raw_csv_hashes_checked=len(raw))
    save('input_manifest.json',manifest)
    groups={
        'raw_A':[n for n,r in rr.items() if 'three_tone/' in n and r['tuning']['rate_kp']==9],
        'raw_B':[n for n,r in rr.items() if 'three_tone/' in n and r['tuning']['rate_kp']==9.5],
        'LP8_multisine':[n for n in rr if '2026-11-2_rate_filter/' in n],
        'LP8_three_tone':[n for n,r in rr.items() if '2026-11-2_rate_filter/' in n and r['profile'] in [11,12]],
        'LP8_phase_blocks':[n for n in rr if 'phase_blocks/' in n]}
    results=[]
    for f in [.55,.7,3.]:
        a=[p for p in points if p['record'] in groups['raw_A'] and p['f']==f]
        cold=feedback(rr[a[0]['record']],f)
        ha=np.array([transport(p['H'][[1,2,3]],feedback(rr[p['record']],f),cold) for p in a])
        amean=ha.mean(0)
        for group in ['raw_B','LP8_three_tone','LP8_multisine','LP8_phase_blocks']:
            bb=[p for p in points if p['record'] in groups[group] and p['f']==f]
            if not bb:continue
            cb=np.array([feedback(rr[p['record']],f) for p in bb])
            hb=np.array([p['H'][[1,2,3]] for p in bb])
            pred=np.mean([transport(amean,cold,c) for c in cb],axis=0)
            obs=hb.mean(0)
            ai=RNG.integers(0,len(a),(30000,len(a)))
            bi=RNG.integers(0,len(bb),(30000,len(bb)))
            ba=ha[ai].mean(1);bo=hb[bi].mean(1)
            bp=transport(ba[:,None,:],cold,cb[bi]).mean(1)
            ratio=abs(bo[:,0]/bp[:,0])
            phase=np.angle(bo[:,0]/bp[:,0],deg=True)
            error=bo[:,0]/bp[:,0]-1
            observed_change=abs(bo[:,0]/ba[:,0])
            predicted_change=abs(bp[:,0]/ba[:,0])
            row=dict(frequency=f,target_group=group,source_records=[p['record'] for p in a],
                target_records=[p['record'] for p in bb],
                source_Hq=amean[0],predicted_Hq=pred[0],observed_Hq=obs[0],
                predicted_change_ratio=float(abs(pred[0]/amean[0])),
                observed_change_ratio=float(abs(obs[0]/amean[0])),
                observed_over_predicted_gain=float(abs(obs[0]/pred[0])),
                phase_error_deg=float(np.angle(obs[0]/pred[0],deg=True)),
                relative_complex_error=float(abs(obs[0]/pred[0]-1)),
                bootstrap95=dict(observed_over_predicted_gain=np.quantile(ratio,[.025,.975]),
                    phase_error_deg=np.quantile(phase,[.025,.975]),
                    observed_change_ratio=np.quantile(observed_change,[.025,.975]),
                    predicted_change_ratio=np.quantile(predicted_change,[.025,.975])),
                simultaneous95_bootstrap_rectangle=dict(real=np.quantile(error.real,[.0125,.9875]),imag=np.quantile(error.imag,[.0125,.9875])),
                source_record_consistency=float(abs(amean[0])**2/np.mean(abs(ha[:,0])**2)),
                target_record_consistency=float(abs(obs[0])**2/np.mean(abs(hb[:,0])**2)))
            results.append(row)
    save('controller_transport.json',dict(groups=groups,results=results,
        method='Hnew=Hold/(1-(Cnew-Cold)*Hold); all q/theta/absolute-speed channels. Raw-A records normalized to one reference feedback. 30000 whole-record bootstrap draws, source and target independently resampled. No fitted physical plant.',
        caveat='Conditional on fixed LTI object and stable measured closed loops. Bootstrap assumes exchangeable recordings within a group, with only 2-6 target recordings. The rectangle is percentile-bootstrap with Bonferroni marginal bounds, not exact small-sample coverage. Groups differ in chronology and sometimes waveform/operating point.'))

    same=[p for p in points if p['f']==.55 and ('2026-11-2_rate_filter/' in p['record'] or 'phase_blocks/' in p['record'])]
    rows=[];within=[]
    s=2j*np.pi*.55
    for p in same:
        r=rr[p['record']];ws=[w for w in r['windows'] if w['label']!='background']
        rpm=np.array([w['mean_wheel_rpm'] for w in ws])
        hp=p['period_H'];q=hp[:,1];u=hp[:,4]
        C=s*p['H'][4]/p['H'][1];M=s*p['H'][2]/p['H'][1]
        path=ROOT/'experiments'/p['record'].split('/')[0]/'raw'/(p['record'].split('/')[1]+'.csv')
        header=[]
        with path.open(encoding='utf-8-sig') as handle:
            for _,line in zip(range(12),handle):header.append(line.strip())
        motor=fields(header,'# motor_config ');a_per_nm=float(motor['iq_ma_per_nm'])/1000
        A=p['H'][5]/(a_per_nm*p['H'][4])
        CI=s*p['H'][5]/(a_per_nm*p['H'][1])
        row=dict(record=p['record'],profile=r['profile'],mean_rpm=float(rpm.mean()),
            rpm_range=[float(rpm.min()),float(rpm.max())],C=C,theta_gyro_relation=M,
            current_command_ratio=A,C_from_current=CI,
            q_input_consistency=float(abs(q.mean())**2/np.mean(abs(q)**2)),
            period_C=s*u/q,period_rpm=rpm)
        rows.append(row)
        # Project out each record's complex intercept in the injection moment.
        scale=np.sqrt(np.mean(abs(q)**2));z=q/scale;v=s*u/scale;x=(rpm-rpm.mean())/100
        zx=z*x
        xx=zx-z*np.vdot(z,zx)/np.vdot(z,z)
        yy=v-z*np.vdot(z,v)/np.vdot(z,z)
        within.append(dict(record=p['record'],numerator=np.vdot(xx,yy),denominator=float(np.vdot(xx,xx).real)))
    x=np.array([r['mean_rpm']/100 for r in rows]);y=np.array([r['C'].real for r in rows])
    between=regression(x,y)
    num=np.array([v['numerator'] for v in within]);den=np.array([v['denominator'] for v in within])
    draw=RNG.integers(0,len(rows),(30000,len(rows)))
    wboot=num[draw].sum(1)/den[draw].sum(1)
    within_fit=dict(slope_per_100rpm=num.sum()/den.sum(),
        bootstrap95_real=np.quantile(wboot.real,[.025,.975]),bootstrap95_imag=np.quantile(wboot.imag,[.025,.975]),
        record_contributions=within)
    old=np.array([r['profile']<17 for r in rows]);new=~old
    pred=regression(x[old],y[old])
    pred_new=pred['coefficients'][0]+pred['coefficients'][1]*x[new]
    between['older_six_fit']=pred;between['heldout_new_C']=y[new];between['heldout_predictions']=pred_new
    # Real C versus angle/gyro relation is diagnostic, not a causal regression.
    angle_reg=regression(np.array([r['theta_gyro_relation'].real for r in rows]),y)
    aa=np.array([r['current_command_ratio'] for r in rows])
    cc=np.array([r['C_from_current'] for r in rows])
    io=RNG.integers(0,sum(old),(30000,sum(old)));inew=RNG.integers(0,sum(new),(30000,sum(new)))
    anew=aa[new][inew].mean(1);aold=aa[old][io].mean(1)
    cnew=cc[new][inew].real.mean(1);cold=cc[old][io].real.mean(1)
    act=dict(per_record_gain_range=[float(abs(aa).min()),float(abs(aa).max())],
        new_old_tracking_gain_ratio=float(abs(aa[new].mean()/aa[old].mean())),
        new_old_tracking_gain_bootstrap95=np.quantile(abs(anew/aold),[.025,.975]),
        current_based_new_minus_old_C=float(cc[new].real.mean()-cc[old].real.mean()),
        current_based_new_minus_old_bootstrap95=np.quantile(cnew-cold,[.025,.975]))
    log_welch=welch_difference(np.log(abs(aa[new])),np.log(abs(aa[old])))
    act['tracking_gain_ratio_Welch95']=np.exp(log_welch['ci95'])
    act['tracking_gain_log_Welch']=log_welch
    act['current_based_C_Welch']=welch_difference(cc[new].real,cc[old].real)
    save('operating_point.json',dict(records=rows,between_record_regression=between,
        within_record_moment_regression=within_fit,angle_relation_regression=angle_reg,current_tracking=act,
        caveats=['Across-run slope is an association; waveform, time and wheel speed are confounded.',
                 'Within-run slope uses s*Hu=(Cr+beta*(rpm-mean_rpm)/100)*Hq, with separate complex Cr for each run. All periods retained; residuals scaled by record RMS Hq. Bootstrap unit is the entire run.',
                 'Current feedback is an electrical measurement, not independently measured shaft torque. Bootstrap intervals are conditional on 6 earlier and 2 later exchangeable records.']))

    # Fit ratios of inertias using the internal-torque cancellation identity.
    # s*Homega=(G/Jw)*Htheta-(J/Jw)*s*Hq, under ideal measurement kinematics.
    old_train=[p for p in points if '2026-11-2_rate_filter/' in p['record'] and p['f']<=2.2]
    def mechanics(pp):
        X=[];Y=[]
        for p in pp:
            ss=2j*np.pi*p['f'];h=p['H'];scale=abs(ss)*p['rms'][3]
            X.append(np.array([h[2],-ss*h[1]])/scale);Y.append(ss*h[3]/scale)
        X=np.array(X);Y=np.array(Y)
        coef=np.linalg.lstsq(np.vstack([X.real,X.imag]),np.r_[Y.real,Y.imag],rcond=None)[0]
        return coef
    coefficients=mechanics(old_train)
    mech=[]
    for p in points:
        if '2026-11-2_rate_filter/' in p['record'] or 'phase_blocks/' in p['record']:
            ss=2j*np.pi*p['f'];h=p['H']
            pred=coefficients[0]*h[2]-coefficients[1]*ss*h[1]
            obs=ss*h[3]
            mech.append(dict(record=p['record'],f=p['f'],relative_complex_error=float(abs(pred/obs-1))))
    save('mechanics_check.json',dict(model='s*Homega = (G/Jw)*Htheta - (J/Jw)*s*Hq; ideal measured kinematics, torque-independent',
        parameter_names=['G_over_Jw','J_over_Jw'],coefficients=coefficients,validation=mech,
        caveat='Cancellation is valid for physical variables, but recorded variables contain measurement dynamics. This test does not calibrate mechanical inertias.'))

    fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    for r in rows:
        axes[0].plot(r['mean_rpm'],r['C'].real,'o' if r['profile']<17 else 's',color='tab:blue' if r['profile']<17 else 'tab:orange')
        axes[0].annotate(str(r['profile']),(r['mean_rpm'],r['C'].real),xytext=(4,3),textcoords='offset points',fontsize=9)
    grid=np.linspace(x.min()*100,x.max()*100,100)
    axes[0].plot(grid,between['coefficients'][0]+between['coefficients'][1]*grid/100,'k--',label='Between-run fit (association)')
    axes[0].set(xlabel='Mean encoder rpm',ylabel='Re(iw Hu/Hq), nominal Nm/rad',title='0.55 Hz apparent dynamic stiffness');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
    r0=[r for r in results if r['frequency']==.55]
    for i,r in enumerate(r0):
        lo,hi=r['bootstrap95']['observed_over_predicted_gain']
        v=r['observed_over_predicted_gain']
        axes[1].errorbar(i,v,yerr=[[v-lo],[hi-v]],fmt='o',capsize=5)
    axes[1].set_xticks(range(len(r0)),[r['target_group'] for r in r0],rotation=20,ha='right')
    axes[1].axhline(1,color='gray',ls='--');axes[1].set(ylabel='Observed / transported predicted gain',title='Known-controller prediction, 0.55 Hz');axes[1].grid(alpha=.2)
    fig.savefig(HERE/'cross_checks.png',dpi=170);plt.close(fig)
    print('TRANSPORT',json.dumps(pack([dict(target=r['target_group'],f=r['frequency'],prediction=r['predicted_change_ratio'],observed=r['observed_change_ratio'],obs_pred=r['observed_over_predicted_gain'],interval=r['bootstrap95']['observed_over_predicted_gain'],phase=r['phase_error_deg'],phase_ci=r['bootstrap95']['phase_error_deg']) for r in results])),flush=True)
    print('SPEED',json.dumps(pack(dict(between=between,within={k:v for k,v in within_fit.items() if k!='record_contributions'},angle=angle_reg))),flush=True)
    print('CURRENT',json.dumps(pack(act)),flush=True)
    print('MECHANICS',json.dumps(pack(dict(coefficients=coefficients,held=[v for v in mech if 'phase_blocks' in v['record']]))),flush=True)


if __name__=='__main__':main()
