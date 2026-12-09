"""Separate recorded wheel hold age and control-time alignment from dynamics.

motor_age_ms refers to MCU receipt, not the encoder's acquisition instant.
Retiming therefore removes recorded holding only, not unobserved FOC filtering.
"""
from evaluate import read_records
from audit import *


def main():
    rr=read_records()
    audits=json.loads((OUT/'raw_audit.json').read_text())
    raw_by_name={Path(v['source']).parent.parent.name+'/'+Path(v['source']).stem:v for v in audits}
    points=get_points(rr)
    timing=[];corrected=[];seen={}
    for name,r in rr.items():
        if not ('2026-11-2_rate_filter/' in name or 'phase_blocks/' in name):continue
        src=raw_by_name[name]
        path=ROOT/src['source']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==src['csv_sha256']
        lines=path.read_text(encoding='utf-8-sig').splitlines()
        header=next(x for x in lines if x.startswith('tick,')).split(',')
        a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
        d=dict(zip(header,a.T));t=d['ident_tick']*.002
        good=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['run_id']>0)&np.isin(d['ident_phase'],[2,3,4])
        contiguous=np.r_[False,np.diff(d['tick'])==1]&good&np.r_[False,good[:-1]]
        prev=np.r_[d['wheel_rpm'][0],d['wheel_rpm'][:-1]]
        sp=r['tuning']['speed_kp'];up=r['tuning']['upright_rad']
        same=up-sp*(d['wheel_rpm']*np.pi/30+d['rate_rad_s'])
        lag=up-sp*(prev*np.pi/30+d['rate_rad_s'])
        err0=d['roll_ref_rad'][contiguous]-same[contiguous]
        err1=d['roll_ref_rad'][contiguous]-lag[contiguous]
        receipt=d['ms']-d['motor_age_ms']
        distinct=np.r_[True,np.diff(receipt)!=0]
        recv_t=t-d['motor_age_ms']*.001
        period_hp=[];per=[]
        for w in r['windows']:
            if w['label']=='background':continue
            lo=w['start'];hi=lo+20
            m=good&distinct&(recv_t>=lo)&(recv_t<hi)
            cf=harmonic(recv_t[m],(d['wheel_rpm'][m]*np.pi/30)[:,None])[:,0]
            ix=np.rint(r['frequencies']*20).astype(int)-1
            h=w['H'].copy()
            h[:,3]=(cf[ix]+w['coef'][:,1])/w['coef'][:,0]
            period_hp.append(h)
            per.append(dict(start=lo,distinct_samples=int(m.sum()),
                            receipt_intervals_ms=np.quantile(np.diff(receipt[m]),[0,.5,.95,1])))
        hh=np.array(period_hp)
        for i,f in enumerate(r['frequencies']):
            h=hh[:,i,:]
            corrected.append(dict(record=name,f=f,H=h.mean(0),period_H=h,rms=np.sqrt(np.mean(abs(h)**2,axis=0))))
        timing.append(dict(record=name,hold_age_ms=np.quantile(d['motor_age_ms'][good],[0,.5,.95,1]),
            hold_age_mean_ms=float(d['motor_age_ms'][good].mean()),
            current_wheel_reference_error=dict(max=float(abs(err0).max()),rms=float(np.sqrt(np.mean(err0**2)))),
            previous_wheel_reference_error=dict(max=float(abs(err1).max()),rms=float(np.sqrt(np.mean(err1**2)))),periods=per))
    raw_train=[p for p in points if '2026-11-2_rate_filter/' in p['record'] and p['f']<=2.2]
    new_train=[p for p in corrected if '2026-11-2_rate_filter/' in p['record'] and p['f']<=2.2]
    old=fit_model(raw_train,'wheel');new=fit_model(new_train,'wheel')
    names=sorted({p['record'] for p in raw_train})
    params=[];diff=[]
    for _ in range(800):
        choose=RNG.choice(names,len(names),replace=True)
        a=fit_model([p for n in choose for p in raw_train if p['record']==n],'wheel',initial=old['parameters'])['parameters']
        b=fit_model([p for n in choose for p in new_train if p['record']==n],'wheel',initial=new['parameters'])['parameters']
        params.append(b);diff.append(a-b)
    result=dict(records=timing,original_wheel_fit=old,receipt_timed_wheel_fit=new,
        receipt_timed_bootstrap95=np.quantile(params,[.025,.975],axis=0),
        original_minus_receipt_timed_bootstrap95=np.quantile(diff,[.025,.975],axis=0),
        caveats=['Receipt timestamps have millisecond quantization; they are not encoder sampling timestamps.',
                 'The retimed channel is a different output definition. Actual feedback still uses held, previous-tick relative wheel speed plus current raw gyro.',
                 'Body gyro and total command remain on control timestamps. No interpolation or differentiation.',
                 '800 paired whole-record bootstrap resamples of 6 LP8 runs; conditional on structure/exchangeable runs.'])
    write('timing_statistics.json',result)
    print(json.dumps(pack(dict(original=old['parameters'],retimed=new['parameters'],
        retimed_ci=result['receipt_timed_bootstrap95'],difference_ci=result['original_minus_receipt_timed_bootstrap95'],
        current_error_range=[min(v['current_wheel_reference_error']['max'] for v in timing),max(v['current_wheel_reference_error']['max'] for v in timing)],
        prev_error_max=max(v['previous_wheel_reference_error']['max'] for v in timing),
        ages=[v['hold_age_mean_ms'] for v in timing]))),flush=True)


if __name__=='__main__':main()
