"""Angle increments versus gyro integrals without excluding holds or weak motion.

Only complete contiguous windows are used; sample gaps are never interpolated.
OLS slopes are channel-consistency diagnostics, not sensor truth calibration.
"""
from analyze import *
from audit import io, load


def diagnostics(d,mask,length):
    ids=np.flatnonzero(mask)
    cuts=(np.diff(d['tick'][ids])!=1)|(np.diff(ids)!=1)
    parts=np.split(ids,np.flatnonzero(cuts)+1)
    observed=[];integrated=[];held_samples=0;holds=[]
    N=int(round(length/.002))
    for part in parts:
        for idx in np.split(part,np.flatnonzero(np.diff(d['roll_rad'][part])!=0)+1):
            if len(idx)>=50:
                held_samples+=len(idx);holds.append(len(idx)*.002)
        for start in range(0,len(part)-N,N):
            ix=part[start:start+N+1]
            delta=d['roll_rad'][ix[-1]]-d['roll_rad'][ix[0]]
            integral=float(np.trapezoid(d['rate_rad_s'][ix],dx=.002))
            observed.append(delta);integrated.append(integral)
    x=np.array(integrated);y=np.array(observed)
    if len(x)<3 or np.var(x)==0:return None
    xx=x-x.mean();yy=y-y.mean()
    beta=float(xx@yy/(xx@xx));bias=float((y-x).mean()/length)
    return dict(window_seconds=length,windows=len(x),slope=beta,
        integral_rms_deg=float(np.sqrt(np.mean(xx*xx))*180/np.pi),
        angle_increment_rms_deg=float(np.sqrt(np.mean(yy*yy))*180/np.pi),
        discrepancy_rms_deg=float(np.sqrt(np.mean((yy-xx)**2))*180/np.pi),
        correlation=float(np.corrcoef(x,y)[0,1]),mean_discrepancy_rate_deg_s=bias*180/np.pi,
        holds_at_least_100ms=len(holds),held_fraction=float(held_samples/len(ids)),
        longest_hold_s=max(holds,default=0.))


def main():
    rr=read_records();audits=json.loads((PARENT/'raw_audit.json').read_text())
    lookup={Path(v['source']).parent.parent.name+'/'+Path(v['source']).stem:v for v in audits}
    output=[]
    for name,r in rr.items():
        if not ('three_tone/' in name or '2026-11-2_rate_filter/' in name or 'phase_blocks/' in name):continue
        src=lookup[name];path=ROOT/src['source']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==src['csv_sha256']
        lines=path.read_text(encoding='utf-8-sig').splitlines()
        header=next(x for x in lines if x.startswith('tick,')).split(',')
        data=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',')
        d=dict(zip(header,data.T));t=d['ident_tick']*.002
        valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)&(d['run_id']>0)
        mask=np.zeros(len(data),dtype=bool)
        for w in r['windows']:
            if w['label']!='background':mask|=(t>=w['start'])&(t<w['start']+20)
        mask&=valid
        row=dict(record=name,diagnostics=[diagnostics(d,mask,L) for L in [.1,.5,1.]],
                 measurement_units='recorded roll and raw gyro, no independent reference instrument')
        output.append(row)
        print(name,[(v['window_seconds'],round(v['slope'],4),round(v['discrepancy_rms_deg'],5),round(v['held_fraction'],3)) for v in row['diagnostics']],flush=True)
    path=ROOT/'experiments/2026-11-1_imu_check/raw/manual_tilt_001.csv'
    _,d,_,_,meta=load(path)
    first=np.flatnonzero(np.diff(d['roll_rad'])!=0)[0]+1
    moving=np.arange(len(d['tick']))>=first
    stopped=dict(source=meta['source'],csv_sha256=meta['csv_sha256'],bin_sha256=meta['bin_sha256'],
        bin_csv_equal=meta['bin_csv_equal'],all_mode_stop=bool(np.all(d['mode']==0)),
        first_angle_change_tick=float(d['tick'][first]),
        all_windows=[diagnostics(d,np.ones(len(moving),dtype=bool),L) for L in [.1,.5,1.]],
        after_first_angle_change=[diagnostics(d,moving,L) for L in [.1,.5,1.]])
    save('kinematic_statistics.json',dict(records=output,manual_tilt_reference=stopped,
        caveat='All contiguous windows retained, including angle holds and weak movement. Intercept removed independently for each full record when computing RMS. OLS slopes contain errors-in-variables bias; observed disagreement does not identify which sensor is wrong. Manual tilt is different amplitude and motor state.'))
    print('MANUAL',json.dumps(pack(stopped)),flush=True)


if __name__=='__main__':main()
