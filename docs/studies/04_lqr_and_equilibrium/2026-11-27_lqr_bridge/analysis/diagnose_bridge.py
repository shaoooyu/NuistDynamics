"""Conditional integral regressions; closed-loop fits are diagnostics, not IV ID."""
import analyze_bridge as b
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares

def fit_windows(d,events,offset=.3,width=.12,source='torque_cmd_nm'):
    t=d['t'];q=d['rate_rad_s'];angle=d['observer_estimate_rad'];w=d['wheel_rpm']*np.pi/30+q
    u=d[source] if source=='torque_cmd_nm' else d[source]/31250
    rows=[]
    for e in events:
        start=e['anchor_s']+offset;end=e['anchor_s']+2.3
        pre=(t>=e['anchor_s']-3)&(t<e['anchor_s']-1)
        for a in np.arange(start,end-width+.00001,width):
            m=(t>=a)&(t<=a+width);ii=np.flatnonzero(m)
            if len(ii)<10 or max(np.diff(t[ii]))>.0081:continue
            # Means at endpoints reduce gyro noise; integrals use actual time.
            il=ii[:5];ir=ii[-5:];ts=t[ii]
            left=np.mean(t[il]);right=np.mean(t[ir]);dur=right-left
            # Endpoint interpolation uses a 5-sample local average, independently
            # for each side; this is an approximate integrated regression.
            dq=np.mean(q[ir])-np.mean(q[il]);dw=np.mean(w[ir])-np.mean(w[il])
            def integ(v):
                integral=cumulative_trapezoid(v[ii],ts,initial=0)
                return np.interp(right,ts,integral)-np.interp(left,ts,integral)
            rows.append(dict(event=e['number'],dq=dq,dw=dw,T=dur,th=integ(angle-np.median(angle[pre])),u=integ(u),
                q=integ(q),w=integ(w),sign=integ(np.sign(w))))
    return rows

def regression(rows,target,features,offsets=False):
    X=np.array([[r[k] for k in features] for r in rows]);y=np.array([r[target] for r in rows])
    if offsets:X=np.column_stack([X,[[r['T'] if r['event']==j else 0 for j in range(1,7)] for r in rows]])
    coef=np.linalg.lstsq(X,y,rcond=None)[0];yp=X@coef
    scores=[]
    if not offsets:
        for j in range(1,7):
            test=np.array([r['event']==j for r in rows]);cf=np.linalg.lstsq(X[~test],y[~test],rcond=None)[0]
            scores.append(dict(event=j,coefficients=cf.tolist(),rmse=float(np.sqrt(np.mean((X[test]@cf-y[test])**2)))))
    scale=np.linalg.norm(X,axis=0);s=np.linalg.svd(X/scale,compute_uv=False)
    return dict(features=features,coefficients=coef.tolist(),rmse=float(np.sqrt(np.mean((yp-y)**2))),r2=float(1-np.sum((yp-y)**2)/np.sum((y-y.mean())**2)),scaled_condition=float(s[0]/s[-1]),leave_event_out=scores)

def main():
    results=b.read(b.OUT/'bridge_results.json');d=dict(np.load(b.OUT/'bridge_arrays.npz'));t=d['t'];es=results['events'];out={}
    # Observer correction accumulated over each prediction horizon; not a torque.
    obs=[]
    for e in es:
        m=(t>=e['anchor_s']+.3)&(t<=e['anchor_s']+2.3)
        ids=np.flatnonzero(m);gyro=cumulative_trapezoid(d['rate_rad_s'][m],t[m],initial=0)
        obs.append(dict(event=e['number'],net_correction_deg=float((d['observer_estimate_rad'][ids[-1]]-d['observer_estimate_rad'][ids[0]]-gyro[-1])*b.DEG),
            sum_reported_correction_deg=float(sum(d['observer_correction_rad'][m])*b.DEG)))
    out['observer_vs_gyro']=obs
    # Forced-input diagnostic: replay measured commands to the OLD wheel lag.
    # This is not a free closed-loop prediction and cannot rank controllers.
    model=b.read(b.sim.OUT/'frozen_validation.json')['frozen_models'][0]
    wheel_forced=[]
    for e in es:
        i0=int(np.searchsorted(t,e['anchor_s']+.3));i1=int(np.searchsorted(t,t[i0]+2));ib=int(np.searchsorted(t,t[i0]-.5))
        lag=d['torque_cmd_nm'][ib];omega=d['wheel_rpm'][i0]*np.pi/30+d['rate_rad_s'][i0];pred=[]
        for i in range(ib,i1):
            if i>=i0:pred.append((omega-d['rate_rad_s'][i])*30/np.pi)
            dt=t[i+1]-t[i];decay=np.exp(-dt/model[4]);u=d['torque_cmd_nm'][i]
            integral=u*dt+(lag-u)*model[4]*(1-decay)
            if i>=i0:omega+=integral/model[2]
            lag=u+(lag-u)*decay
        wheel_forced.append(dict(event=e['number'],rmse_rpm=b.rms(np.array(pred)-d['wheel_rpm'][i0:i1])))
    out['old_wheel_measured_input_replay']=wheel_forced
    # Sequence-align feedback to the last available command with its ACK.
    matched=[];latest={};valid=d['valid']
    for i in range(len(t)):
        if not valid[i]:continue
        seq=int(d['tx_seq'][i]);latest[seq]=i
        j=latest.get(int(d['ack_seq'][i]))
        if j is not None and 0<=t[i]-t[j]<=.02:
            matched.append((i,j))
    pairs=np.array(matched,dtype=int);i,j=pairs.T
    for name,m in [('quiet',(t[i]>=30)&(t[i]<85)),('push',np.any(np.array([abs(t[i]-e['anchor_s'])<2 for e in es]),axis=0))]:
        err=d['iq_ma'][i[m]]-d['iq_cmd_ma'][j[m]]
        out['ack_'+name]=dict(n=int(m.sum()),rms_ma=b.rms(err),p95_abs_ma=float(np.quantile(abs(err),.95)),
            median_ma=float(np.median(err)),age_ms=b.span((t[i[m]]-t[j[m]])*1000))
    fits=[]
    for source in ['torque_cmd_nm','iq_ma']:
        for off in [.3,.6]:
            for width in [.08,.12,.2]:
                rows=fit_windows(d,es,off,width,source)
                fits.append(dict(source=source,offset=off,width=width,n=len(rows),
                    wheel=regression(rows,'dw',['u','w','sign','T']),
                    body=regression(rows,'dq',['th','u'],True)))
    out['integral_diagnostics']=fits
    b.save('bridge_diagnostics.json',out)
    print('observer',obs);print('current',out['ack_quiet'],out['ack_push']);print('forced wheel',wheel_forced)
    for f in fits:print(f['source'],f['offset'],f['width'],'wheel',f['wheel']['coefficients'],f['wheel']['r2'],'body',f['body']['coefficients'][:2],f['body']['r2'],f['body']['scaled_condition'])

if __name__=='__main__':main()
