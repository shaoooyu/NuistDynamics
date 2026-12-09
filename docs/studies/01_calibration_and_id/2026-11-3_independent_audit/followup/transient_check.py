"""Frozen frequency-domain models predict held-out post-release time windows.

Only initial states are estimated from pre-release output. Post-release command
is observed, so this validates a plant channel, not closed-loop free prediction.
"""
from analyze import *
from audit import io, linalg


def system(par,which,dt=.002):
    if which=='body':
        g,j,T=par;A=np.array([[0,1,0],[g/j,0,0],[0,1/T,-1/T]])
        B=np.array([0,-1/j,0]);C=np.array([0,0,1])
    else:
        j,T=par;A=np.array([[0,0],[1/T,-1/T]]);B=np.array([1/j,0]);C=np.array([0,1])
    M=np.zeros((len(A)+1,len(A)+1));M[:-1,:-1]=A;M[:-1,-1]=B
    E=linalg.expm(M*dt)
    return E[:-1,:-1],E[:-1,-1],C


def prediction(u,y,time,par,which,pre_seconds):
    A,B,C=system(par,which)
    N=len(time);ns=len(B);O=np.empty((N,ns));forced=np.empty(N)
    state=np.zeros(ns);power=np.eye(ns)
    for i in range(N):
        O[i]=C@power;forced[i]=C@state
        state=A@state+B*u[i];power=A@power
    pre=(time>=-pre_seconds)&(time<0)
    x0=np.linalg.lstsq(O[pre],y[pre]-forced[pre],rcond=None)[0]
    actual=O@x0+forced
    # Pre-event-only autonomous extrapolation as a stated comparison predictor.
    smooth=O@np.linalg.lstsq(O[pre],y[pre],rcond=None)[0]
    return actual,smooth,float(np.linalg.cond(O[pre]))


def main():
    holds=json.loads((HERE/'hold_statistics.json').read_text())
    events=[e for e in holds['events'] if 'three_tone/' not in e['record']]
    audit=json.loads((PARENT/'raw_audit.json').read_text())
    lookup={Path(v['source']).parent.parent.name+'/'+Path(v['source']).stem:v for v in audit}
    models=json.loads((PARENT/'model_checks.json').read_text())['channel_models']
    parameters={'body':models['body_lag']['parameters'],'wheel':models['wheel_lag']['parameters']}
    time=np.arange(-100,101)*.002
    traces=[];excluded=[]
    for name in sorted({e['record'] for e in events}):
        src=lookup[name];path=ROOT/src['source']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==src['csv_sha256']
        lines=path.read_text(encoding='utf-8-sig').splitlines()
        header=next(x for x in lines if x.startswith('tick,')).split(',')
        a=np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())),delimiter=',');d=dict(zip(header,a.T))
        for e in [v for v in events if v['record']==name]:
            found=np.flatnonzero(d['ident_tick']==round(e['release_s']/.002))
            if len(found)!=1:raise ValueError('Release tick not unique')
            i=int(found[0]);ix=np.arange(i-100,i+101)
            if ix.min()<0 or ix.max()>=len(a) or not np.all(np.diff(d['tick'][ix])==1):
                excluded.append(dict(record=name,release_s=e['release_s'],reason='window crosses sample gap or record edge'));continue
            u=d['torque_cmd_nm'][ix]
            signals={'body':d['rate_rad_s'][ix],'wheel':d['wheel_rpm'][ix]*np.pi/30+d['rate_rad_s'][ix]}
            outputs={}
            for which in ['body','wheel']:
                for pre in [.1,.2]:
                    pred,smooth,cond=prediction(u,signals[which],time,parameters[which],which,pre)
                    outputs[f'{which}_{pre}']=dict(observed=signals[which],predicted=pred,smooth=smooth,condition=cond)
            traces.append(dict(record=name,release_s=e['release_s'],angle_torque_step=e['torque_angle_nm'],outputs=outputs))
    names=sorted({v['record'] for v in traces});N=len(names)
    summary={};curves={}
    for which in ['body','wheel']:
        for pre in [.1,.2]:
            key=f'{which}_{pre}';records=[]
            for name in names:
                rows=[v for v in traces if v['record']==name]
                residual=np.array([(v['outputs'][key]['observed']-v['outputs'][key]['predicted'])/v['angle_torque_step'] for v in rows])
                observed=np.array([(v['outputs'][key]['observed']-v['outputs'][key]['smooth'])/v['angle_torque_step'] for v in rows])
                predicted=np.array([(v['outputs'][key]['predicted']-v['outputs'][key]['smooth'])/v['angle_torque_step'] for v in rows])
                records.append(dict(record=name,events=len(rows),residual=residual.mean(0),observed=observed.mean(0),predicted=predicted.mean(0)))
            all_res=np.array([v['residual'] for v in records]);all_y=np.array([v['observed'] for v in records]);all_pred=np.array([v['predicted'] for v in records])
            draw=RNG.integers(0,N,(10000,N))
            periods={}
            for lo,hi in [(.02,.06),(.06,.1),(.1,.2)]:
                m=(time>=lo)&(time<hi)
                er=all_res[:,m].mean(1);obs=all_y[:,m].mean(1);pred=all_pred[:,m].mean(1)
                periods[f'{lo}-{hi}']=dict(error_per_Nm_t_interval=ci(er),observed_per_Nm_t_interval=ci(obs),
                    predicted_per_Nm=float(pred.mean()),
                    error_over_predicted=float(er.mean()/pred.mean()),
                    bootstrap95_error_over_predicted=np.quantile(er[draw].mean(1)/pred[draw].mean(1),[.025,.975]))
            summary[key]=dict(record_count=N,event_count=len(traces),periods=periods,
                max_initial_observability_condition=max(v['outputs'][key]['condition'] for v in traces))
            curves[key]=dict(observed=all_y.mean(0),predicted=all_pred.mean(0),residual=all_res.mean(0),
                residual95=np.quantile(all_res[draw].mean(1),[.025,.975],axis=0))
    save('transient_statistics.json',dict(parameters=parameters,records=names,accepted_events=len(traces),excluded_events=excluded,
        summary=summary,curves=curves,time_seconds=time,
        caveats=['Frequency-domain parameter estimates are frozen. Pre-event initial states fitted only before time zero; post-event input is known from the record.',
                 'Conditional validation: assumes the unmeasured body disturbance is sufficiently smooth over 0.1-0.2 s. Event timing depends on prior state, so these are not randomized force-step experiments.',
                 'Frequency training and many event windows are from the same recordings. This is a different prediction domain, not independent-record validation for all events.',
                 'Confidence units are ten recordings; each recording receives equal weight, irrespective of episode count. Filtering, unknown disturbances and input endogeneity can affect the result.']))
    fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    for ax,which,scale in zip(axes,['body','wheel'],[180/np.pi,1]):
        c=curves[f'{which}_0.2'];m=(time>=0)&(time<=.15)
        ax.plot(time[m],c['observed'][m]*scale,label='Measured minus pre-event extrapolation')
        ax.plot(time[m],c['predicted'][m]*scale,label='Frozen model input contribution')
        ax.set(xlabel='Time from angle release (s)',ylabel=('deg/s' if which=='body' else 'rad/s')+' per nominal Nm',title=which+' response, equally weighted records')
        ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.savefig(HERE/'transients.png',dpi=170);plt.close(fig)
    print(json.dumps(pack(dict(accepted_events=len(traces),excluded=len(excluded),summary=summary)),indent=2),flush=True)


if __name__=='__main__':main()
