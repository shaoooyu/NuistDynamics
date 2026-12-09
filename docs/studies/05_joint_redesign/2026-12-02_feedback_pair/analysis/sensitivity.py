"""Recovery thresholds, normalized decay, missing-data spectral sensitivity."""
import json
import numpy as np
import analyze as s

def dwell(t,ok,start,end,seconds=5):
    beginning=previous=None
    for i in np.flatnonzero((t>=start)&(t<end)):
        if not ok[i]:beginning=None
        else:
            if beginning is None or (previous is not None and t[i]-previous>.05):beginning=t[i]
            if t[i]-beginning>=seconds:return float(beginning-start)
        previous=t[i]
    return None

def bands(t,y,lo,hi,mode):
    grid=np.arange(lo,hi,.002)
    v=np.interp(grid,t,y) if mode=='linear' else y[np.searchsorted(t,grid,side='right')-1]
    nn=2500;win=np.hanning(nn);f=np.fft.rfftfreq(nn,.002);parts=[]
    for i in range(0,len(v)-nn+1,nn):
        x=v[i:i+nn];p=abs(np.fft.rfft((x-x.mean())*win))**2*2/(nn*np.sum(win**2));p[0]/=2;p[-1]/=2
        parts.append([float(p[(f>=a)&(f<b)].sum()) for a,b in [(.2,3),(3,8),(8,20),(20,80)]])
    return np.sqrt(np.mean(parts,axis=0)).tolist()

def main():
    m=json.loads((s.OUT/'metrics.json').read_text());out={}
    for name,path in s.FILES.items():
        d=s.a.load(path);t=s.a.time(d);valid=d['mode']==2;out[name]={'events':{},'spectra':{}}
        for en,e in m['files'][name]['events'].items():
            onset=e['onset_s'];err=abs(np.rad2deg(d['observer_estimate_rad']-d['lqr_reference_rad']));rate=abs(np.rad2deg(d['rate_filtered_rad_s']));table=[]
            for rpm in [75,100,125]:
                for angle in [.04,.05,.06]:
                    ok=valid&(abs(d['wheel_rpm'])<=rpm)&(err<=angle)&(rate<=.3)
                    table.append(dict(rpm=rpm,angle=angle,recovery_s=dwell(t,ok,onset,onset+40)))
            window=(t>=onset)&(t<onset+8);ids=np.flatnonzero(window)
            tail=np.mean(d['wheel_rpm'][(t>=onset+15)&(t<onset+25)]);dev=abs(d['wheel_rpm']-tail)
            peakidx=ids[np.argmax(dev[ids])];cross={}
            for frac in [.8,.5,.2,.1]:
                elapsed=dwell(t,valid&(dev<=frac*dev[peakidx]),t[peakidx],onset+15,seconds=.2)
                cross[str(frac)]=elapsed
            out[name]['events'][en]=dict(recovery_thresholds=table,wheel_tail_rpm=float(tail),peak_after_onset_s=float(t[peakidx]-onset),decay_from_peak=cross,decay80to20_s=cross['0.2']-cross['0.8'])
        for stage,q in m['files'][name]['quiet'].items():
            lo,hi=q['window_s'];out[name]['spectra'][stage]={gap:bands(t,d['torque_cmd_nm'],lo,hi,gap) for gap in ['linear','previous']}
    (s.OUT/'sensitivity.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
    for en in s.h.EVENTS:
        aa,bb=[out[n]['events'][en] for n in s.FILES];delta=[b['recovery_s']-a['recovery_s'] for a,b in zip(aa['recovery_thresholds'],bb['recovery_thresholds'])]
        print(en,'threshold_delta',min(delta),max(delta),'decay80to20',aa['decay80to20_s'],bb['decay80to20_s'])
    for gap in ['linear','previous']:
        v={n:np.sqrt(np.mean(np.square([x[gap] for x in out[n]['spectra'].values()]),axis=0)) for n in out}
        print(gap,'bands_mNm', {n:(x*1000).tolist() for n,x in v.items()},'change%',(100*(v['D50']/v['RF2']-1)).tolist())

if __name__=='__main__':main()
