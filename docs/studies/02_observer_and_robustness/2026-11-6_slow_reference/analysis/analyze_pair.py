import io, sys, json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
EXP = ROOT / 'experiments' / '2026-11-6_slow_reference'
sys.path.insert(0, str(ROOT / 'tools'))
from debug_binary import CaptureDecoder

DEG = 180 / np.pi

def load(path):
    sink = io.BytesIO(); dec = CaptureDecoder(sink)
    dec.feed(path.with_suffix('.bin').read_bytes())
    lines = sink.getvalue().decode().splitlines()
    head = next(x for x in lines if x.startswith('tick,')).split(',')
    a = np.loadtxt(io.StringIO('\n'.join(x for x in lines if x and x[0].isdigit())), delimiter=',', ndmin=2)
    d = dict(zip(head, a.T)); valid = ((d['mode']==2)&(d['faults']==0)&(d['filter_valid']==1)&((d['flags'].astype(int)&159)==159))
    t = (d['ms']-d['ms'][0])*.001
    return lines,d,valid,t,dec.quality()

def events(d, valid, t):
    # The planned six pushes are near these times. Use a local onset search,
    # so weak pushes are still retained instead of being silently discarded.
    out=[]; angle=d['roll_rad']*DEG; q_signed=d['rate_filtered_rad_s']*DEG; q=abs(q_signed)
    for n,c in enumerate((31,51,71,91,111,131),1):
        pre=valid&(t>=c-3)&(t<c-1); baseline=float(np.median(angle[pre]));
        local=valid&(t>=c-1)&(t<c+1); ii=np.flatnonzero(local); onset=float(t[ii[np.argmax(q[ii])]])
        direction=np.sign(np.mean(q_signed[valid&(t>=onset)&(t<onset+.15)])) or 1
        first=valid&(t>=onset)&(t<onset+.8); reverse=valid&(t>=onset+.1)&(t<onset+2.8)
        p1=float(np.max(direction*(angle[first]-baseline))); p2=float(np.max(-direction*(angle[reverse]-baseline)))
        good=valid&(abs(angle-baseline)<=.05)&(q<=.3); rec=None
        for i in np.flatnonzero(good&(t>=onset)&(t<onset+8)):
            j=np.searchsorted(t,t[i]+2)
            if j<len(t) and good[i:j+1].all() and np.max(np.diff(t[i:j+1]),initial=0)<.035: rec=float(t[i]-onset);break
        span=valid&(t>=onset)&(t<onset+8); rpm0=float(np.median(d['wheel_rpm'][pre]))
        out.append(dict(number=n,onset_s=onset,baseline_deg=baseline,first_peak_deg=p1,reverse_peak_deg=p2,reverse_over_first=p2/p1 if p1>1e-8 else None,recovery_s=rec,rate_peak_deg_s=float(np.max(q[span])),wheel_excursion_rpm=float(np.max(abs(d['wheel_rpm'][span]-rpm0))),torque_peak_nm=float(np.max(abs(d['torque_cmd_nm'][span])))))
    return out

def main():
    rows=[]
    for p in sorted(EXP.glob('*trim035*.csv')):
        lines,d,v,t,q=load(p); mode='shadow' if 'shadow' in p.name else 'on'; e=events(d,v,t)
        row=dict(file=p.name,mode=mode,quality=q,mean_wheel_rpm=float(np.mean(d['wheel_rpm'][v])),std_wheel_rpm=float(np.std(d['wheel_rpm'][v])),mean_roll_deg=float(np.mean(d['roll_rad'][v])*DEG),std_roll_deg=float(np.std(d['roll_rad'][v])*DEG),slow_min_deg=float(np.min(d['slow_applied_rad'][v])*DEG),slow_mean_deg=float(np.mean(d['slow_applied_rad'][v])*DEG),events=e)
        rows.append(row); print('\n',mode,p.name,'quality',q['complete_without_loss'],'missing',q['unavailable_transmitted']); print('baseline wheel/roll',row['mean_wheel_rpm'],row['mean_roll_deg'],'slow',row['slow_mean_deg'],row['slow_min_deg']);
        for x in e: print('event',x)
    (Path(__file__).parent/'pair_results.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    if len(rows)==2:
        for key in ('first_peak_deg','reverse_over_first','recovery_s','rate_peak_deg_s','wheel_excursion_rpm','torque_peak_nm'):
            a=[x[key] for x in rows[0]['events'] if x[key] is not None]; b=[x[key] for x in rows[1]['events'] if x[key] is not None]; print('median',key,'shadow',np.median(a),'on',np.median(b),'relative_on_shadow',np.median(b)/np.median(a)-1 if np.median(a) else None)
if __name__=='__main__':main()
