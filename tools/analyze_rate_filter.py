"""Audit schema-3 filter telemetry, including baseline-only and aborted captures.

No interpolation; compare raw motion across runs, not filtered traces alone.
"""
import argparse,io,json,re,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from debug_binary import CaptureDecoder
from analyze_identification import high_band

def analyze(path,out):
    lines=path.read_text(encoding='utf-8-sig').splitlines()
    rows=[x for x in lines if x and x[0].isdigit()]
    cols=next(x for x in lines if x.startswith('tick,')).split(',')
    d=dict(zip(cols,np.loadtxt(io.StringIO('\n'.join(rows)),delimiter=',',ndmin=2).T))
    sink=io.BytesIO();decoder=CaptureDecoder(sink)
    with path.with_suffix('.bin').open('rb') as h:
        while block:=h.read(65536):decoder.feed(block)
    if decoder.begin['schema'] not in (3,4,5,6,7):raise ValueError('Requires schema 3/4 raw/filtered capture')
    dynamic_audit=None
    if decoder.begin['schema'] in (4,5,6,7) and decoder.config.values.get('dynamic.mode',1)!=0:
        from analyze_dynamic_feedback import analyze as audit_dynamic
        dynamic_audit=audit_dynamic(path)
    if [x for x in sink.getvalue().decode().splitlines() if x and x[0].isdigit()]!=rows:
        raise ValueError('BIN/CSV mismatch')
    if not decoder.quality()['metadata_complete']:raise ValueError('Incomplete metadata')
    decoded_lines=sink.getvalue().decode().splitlines()
    filter_line=next(x for x in lines if x.startswith('# rate_filter '))
    if filter_line!=next(x for x in decoded_lines if x.startswith('# rate_filter ')) or cols!=next(x for x in decoded_lines if x.startswith('tick,')).split(','):
        raise ValueError('BIN/CSV metadata mismatch')
    meta=dict(re.findall(r'(\w+)=([^ ]+)',filter_line))
    mode=int(meta['mode']);a=float(meta['a']);b=float(meta['b'])
    fc=float(meta['cutoff_hz']);t=math.tan(math.pi*fc*.002)
    if (mode not in (0,1,2) or meta.get('version') not in ('1','2') or meta.get('method')!='bilinear' or
        meta.get('protection')!='raw' or not .05<=fc<=100 or float(meta['sample_ms'])!=2 or
        not math.isclose(a,(1-t)/(1+t),rel_tol=3e-6) or not math.isclose(b,t/(1+t),rel_tol=3e-6)):
        raise ValueError('Unsupported filter configuration')
    if not all(np.isfinite(v).all() for v in d.values()):raise ValueError('Nonfinite telemetry')
    valid=(d['mode']==2)&(d['faults']==0)&((d['flags'].astype(int)&159)==159)
    if np.any(d['filter_valid'][valid] != int(mode!=0)):
        raise ValueError('Filter validity disagrees with mode on valid balance samples')
    raw=d['rate_rad_s'];filtered=d['rate_filtered_rad_s']
    contiguous=valid[1:]&valid[:-1]&(np.diff(d['tick'])==1)
    if mode:
        contiguous &= (d['filter_valid'][1:]==1)&(d['filter_valid'][:-1]==1)
        error=filtered[1:]-(a*filtered[:-1]+b*(raw[1:]+raw[:-1]))
    else:error=filtered[1:]-raw[1:]
    max_error=float(max(abs(error[contiguous]),default=0))
    if max_error>1e-5:raise ValueError(f'Filter recurrence mismatch: {max_error}')
    ids=np.flatnonzero(valid)
    if not len(ids):raise ValueError('No valid balance samples')
    t=(d['tick']-d['tick'][ids[0]])*.002
    df=dict(d);df['rate_rad_s']=filtered
    windows=[]
    for lo in np.arange(0,max(t[valid]),5):
        mask=valid&(t>=lo)&(t<lo+5)
        if mask.sum()<10:continue
        windows.append(dict(start_s=float(lo),raw_high_band=high_band(d,mask),filtered_high_band=high_band(df,mask),
            raw_rate_rms_deg_s=float(np.sqrt(np.mean(raw[mask]**2))*180/np.pi),
            filtered_rate_rms_deg_s=float(np.sqrt(np.mean(filtered[mask]**2))*180/np.pi),
            max_base_nm=float(max(abs(d['base_nm'][mask]))),mean_rpm=float(d['wheel_rpm'][mask].mean())))
    result=dict(name=path.stem,filter=meta,quality=decoder.quality(),dynamic=dynamic_audit,
        filter_recurrence_max_error_rad_s=max_error,windows=windows,
        terminal_phase=int(d['ident_phase'][-1]),terminal_reason=int(d['ident_reason'][-1]),
        warning='A smaller filtered trace alone is not less physical motion. Compare raw rate and Iq across matched runs.')
    fig,axes=plt.subplots(2,1,figsize=(12,7),layout='constrained')
    axes[0].plot(t[valid],raw[valid]*180/np.pi,lw=.5,label='raw')
    axes[0].plot(t[valid],filtered[valid]*180/np.pi,lw=.5,label='filtered')
    axes[0].set_ylabel('Rate (deg/s)');axes[0].legend()
    for key,label in [('raw_high_band','raw'),('filtered_high_band','filtered')]:
        ww=[w for w in windows if w[key]]
        axes[1].plot([w['start_s']+2.5 for w in ww],[w[key]['rate_rms_20_200_deg_s'] for w in ww],'.-',label=label)
    axes[1].set_ylabel('20-200 Hz RMS (deg/s)');axes[1].legend()
    for ax in axes:ax.grid(alpha=.2);ax.set_xlabel('Time from first balanced sample (s)')
    fig.suptitle(f'{path.stem} | mode={mode}; raw protection retained')
    fig.savefig(out/(path.stem+'_filter.png'),dpi=140);plt.close(fig)
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('files',type=Path,nargs='+');p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    results=[analyze(path,args.output) for path in args.files]
    (args.output/'filter_summary.json').write_text(json.dumps(dict(records=results),indent=2,allow_nan=False),encoding='utf-8')
    print('Saved',args.output/'filter_summary.json')
if __name__=='__main__':main()
