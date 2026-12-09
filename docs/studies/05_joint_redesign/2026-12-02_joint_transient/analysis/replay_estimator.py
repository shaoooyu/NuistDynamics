"""Production fast-estimator replay on held measured trajectories; not feedback."""
from pathlib import Path
import argparse, ctypes as ct, hashlib, json, tempfile
import numpy as np
import screen_transient as s
ROOT=s.ROOT;OUT=s.OUT;PTR=s.PTR
FILES=[('J1','2026-12-01_J1_J2_compare/20261201_203707_064987_J1_hold60_79c700.csv',[83.388,142.462,202.506,261.952]),
       ('J2','2026-12-01_J1_J2_compare/20261201_204402_009658_J2_hold60_35f513.csv',[82.294,142.042,203.818,261.050]),
       ('P2heavy','2026-11-30_fast_profiles/20261130_222015_110495_FAST_P2_on_hold60_heavy_object_83c8b1.csv',[68,126.712,169,222.272])]
REPLAY=r'''
void estimator_replay(int n,const double *cfg,const double *theta,const double *q,const double *wr,const double *ref,double *out) {
    research_set(cfg);
    app_balance_tuning_t c=*app_balance_defaults();
    c.fast_mode=2;c.fast_profile=2;c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;
    c.slow.mode=2;c.equilibrium.mode=2;c.momentum.mode=1;
    c.lqr_feedback_profile=1;c.lqr_wheel_scale=cfg[6];c.lqr_response_scale=cfg[7];c.filter.cutoff_hz=cfg[9];
    c.equilibrium.cutoff_hz=cfg[1];c.upright_rad=0;
    app_balance_configure(&c);
    for(int i=0;i<n;++i) {
        slow_correction=eq_candidate=(float)ref[i];
        app_balance_input_t in={.roll_rad=(float)theta[i],.roll_rate_rad_s=(float)q[i],.reaction_wheel_speed_rad_s=(float)wr[i]};
        out[3*i+2]=app_balance_update(&in,2);
        out[3*i]=app_balance_debug.fast.beta_rad;
        out[3*i+1]=fast_at_reference((float)ref[i]);
    }
}
'''


def load(path):
    keys=['tick','mode','observer_estimate_rad','rate_rad_s','wheel_rpm','lqr_reference_rad']
    with path.open(encoding='utf-8-sig') as f:
        for line in f:
            if line.startswith('tick,'):cols=line.strip().split(',');break
        values=np.loadtxt(f,delimiter=',',usecols=[cols.index(k) for k in keys])
    d=dict(zip(keys,values.T));tick=d['tick'];start=tick[d['mode']==2][0];end=tick[d['mode']==2][-1]
    grid=np.arange(start,end+1)
    assert np.max(np.diff(tick[(tick>=start)&(tick<=end)]))<=25
    return d,grid,(grid-tick[0])*.002


def bands(values):
    n=2500;win=np.hanning(n);powers=[]
    for i in range(0,len(values)-n+1,n//2):
        x=values[i:i+n];p=abs(np.fft.rfft((x-x.mean())*win))**2*2/(n*np.sum(win**2));p[0]/=2;p[-1]/=2;powers.append(p)
    p=np.mean(powers,axis=0);f=np.fft.rfftfreq(n,.002)
    return [float(np.sqrt(p[(f>=a)&(f<b)].sum())) for a,b in [(0.2,3),(3,8),(8,20),(20,80)]]


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--candidates',nargs='+',default=['J1','FAST24','LEAD05','LEAD10','LEAD15','LEAD10_G075']);args=ap.parse_args()
    rows=[];provenance={}
    with tempfile.TemporaryDirectory(prefix='estimator_replay_') as td:
        tmp=Path(td)
        source=(ROOT/'build/joint_transient/app_balance_before.c').read_text(encoding='utf8')
        lib,_=s.j.s.r.build_variant(tmp,'replay',lambda _:s.patch(source)+'\n'+REPLAY)
        fn=lib.estimator_replay;fn.argtypes=[ct.c_int]+[PTR]*6;fn.restype=None
        try:
            for label,rel,onsets in FILES:
                path=ROOT/'experiments'/rel;d,grid,t=load(path)
                provenance[label]=dict(path=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                quiet=[(30,onsets[0]-8),(onsets[1]-25,onsets[1]-5),(onsets[1]+20,onsets[2]-8),(onsets[3]-25,onsets[3]-5),(onsets[3]+20,min(t[-1]-2,onsets[3]+50))]
                for gap in ('linear','previous'):
                    indices=np.searchsorted(d['tick'],grid,side='right')-1
                    vv=[np.interp(grid,d['tick'],d[key]) if gap=='linear' else d[key][indices] for key in ['observer_estimate_rad','rate_rad_s','wheel_rpm','lqr_reference_rad']]
                    vv[2]=vv[2]*np.pi/30
                    for name in args.candidates:
                        cfg=s.config(s.CANDIDATES[name],'ideal');out=np.zeros(len(grid)*3)
                        fn(len(grid),*[v.ctypes.data_as(PTR) for v in (cfg,*vv,out)])
                        out=out.reshape(-1,3);stages=[]
                        for lo,hi in quiet:
                            m=(t>=lo)&(t<hi)
                            if m.sum()<2500:continue
                            stages.append(dict(window=[lo,hi],beta_std_deg=float(np.std(np.rad2deg(out[m,0]))),
                                target_bands_rms_nm=bands(out[m,1]),command_bands_rms_nm=bands(out[m,2])))
                        releases=[]
                        for onset in onsets[1::2]:
                            truth=float(np.mean(vv[0][(t>=onset+15)&(t<onset+30)]))
                            for delay in (.3,.6):
                                m=(t>=onset+delay)&(t<onset+5)
                                releases.append(dict(onset=onset,delay=delay,tail_zero_deg=float(np.rad2deg(truth)),
                                    conditional_beta_rmse_deg=float(np.sqrt(np.mean(np.rad2deg(out[m,0]-truth)**2))),
                                    peak_target_nm=float(np.max(abs(out[m,1]))),target_clip_fraction=float(np.mean(abs(out[m,1])>=.599999))))
                        rows.append(dict(record=label,candidate=name,gap=gap,quiet=stages,releases=releases))
                print('replayed',label,flush=True)
        finally:s.j.s.r._ctypes.FreeLibrary(lib._handle)
    result=dict(provenance=provenance,rows=rows,caveats=[
        'Measured trajectory and measured reference held fixed; target differences are not actual torque/vehicle improvements.',
        'After-release steady theta is a retrospective equilibrium proxy, not independently measured beta. Delay sensitivity excludes early hand contact incompletely.',
        'Missing samples filled by linear or previous interpolation, not exact recovery of MCU history.'])
    (OUT/'estimator_replay.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')


if __name__=='__main__':main()
