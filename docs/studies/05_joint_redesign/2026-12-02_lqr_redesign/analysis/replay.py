"""Measured-input replay of fresh main feedback; not vehicle counterfactual."""
import argparse,ctypes as ct,hashlib,importlib.util,json,tempfile
import numpy as np
import design as d
sp=importlib.util.spec_from_file_location('measured_helpers',d.ROOT/'experiments/2026-12-02_joint_transient/analysis/replay_estimator.py')
h=importlib.util.module_from_spec(sp);sp.loader.exec_module(h)
REPLAY=r'''
void main_replay(int n,const double *cfg,const double *theta,const double *q,const double *wr,const double *ref,double *out) {
    research_coefficients(cfg);
    app_balance_tuning_t c=*app_balance_defaults();
    c.fast_mode=2;c.fast_profile=2;c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;
    c.slow.mode=2;c.equilibrium.mode=2;c.momentum.mode=1;
    c.lqr_feedback_profile=1;c.lqr_wheel_scale=1;c.lqr_response_scale=1;c.filter.cutoff_hz=8;
    c.equilibrium.cutoff_hz=.5f;c.upright_rad=0;
    app_balance_configure(&c);
    for(int i=0;i<n;++i) {
        slow_correction=eq_candidate=(float)ref[i];
        app_balance_input_t in={.roll_rad=(float)theta[i],.roll_rate_rad_s=(float)q[i],.reaction_wheel_speed_rad_s=(float)wr[i]};
        out[2*i]=app_balance_update(&in,2);out[2*i+1]=app_balance_debug.lqr.raw_nm;
    }
}
'''


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--names',nargs='+',required=True);args=ap.parse_args()
    synthesis=json.loads((d.OUT/'synthesis.json').read_text());candidates=[dict(name='J1',gains=d.J1.tolist())]+[r for r in synthesis['candidates'] if r['name'] in args.names]
    rows=[];provenance={}
    with tempfile.TemporaryDirectory(prefix='main_feedback_replay_') as td:
        tmp=d.Path(td);source=d.SOURCE.read_text(encoding='utf8')
        lib,_=d.j.s.r.build_variant(tmp,'replay',lambda _:d.patch(source)+'\n'+REPLAY)
        fn=lib.main_replay;fn.argtypes=[ct.c_int]+[d.PTR]*6;fn.restype=None
        try:
            for record,relative,onsets in h.FILES:
                path=d.ROOT/'experiments'/relative;measured,grid,t=h.load(path)
                provenance[record]=dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                windows=[(30,onsets[0]-8),(onsets[1]-25,onsets[1]-5),(onsets[1]+20,onsets[2]-8),(onsets[3]-25,onsets[3]-5),(onsets[3]+20,min(t[-1]-2,onsets[3]+50))]
                for gap in ['linear','previous']:
                    ii=np.searchsorted(measured['tick'],grid,side='right')-1
                    inputs=[np.interp(grid,measured['tick'],measured[key]) if gap=='linear' else measured[key][ii] for key in ['observer_estimate_rad','rate_rad_s','wheel_rpm','lqr_reference_rad']];inputs[2]*=np.pi/30
                    for candidate in candidates:
                        cfg=d.config(candidate['gains'],'ideal');out=np.zeros(len(grid)*2)
                        fn(len(grid),*[v.ctypes.data_as(d.PTR) for v in (cfg,*inputs,out)]);out=out.reshape(-1,2)
                        bands=[]
                        for lo,hi in windows:
                            mask=(t>=lo)&(t<hi)
                            if mask.sum()>=2500:bands.append(h.bands(out[mask,0]))
                        events=[]
                        for onset in onsets:
                            mask=(t>=onset-1)&(t<onset+8)
                            events.append(dict(onset=onset,peak_raw_nm=float(np.max(abs(out[mask,1]))),clip_s=float(np.sum(abs(out[mask,1])>1.6)*.002)))
                        rows.append(dict(record=record,candidate=candidate['name'],gap=gap,quiet_bands_rms_nm=np.sqrt(np.mean(np.square(bands),axis=0)).tolist(),events=events))
                print('replay',record,flush=True)
        finally:d.j.s.r._ctypes.FreeLibrary(lib._handle)
    (d.OUT/'replay.json').write_text(json.dumps(dict(rows=rows,provenance=provenance,
        caveat='Fixed measured theta/q/wheel/reference with independent candidate output memory, not predicted vehicle noise or clipping after closing the new loop.'),indent=2),encoding='utf8')


if __name__=='__main__':main()
