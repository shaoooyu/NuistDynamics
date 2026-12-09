"""Fresh DARE synthesis and independent structured feedback search.

No device IO. Main-feedback comparison keeps J1 reference/fast/observer fixed.
"""
from pathlib import Path
import argparse,ctypes as ct,hashlib,importlib.util,json,sys,tempfile
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
sys.path.insert(0,str(ROOT/'experiments/2026-12-02_joint_transient/analysis'))
import screen_transient as previous
vr=previous.vr;j=vr.j;PTR=vr.PTR
J1=np.array([.9624025050933873,5.295765615409147,1.3208554824955686,.00014253052374603898*1.75])
SOURCE=ROOT/'build/lqr_redesign/app_balance_before.c'
SENSORS={'ideal':[0,0,0,0],'held_positive':[1,10,np.deg2rad(.005),np.deg2rad(.02)],
         'update10':[5,5,0,0]}


def dare(A,B,Q,R,N):
    """Structure-preserving doubling after completing square for cross term.
    Check original DARE residual, symmetry, PSD and stabilizing solution.
    """
    aa=A-B@np.linalg.solve(R,N.T);g=B@np.linalg.solve(R,B.T);h=Q-N@np.linalg.solve(R,N.T)
    eye=np.eye(len(A))
    for iteration in range(60):
        inverse=np.linalg.solve(eye+g@h,eye)
        hn=h+aa.T@h@inverse@aa
        gn=g+aa@inverse@g@aa.T
        an=aa@inverse@aa
        change=np.linalg.norm(hn-h)/max(1,np.linalg.norm(hn))
        aa=an;g=(gn+gn.T)*.5;h=(hn+hn.T)*.5
        if change<1e-13:break
    else:raise ValueError('DARE doubling did not converge')
    F=np.linalg.solve(R+B.T@h@B,B.T@h@A+N.T)
    residual=A.T@h@A-h-(A.T@h@B+N)@F+Q
    error=np.linalg.norm(residual)/max(1,np.linalg.norm(h))
    radius=float(max(abs(np.linalg.eigvals(A-B@F))))
    assert error<1e-9 and radius<1 and np.linalg.eigvalsh(h).min()>-1e-7,(error,radius)
    return F.ravel(),dict(relative_dare_residual=float(error),design_radius=radius,iterations=iteration+1)


def synthesize(model,weights):
    G,J,Jw=model[:3];angle,rate,wheel,force,change=weights
    A=np.array([[0,1,0],[G/J,0,0],[0,0,0.]])
    B=np.array([[0],[-1/J],[1/Jw]])
    aug=np.zeros((4,4));aug[:3,:3]=A;aug[:3,3:]=B
    E=j.s.r.v2.exponential(aug*.002);Ad=E[:3,:3];Bd=E[:3,3:]
    Aa=np.zeros((4,4));Aa[:3,:3]=Ad;Aa[:3,3:]=Bd;Aa[3,3]=1
    Ba=np.vstack((Bd,[[1]]))
    # Cost: sum (theta/theta_s)^2+(q/q_s)^2+(Omega/Omega_s)^2
    #             +(u/u_s)^2+lambda*(delta_u/u_s)^2.
    Q=np.diag([1/np.deg2rad(angle)**2,1/np.deg2rad(rate)**2,1/(wheel*np.pi/30)**2,1/force**2])
    R=np.array([[(1+change)/force**2]]);N=np.array([[0],[0],[0],[1/force**2]])
    F,audit=dare(Aa,Ba,Q,R,N)
    return np.r_[1-F[3],-F[:3]],audit


def noise(gain,hz):
    m,_,q,w=gain;z=np.exp(2j*np.pi*hz*.002)
    t=np.tan(np.pi*8*.002);b=t/(1+t);a=(1-t)/(1+t)
    # q also enters Omega conversion; no beta/fast/reference path here.
    return abs((q*b*(1+1/z)/(1-a/z)+w)/(1-m/z))


def radius(gain,plant):
    A,B,_=plant;control=np.zeros(8)
    control[0]=gain[1];control[5]=gain[2];control[1]=control[7]=gain[3];control[6]=gain[0]
    closed=A+np.outer(B,control);closed[6]=control
    return float(max(abs(np.linalg.eigvals(closed))))


def generate():
    rng=np.random.default_rng(20261202);models,_=j.models()
    # Real paired ratios; centers at old nominal, release pooled, ratio extremes.
    cv=json.loads((ROOT/'experiments/2026-12-01_control_cleanup/analysis/cross_validation.json').read_text())
    g=cv['nominal_common']['g_over_jw'];jj=cv['nominal_common']['j_over_jw'];jw=.0085858655257334
    design_models=[j.s.r.v2.NOM[:3].tolist(),[g*jw,jj*jw,jw]]
    physical=models[len(j.s.r.v2.MODELS):]
    for i in [np.argmin(physical[:,0]/physical[:,1]),np.argmax(physical[:,0]/physical[:,1])]:design_models.append(physical[i,:3].tolist())
    nold=len(j.s.r.v2.MODELS)
    ids=j.s.representative_ids(models[:nold],9)+[nold+i for i in j.s.representative_ids(physical,6)]
    plants=[j.s.r.v2.plant(models[i]) for i in ids]
    candidates=[]
    # 96 independent weight vectors per model; no multiplication of 172 gains.
    weights=np.exp(rng.uniform(np.log([.15,1,250,.6,80]),np.log([4,25,4000,1.6,20000]),(96,5)))
    for mi,model in enumerate(design_models):
        for wi,w in enumerate(weights):
            gains,audit=synthesize(model,w)
            candidates.append(dict(name=f'L{mi}_{wi:02}',kind='DARE',gains=gains.tolist(),design_model=model,weights=w.tolist(),audit=audit))
    # Independent absolute parameterization: DC theta/rate/wheel + output pole.
    draws=np.exp(rng.uniform(np.log([90,20,.003, .025]),np.log([240,65,.016,.085]),(192,4)))
    for i,(angle,rate,wheel,tau) in enumerate(draws):
        memory=np.exp(-.002/tau)
        candidates.append(dict(name=f'D{i:03}',kind='direct',gains=[float(memory),*(np.array([angle,rate,wheel])*(1-memory)).tolist()],dc=[angle,rate,wheel],tau=tau))
    for row in candidates:
        gain=row['gains'];m,a,q,w=gain
        row['dc']=(np.array(gain[1:])/(1-m)).tolist()
        row['noise_ratios']=[float(noise(gain,f)/noise(J1,f)) for f in (3,8,20,40,80)]
        row['main_radius_max']=max(radius(gain,p) for p in plants)
        row['admitted']=bool(0<m<1 and a>(1-m)*.85*59.9354934 and min(a,q,w)>0 and
                             max(row['noise_ratios'][1:])<=1.30 and row['main_radius_max']<1)
    eligible=[r for r in candidates if r['admitted']]
    # Diverse, deterministic sampling over admitted actual gain space, each family.
    selected=[dict(name='J1',kind='baseline',gains=J1.tolist())]
    for kind in ['DARE','direct']:
        rows=[r for r in eligible if r['kind']==kind]
        features=np.array([np.log([*r['dc'],1-r['gains'][0]]) for r in rows])
        scale=np.std(features,axis=0);scale[scale<1e-10]=1;features/=scale
        chosen=[int(np.argmin([max(r['noise_ratios']) for r in rows]))]
        while len(chosen)<min(32,len(rows)):
            dist=np.min([np.sum((features-features[i])**2,axis=1) for i in chosen],axis=0);dist[chosen]=-1;chosen.append(int(np.argmax(dist)))
        selected.extend(rows[i] for i in chosen)
    result=dict(design_models=design_models,cost='state-normalized Q + (u/u_s)^2 + lambda*(delta_u/u_s)^2',
        candidates=candidates,selected=selected,main_stability_model_ids=ids,
        note='DARE design uses physical three-state plant + previous command; LP8 and actuator lags tested in feedback screening, not fictitiously claimed optimal in DARE. Full reference/fast/observer evaluated in C rollout.')
    (OUT/'synthesis.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    print('synthesis',len(candidates),'admitted',len(eligible),'selected',len(selected),flush=True)
    return result


def patch(code):
    a=code.index('app_lqr_coefficients_t app_balance_lqr_coefficients(');b=code.index('static app_balance_tuning_t tuning_buffers',a)
    return code[:a]+'''static app_lqr_coefficients_t research_coeff;
void research_coefficients(const double *cfg) {
    research_coeff=(app_lqr_coefficients_t){cfg[14],cfg[15],cfg[16],cfg[17]};
}
app_lqr_coefficients_t app_balance_lqr_coefficients(const app_balance_tuning_t *c) {
    (void)c;return research_coeff;
}
'''+code[b:]


def harness():
    h=vr.harness().replace('void round2_scenario(', 'extern void research_coefficients(const double *);\nvoid round2_scenario(',1)
    return h.replace('    app_balance_tuning_t c = *app_balance_defaults();','    research_coefficients(cfg);\n    app_balance_tuning_t c = *app_balance_defaults();',1)


def config(gains,sensor):return np.array([2,.5,4.4e-6,1,1.5,.04,1,1,1,8,*SENSORS[sensor],*gains],float)


def summarize(rows):
    baseline={(r['sensor'],r['scene'],r['model']):r for r in rows if r['candidate']=='J1'};result={}
    for name in dict.fromkeys(r['candidate'] for r in rows):
        pairs=[(baseline[r['sensor'],r['scene'],r['model']],r) for r in rows if r['candidate']==name]
        stable=[(a,b) for a,b in pairs if a['trip_s']<0 and b['trip_s']<0]
        v=dict(cases=len(pairs),failed=sum(b['trip_s']>=0 for a,b in pairs),new_failures=sum(a['trip_s']<0<=b['trip_s'] for a,b in pairs),rescued=sum(b['trip_s']<0<=a['trip_s'] for a,b in pairs),metrics={})
        for key in ['peak_rpm','load_peak_rpm','release_peak_rpm','recovery_s','clip_s','held_rms_rpm']:
            pp=[(a[key],b[key]) for a,b in stable if a[key] is not None and b[key] is not None]
            pct=[100*(b/a-1) for a,b in pp if a>1e-6];delta=[b-a for a,b in pp]
            v['metrics'][key]=dict(percent=np.percentile(pct,[0,10,50,90,100]).tolist() if pct else None,absolute=np.percentile(delta,[0,50,90,100]).tolist() if delta else None)
        valid=[(a,b) for a,b in stable if a['recovery_s'] is not None and b['recovery_s'] is not None]
        v['unrecovered']=sum(b['recovery_s'] is None for a,b in pairs)
        # Selection cost fixed before examining hardware outputs; explicit failure gates separate.
        v['score']=v['failed']*10+v['new_failures']*30+v['unrecovered']*2+sum((v['metrics'][k]['percent'][2] if v['metrics'][k]['percent'] else 1000)*weight for k,weight in [('peak_rpm',.5),('release_peak_rpm',.5),('recovery_s',.7)])
        result[name]=v
    return result


def run(full=False,names=None,stem=None):
    synthesis=json.loads((OUT/'synthesis.json').read_text())
    candidates=synthesis['selected'] if names is None else [dict(name='J1',kind='baseline',gains=J1.tolist())]+[r for r in synthesis['candidates'] if r['name'] in names and r['name']!='J1']
    models,families=j.models();nold=len(j.s.r.v2.MODELS)
    ids=list(range(len(models))) if full else synthesis['main_stability_model_ids']
    if not full:ids=sorted(set(ids+[223,303,305,306]))
    scenes=j.SCENES if full else {k:j.SCENES[k] for k in ['hold060','hold60s','contact','hesitant_mass','contact_delay8','contact_motor']}
    sensors=list(SENSORS) if full else ['ideal','held_positive']
    plants={i:j.s.r.v2.plant(models[i]) for i in ids};loaded=models.copy();loaded[:,0]+=12;loaded[:,1]+=.635
    loads={i:j.s.r.v2.plant(loaded[i]) for i in ids};rows=[]
    source=SOURCE.read_text(encoding='utf8')
    with tempfile.TemporaryDirectory(prefix='lqr_redesign_') as td:
        tmp=Path(td);(tmp/'round2_harness.c').write_text(harness(),encoding='utf8')
        lib,fn=j.s.r.build_variant(tmp,'new_feedback',lambda _:patch(source))
        try:
            for candidate in candidates:
                for sensor in sensors:
                    cfg=config(candidate['gains'],sensor)
                    for scene,sc in scenes.items():
                        sc=np.array(sc,float)
                        for mi in ids:
                            out=np.zeros(16);fn(*[v.ctypes.data_as(PTR) for v in (*plants[mi],*loads[mi],cfg,sc,out)],None)
                            rows.append(dict(candidate=candidate['name'],sensor=sensor,scene=scene,model=mi,family=families[mi],
                                **{key:float(out[i]) if np.isfinite(out[i]) else None for i,key in [(0,'peak_rpm'),(1,'peak_deg'),(2,'clip_s'),(4,'held_rms_rpm'),(5,'recovery_s'),(8,'trip_s'),(12,'load_peak_rpm'),(13,'release_peak_rpm')]}))
                v=summarize(rows)[candidate['name']]
                print(candidate['name'],v['failed'],v['new_failures'],v['unrecovered'],round(v['score'],2),[round(v['metrics'][k]['percent'][2],2) if v['metrics'][k]['percent'] else None for k in ['peak_rpm','release_peak_rpm','recovery_s']],flush=True)
        finally:j.s.r._ctypes.FreeLibrary(lib._handle)
    result=dict(candidates=candidates,rows=rows,summary=summarize(rows),model_ids=ids,models=models[ids].tolist(),sensors={k:SENSORS[k] for k in sensors},scenes=scenes,
        source_hash=hashlib.sha256(source.encode()).hexdigest(),notes=['Full fast/reference/observer production C, fixed J1 outer paths; no periodic/steering changes.',
            'Model counts are deterministic stress cases, not failure probabilities. Both-survive metrics exclude failed trajectories; failures separately reported.',
            'Main pole prescreen excludes outer observers; not a full closed-loop stability proof.'])
    path=OUT/((stem or ('full' if full else 'pilot'))+'.json');path.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8');print('WROTE',path,flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--generate',action='store_true');ap.add_argument('--full',action='store_true');ap.add_argument('--names',nargs='+');ap.add_argument('--stem');args=ap.parse_args()
    if args.generate:generate()
    run(args.full,args.names,args.stem)
