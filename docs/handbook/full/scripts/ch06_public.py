"""第六章。由公开片段复算五张表并核对正文，--plot 另重绘六幅图。"""
from pathlib import Path
from fractions import Fraction
from math import prod
from tempfile import TemporaryDirectory
from itertools import permutations, product
import argparse
import csv
import hashlib
import os
import re
import sys

import numpy as np
from numpy.testing import assert_allclose as close

sys.dont_write_bytecode = True
import ch05 as plant

HERE = Path(__file__).resolve().parents[1]
DATA = HERE.parent/'public-data'
KEYS = ('RF2','D50a','D50b')
EVENTS = ('一载','一撤','二载','二撤')
HZ = 500
LIMIT = np.float32(1.6)


def series(name):
    return np.genfromtxt(DATA/'timeseries'/f'{name}.csv.gz',delimiter=',',names=True)


def verify_inputs():
    with (DATA/'manifest.csv').open(encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    names = ['J1','J2','Dynamic','172',*KEYS,*(name+'_eq' for name in KEYS)]
    assert sorted(r['file'] for r in rows)==sorted(f'timeseries/{n}.csv.gz' for n in names)
    for r in rows:
        path = DATA/r['file']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==r['sha256'],path


def dwell(k,ok,hold,gap=25):
    """First observed passing run spanning at least hold ticks, both endpoints included."""
    i = np.flatnonzero(ok)
    cut = np.flatnonzero((np.diff(i)>1)|(np.diff(k[i])>gap))+1
    for run in np.split(i,cut):
        if len(run) and k[run[-1]]-k[run[0]]>=hold:
            return run[0],run[np.searchsorted(k[run],k[run[0]]+hold)]
    return None,None


def short_push():
    results = []
    for name in ('Dynamic','172'):
        data = series(name)
        rows = []
        for number in range(1,int(data['event'].max())+1):
            a = data[data['event']==number]
            offset = a['offset_ticks'].astype(int)
            assert np.all(np.diff(offset)>0) and np.ptp(a['anchor_k'])==0
            i, = np.flatnonzero(offset==0)
            q = a['qf_deg_s']
            pre = (offset>=-1500)&(offset<-500)
            win = (offset>=-250)&(offset<4000)
            q0 = np.median(q[pre])
            amp = abs(q[i]-q0)
            cmd = max(abs(a['u_nm'][win]))
            ids = np.flatnonzero((offset>=0)&(offset<1500))
            beg,_ = dwell(offset[ids],abs(q[ids]-q0)<=.3,1000,17)
            assert beg is not None
            baseline = np.median(a['n_rpm'][pre])
            rows.append(dict(event=number,anchor=a['anchor_k'][i]/HZ,sign=int(np.sign(q[i])),amp=amp,
                             rec=offset[ids[beg]]/HZ,cmd=cmd,cost=cmd/amp,
                             clip_ms=2*int(sum(a['clip'][win])),pre=baseline,
                             travel=max(abs(a['n_rpm'][win]-baseline))/amp))
        results.append(rows)
    old,new = results
    assert (len(old),len(new))==(6,8)
    scores = {}
    for trial in permutations(new,len(old)):
        if all(n['sign']==o['sign'] for n,o in zip(trial,old)):
            ids = tuple(n['event'] for n in trial)
            scores[ids] = sum(abs(np.log(n['amp']/o['amp'])) for n,o in zip(trial,old))
    best = min(scores.values())
    # Preserve the published figure without letting roundoff break a mathematical tie.
    representative = (5,4,7,6,3,8)
    winners = sorted(ids for ids,s in scores.items() if s<=best+1e-12)
    # exp(sum |log ratios|) is a product. Compare it exactly for the stored amplitudes.
    ratios = {}
    for o,n in product(old,new):
        x,y = sorted((Fraction(float(o['amp'])),Fraction(float(n['amp']))))
        ratios[o['event'],n['event']] = y/x
    exact = {ids:prod(ratios[i,j] for i,j in enumerate(ids,1)) for ids in scores}
    minimum = min(exact.values())
    assert winners==sorted(ids for ids,v in exact.items() if v==minimum)
    assert len(scores)==576 and len(winners)==2 and representative in winners
    others = min(s for s in scores.values() if s>best+1e-12)
    print('feasible matchings, min, next distinct',len(scores),best,others)
    alternatives = []
    for ids in winners:
        trial = [new[i-1] for i in ids]
        row = dict(figure=int(ids==representative),cost_log=scores[ids],
                   **{f'Dynamic_{i}_to_172':v for i,v in enumerate(ids,1)})
        for key in ('rec','cost','travel'):
            change = [100*(n[key]/o[key]-1) for n,o in zip(trial,old)]
            for metric,v in zip(('min','median','max'),np.percentile(change,[0,50,100])):
                row[f'{key}_{metric}_pct'] = v
        print('optimal',ids,row['rec_median_pct'],row['cost_median_pct'])
        alternatives.append(row)
    pairs = [(o,new[i-1]) for o,i in zip(old,representative)]
    for key in ('rec','cost','travel'):
        v = [100*(n[key]/o[key]-1) for o,n in pairs]
        print('matched',key,np.round(np.percentile(v,[0,50,100]),4))
    print('old/new pairs',[(x['event'],y['event']) for x,y in pairs])
    return results,pairs,alternatives


def pair_data():
    """All retained rows passed the takeover and no-reseed checks at export."""
    records = {}
    for name in KEYS:
        a = series(name)
        k = a['k'].astype(int)
        assert np.array_equal(a['k'],k) and np.all(np.diff(k)>0)
        records[name] = dict(k=k,t=k/HZ,n=a['n_rpm'],u=a['u_nm'],q=a['q_deg_s'],
            qf=a['qf_deg_s'],th=a['theta_deg'],ref=a['ref_deg'],err=a['err_deg'],
            iq=a['iq_a'],clip=a['clip']==1,raw=a['raw_nm'],prev=a['prev_nm'],
            previous_rpm10=a['prev_rpm10'])
    return records


def span(a,origin,lo,hi):
    return slice(*np.searchsorted(a['k'],origin+np.rint(HZ*np.array([lo,hi])).astype(int)))


def onset_windows(name):
    return ([(64,75),(122,135),(182,197),(244,258)] if name=='D50b' else
            [(80,95),(138,150),(198,212),(258,275)])


def onsets(a,name,threshold=.12):
    """First directly observed crossing in each historical search window."""
    return [int(a['k'][s][abs(a['u'][s])>threshold][0])
            for s in (span(a,0,l,h) for l,h in onset_windows(name))]


def joint(a,origin,rpm=100,angle=.05,rate=.3,raw=False,hold=5,gap=25):
    s = span(a,origin,0,30)
    k = a['k'][s]
    checks = [abs(a['n'][s])<=rpm, abs(a['err'][s])<=angle,
              abs(a['q' if raw else 'qf'][s])<=rate]
    good = np.logical_and.reduce(checks)
    i,j = dwell(k,good,hold*HZ,gap)
    if i is None:
        return np.nan,0,0,'none'
    last = '+'.join(f for f,test in zip(['rpm','angle','rate'],checks) if i and not test[i-1])
    return (k[i]-origin)/HZ,j-i+1,k[j]-k[i]+1-(j-i+1),last


def decay(k,n,origin,tail=(15,25),levels=(.8,.2),hold=100):
    base = np.mean(n[(k>=origin+tail[0]*HZ)&(k<origin+tail[1]*HZ)])
    ids = np.flatnonzero((k>=origin)&(k<origin+8*HZ))
    i = ids[np.argmax(abs(n[ids]-base))]
    stop = np.searchsorted(k,origin+15*HZ)
    norm = abs((n[i:stop]-base)/(n[i]-base))
    when = []
    for level in levels:
        pos,_ = dwell(k[i:stop],norm<=level,hold)
        when.append((k[i+pos]-origin)/HZ if pos is not None else np.nan)
    return when[1]-when[0],base,i,when


def release_checks(name,a,rows):
    """Independent EQ stream and a speed-only sensitivity check on the original time axis."""
    k = a['k']
    e = series(name+'_eq')
    t = e['k'].astype(int)
    assert np.all(np.diff(t)>0)
    valid,held = e['valid']==1,e['held']==1
    reset = (abs(a['qf'])>.300000012) | (abs(a['err'])>.25)
    results = []
    for row in rows[1::2]:
        o = round(row['origin_s']*HZ)
        lo,hi = [o+round(row[key]*HZ) for key in ('t80_s','t20_s')]
        # Use the actual confirming sample, including a possible missing endpoint.
        s = span(a,o,0,15)
        peak = o+round(row['peak_t_s']*HZ)
        dev = abs(a['n'][s]-row['tail_rpm'])
        i,j = dwell(k[s], (k[s]>=peak)&(dev<=.2*dev[k[s]==peak].item()),100)
        assert k[s][i]==hi
        end = k[s][j]
        witness = k[(k>=o)&(k<lo)&reset][-1]
        assert 2*(end-witness)<2000
        assert 2*(end-hi)==200
        mid = valid&(t>=lo)&(t<=hi)
        stay = valid&(t>hi)&(t<=end)
        tail = valid&(t>=o+15*HZ)&(t<o+25*HZ)
        first = np.flatnonzero(valid&~held&(t>hi)&(t<o+15*HZ))[0]
        last = np.flatnonzero(valid&held&(t<t[first]))[-1]
        assert np.all(valid[(t>=lo)&(t<=end)])
        assert t[first]>end and held[mid|stay].all() and not held[tail].any()
        assert np.all(e['updating'][mid|stay|tail]) and not np.any(e['guard'][mid|stay|tail])
        assert np.ptp(e['residual_rad'][mid|stay])==0 and np.ptp(e['residual_rad'][tail])>0

        # Keep all directly observed speeds. Only the final hole before a qualifying
        # successor can be filled. Never manufacture a row of attitude or status.
        direct = (k>=o)&(k<o+25*HZ)
        wheel = np.full(25*HZ,np.nan)
        wheel[k[direct]-o] = a['n'][direct]
        before = np.isnan(wheel).sum()
        nxt = np.flatnonzero((k>o)&(k<=o+25*HZ))
        prior = k[nxt]-1-o
        missing = np.isnan(wheel[prior])
        assert np.isfinite(a['previous_rpm10'][nxt[missing]]).all()
        wheel[prior[missing]] = a['previous_rpm10'][nxt[missing]]/10.
        ids = np.flatnonzero(np.isfinite(wheel))
        dt,base,_,cross = decay(ids,wheel[ids],0)
        result = dict(record=name,event=row['event'],origin_s=o/HZ,
                      witness_s=(witness-o)/HZ,t80_s=(lo-o)/HZ,t20_s=(hi-o)/HZ,
                      confirmed_s=(end-o)/HZ,quiet_upper_ms=2*(end-witness),
                      last_held_seen_s=(t[last]-o)/HZ,first_unheld_seen_s=(t[first]-o)/HZ,
                      missing=before,remaining=len(wheel)-len(ids),base_rpm=row['tail_rpm'],
                      checked_base_rpm=base,checked_t80_s=cross[0],checked_t20_s=cross[1],
                      original_s=row['decay_s'],checked_s=dt)
        for key,mask in [('mid',mid),('stay',stay),('tail',tail)]:
            result[key+'_valid'] = mask.sum()
            result[key+'_held'] = (mask&held).sum()
            result[key+'_shared'] = np.isin(t[mask],k).sum()
            result[key+'_max_gap_ms'] = 2*np.diff(t[mask]).max(initial=0)
        results.append(result)
        print('release',name,row['event'],'reset/end/last/first ms; bound ms',
              2*(np.array([witness,end,t[last],t[first]])-o),2*(end-witness),
              'mid/stay/tail',mid.sum(),stay.sum(),tail.sum(),
              'missing',before,len(wheel)-len(ids),'decay',row['decay_s'],dt)
    return results


def check_windows(results):
    for key in ('mid','stay','tail'):
        print(key,'valid/held/shared',*[sum(r[key+'_'+col] for r in results)
              for col in ('valid','held','shared')])
    assert [sum(r[col] for r in results) for col in
            ('mid_valid','stay_valid','tail_valid','missing','remaining')]==[74,12,596,3644,285]
    close([r['first_unheld_seen_s'] for r in results],[3.474,4.282,4.084,4.328,4.400,4.312])
    close([r['checked_s']-r['original_s'] for r in results],[.002,0,0,0,.002,0],atol=1e-10)
    close([r['checked_t20_s'] for r in results],[r['t20_s'] for r in results])
    assert sum(r['tail_shared'] for r in results)==594
    assert max(r['quiet_upper_ms'] for r in results)==1824
    print('max quiet ms to t20 / confirmation',
          max(round(1000*(r['t20_s']-r['witness_s'])) for r in results),
          max(r['quiet_upper_ms'] for r in results))


def command_memory(a,origin):
    """Conditional on continuous takeover, unchanged limit and no hidden reset."""
    k = a['k']
    offsets = np.arange(-2*HZ,8*HZ)
    grid = origin+offsets
    U = LIMIT
    right = np.searchsorted(k,grid)
    assert right[0]>0 and right[-1]<len(k)
    seen = k[right]==grid
    # Only an observed immediate successor can constrain a missing command.
    readback = ~seen & (k[right]==grid+1)
    assert np.isfinite(a['prev'][right[readback]]).all()
    c = np.full(len(grid),np.nan,dtype=np.float32)
    c[seen] = a['u'][right[seen]]
    c[readback] = a['prev'][right[readback]]
    clipped = seen & a['clip'][right]
    interior = readback & (abs(c)<U)
    boundary = readback & (abs(c)==U)
    unknown = np.isnan(c)
    assert np.all(seen.astype(int)+interior+boundary+unknown==1)
    assert np.all(abs(c[clipped])==U)
    nc,ni,nb,nu = [int(x.sum()) for x in (clipped,interior,boundary,unknown)]
    stats = dict(clip_seen_ticks=nc,missing_interior=ni,missing_at_limit=nb,missing_unknown=nu,
                 clip_lower_ms=2*nc,clip_flag_upper_ms=2*(nc+ni+nb+nu),
                 clip_memory_upper_ms=2*(nc+nb+nu))
    return stats,offsets,c,seen,clipped


def check_release_clipping(records):
    """§6.5. Use observed crossings and the next command memory, without speed backfill."""
    checks = []
    for name in KEYS:
        a = records[name]
        for event,o in zip(EVENTS[1::2],onsets(a,name)[1::2]):
            _,_,peak,cross = decay(a['k'],a['n'],o)
            lo,hi = (round(t*HZ) for t in cross)
            _,x,c,seen,clip = command_memory(a,o)
            # Count both observed endpoints. Elapsed time counts intervals.
            mid = (x>=lo)&(x<=hi)
            assert mid.sum()==hi-lo+1 and seen[x==lo].item() and seen[x==hi].item()
            assert not clip[mid].any()
            missing = mid & ~seen
            inside = missing & (abs(c)<LIMIT)
            unknown = missing & np.isnan(c)
            assert np.array_equal(missing,inside|unknown)  # no full-scale readbacks here
            upper = 2*int(unknown.sum())
            visible = x[clip]
            if visible.size:
                assert 0<=visible[0]<=visible[-1]<a['k'][peak]-o<lo
                ends = (2*int(visible[0]),2*int(visible[-1]))
            else:
                ends = None
            result = (2*lo,2*hi,2*visible.size,ends,int(missing.sum()),
                      int(inside.sum()),int(unknown.sum()),upper)
            checks.append(result)
            print(name,event,'t80/t20 ms, clip ms, first/last ms, missing, interior, unknown, upper ms',result)
    assert checks == [
        (1594,3074, 0,None,      54,54,0, 0),
        (1472,2866,22,(214,238),35,32,3, 6),
        (1418,2612, 0,None,      19,18,1, 2),
        (1458,2620, 0,None,      54,47,7,14),
        (1614,2822,24,(390,416),30,24,6,12),
        (1430,2592,44,(236,280),17,16,1, 2)]
    totals = tuple(map(sum,zip(*(r[4:] for r in checks))))
    assert totals == (209,191,18,36)
    print('mid-decay missing, excluded, unknown, conditional upper ms',totals)


def plateau(a,origin):
    stats,x,c,seen,clip = command_memory(a,origin)
    U = LIMIT
    left,right = np.flatnonzero(clip)[[0,-1]]
    segment = slice(left,right+1)
    assert (x[left],x[right],clip.sum(),stats['missing_at_limit'])==(280,496,200,17)
    assert np.all(c[segment]==U) and np.array_equal(clip[segment],seen[segment])
    assert np.all(seen[[left-1,right+1]]) and np.all(c[[left-1,right+1]]<U)
    assert (~seen[segment]).sum()==stats['missing_at_limit']
    print('positive plateau, endpoints / ms, ticks, ZOH ms, adjacent c',
          2*x[left],2*x[right],right-left+1,2*(right-left+1),*c[[left-1,right+1]])
    assert np.isnan(c[x==1203]).all() and not seen[x==1204].any()
    assert seen[x==1205].all() and (abs(c[x==1204])<U).all()
    print('two missing ticks, last command recovered from next record',c[x==1204])
    return x,c,seen,clip


def measure(a,name):
    origins = onsets(a,name)
    rows = []
    for j,o in enumerate(origins):
        k,n = a['k'],a['n']
        win = span(a,o,-2,8)
        pre = span(a,o,-12,-2)
        s1,s2 = span(a,o,15,25),span(a,o,35,45)
        peak = n[win][np.argmax(abs(n[win]))]
        dec,base,ip,ts = decay(k,n,o)
        rec,num,lost,last = joint(a,o)
        grid = [joint(a,o,r,b)[0] for r in (75,100,125) for b in (.04,.05,.06)]
        starts = [onsets(a,name,b)[j] for b in (.08,.12,.16)]
        reps = [joint(a,start)[0] for start in starts]
        baselines = [decay(k,n,o,tail)[0] for tail in ((10,20),(15,25),(25,35),(35,45))]
        sl = span(a,o,0,15)
        sn = joint(a,o,angle=np.inf,rate=np.inf)[0]
        if name=='RF2' and j==1:
            # Published relative speeds, not angular impulses or capture margins.
            speeds = np.array([rows[0]['peak_rpm'],n[np.searchsorted(k,o)]])
            reserve = np.column_stack((3000-speeds,3000+speeds))
            close(speeds,[642.4,23.4],rtol=0,atol=.0001)
            close(reserve,[[2357.6,3642.4],[2976.6,3023.4]],rtol=0,atol=.0001)
            assert peak<0 and reserve[1,1]<reserve[0,1] and reserve[1].min()>reserve[0].min()
            # Figure 6-5 starts at the deviation peak, Table 6-3 at the response onset.
            limits = base+np.array([.8,.2])*(n[ip]-base)
            close([o/HZ,base,n[ip],(k[ip]-o)/HZ,*limits],
                  [143.026,-16.0871,-604.1,.946,-486.4974,-133.6897],atol=.0001,rtol=0)
            close(ts,[1.594,3.074])
            for level,start in zip(limits,ts):
                first,confirmed = dwell(k[ip:],abs(n[ip:]-base)<=abs(level-base),100)
                assert k[ip+first]==o+round(start*HZ) and k[ip+confirmed]-k[ip+first]==100
            assert (rec,num,lost,last)==(3.836,2305,196,'angle')
            print('RF2 release 1: baseline, limits (rpm), event and peak clocks (s)',
                  base,limits,ts,np.array(ts)-(k[ip]-o)/HZ)
        row = dict(record=name,event=EVENTS[j],origin_s=o/HZ,peak_rpm=peak,
                   n_pre=n[pre].mean(),tail_rpm=base,late_rpm=n[s2].mean(),
                   ref_pre_deg=a['ref'][pre].mean(),ref_tail_deg=a['ref'][s1].mean(),
                   ref_late_deg=a['ref'][s2].mean(),theta_tail_deg=a['th'][s1].mean(),
                   peak_t_s=(k[ip]-o)/HZ,decay_s=dec,t80_s=ts[0],t20_s=ts[1],
                   rec_s=rec,rpm_only_s=sn,last_bad=last,hold_rows=num,hold_missing=lost,
                   rec_raw_s=joint(a,o,raw=True)[0],rec_10s=joint(a,o,hold=10)[0],
                   no_gap_s=joint(a,o,gap=1)[0],baseline_min_s=min(baselines),baseline_max_s=max(baselines),
                   onset_min_s=min(reps),onset_max_s=max(reps),missing=5000-len(k[win]),
                   gap_ms=2*max(np.diff(k[win])),clip_ms=2*sum(a['clip'][win]),
                   raw_nm=max(abs(a['raw'][win])),cmd_nm=max(abs(a['u'][win])),
                   iq_a=max(abs(a['iq'][win])),reserve_rpm=3000-abs(peak),
                   ref_err_deg=max(abs(a['err'][win])),qf_deg_s=max(abs(a['qf'][win])),
                   q_deg_s=max(abs(a['q'][win])),tail_p95=np.percentile(abs(n[s1]),95),
                   drift_rpm=n[s2].mean()-base)
        for idx,val in enumerate(grid):
            row[f'joint_{(75,100,125)[idx//3]}rpm_{(40,50,60)[idx%3]}mdeg'] = val
        stats = command_memory(a,o)[0]
        assert row['clip_ms']==stats['clip_lower_ms']
        assert row['missing']==sum(stats[key] for key in stats if key.startswith('missing_'))
        row.update(stats)
        print('memory',name,EVENTS[j],*stats.values())
        assert k[sl][0]==o
        rows.append(row)
    return rows


def joint_grid(records,rows):
    """Pair releases within each common threshold triple. Use ticks for differences."""
    data = []
    for j in (1,3):
        for threshold in (.08,.12,.16):
            starts = {name:onsets(a,name,threshold)[j] for name,a in records.items()}
            for rpm,angle in product((75,100,125),(.04,.05,.06)):
                times = {}
                for name,a in records.items():
                    t = joint(a,starts[name],rpm,angle)[0]
                    times[name] = round(t*HZ)
                    if threshold==.12:
                        assert t==rows[name][j][f'joint_{rpm}rpm_{round(angle*1000)}mdeg']
                for name in ('D50a','D50b'):
                    data.append(dict(record=name,event=EVENTS[j],onset_nm=threshold,
                                     wheel_rpm=rpm,angle_deg=angle,rate_filtered_deg_s=.3,
                                     dwell_s=5,rf2_origin_s=starts['RF2']/HZ,d50_origin_s=starts[name]/HZ,
                                     rf2_joint_s=times['RF2']/HZ,d50_joint_s=times[name]/HZ,
                                     advance_s=(times['RF2']-times[name])/HZ))
    for name,j in product(('D50a','D50b'),(1,3)):
        values = [row['advance_s'] for row in data if row['record']==name and row['event']==EVENTS[j]]
        assert len(values)==27
        print('paired 27',name,EVENTS[j],min(values),max(values),'earlier',sum(v>0 for v in values))
    return data


def check_onset_memory(records,grid):
    """§6.4. Change only the clock origin, never fill motion or switch flags."""
    starts,changed = {},{}
    for name,a in records.items():
        k = a['k']
        valid = np.isfinite(a['prev'])
        prior = k[valid]-1
        assert not np.isin(prior,k).any()
        for threshold in (.08,.12,.16):
            direct = onsets(a,name,threshold)
            earlier = prior[abs(a['prev'][valid])>threshold]
            for j,(lo,_) in enumerate(onset_windows(name)):
                o = direct[j]
                candidates = earlier[(earlier>=lo*HZ)&(earlier<o)]
                r = int(candidates[0]) if candidates.size else o
                key = (name,EVENTS[j],threshold)
                starts[key] = r
                if r==o:
                    continue
                # Continuous takeover, no reset, injection or further limiting.
                u = a['prev'][np.searchsorted(k,r+1)]
                assert abs(u)>threshold
                if key==('RF2','二撤',.12):
                    i = np.searchsorted(k,o)
                    assert (k[i-1],k[i])==(r-1,r+1)
                    np.testing.assert_allclose([a['u'][i-1],u,a['u'][i]],
                                               [.110805787,.126424670,.142472818],
                                               rtol=0,atol=1e-8)
                joint_ms = [round(1000*joint(a,t)[0]) for t in (o,r)]
                crossings = []
                for t in (o,r):
                    _,_,_,when = decay(k,a['n'],t)
                    crossings.append([t+round(x*HZ) for x in when])
                assert crossings[0]==crossings[1] and o-r==1
                relative_ms = 2*(np.array(crossings)-np.array([[o],[r]]))
                assert np.all(relative_ms[1]-relative_ms[0]==2)
                if key==('RF2','二撤',.12):
                    assert relative_ms.tolist()==[[1472,2866],[1474,2868]]
                mid_ms = 2*(crossings[0][1]-crossings[0][0])
                changed[key] = (2*o,2*r,*joint_ms,mid_ms)
                print('onset memory',key,'Nm',u,'direct/readback ms, joint ms, decay ms',changed[key])
    assert len(starts)==36
    assert changed=={
        ('RF2','二撤',.12): (262918,262916,3682,3684,1394),
        ('D50a','二撤',.16): (262882,262880,3564,3566,1162),
        ('D50b','一撤',.16): (125122,125120,3704,3706,1208)}
    # Re-evaluate both traces of each pair under the same threshold triple.
    advances,shifts = [],[]
    for row in grid:
        times = []
        for name in ('RF2',row['record']):
            o = starts[name,row['event'],row['onset_nm']]
            t = joint(records[name],o,row['wheel_rpm'],row['angle_deg'])[0]
            times.append(round(t*HZ))
        advance = 2*(times[0]-times[1])
        advances.append(advance)
        shifts.append(advance-round(1000*row['advance_s']))
    assert (len(advances),min(advances),max(advances))==(108,28,506)
    assert [shifts.count(d) for d in (-2,0,2)]==[18,72,18]
    print('onset memory: 36 starts, 108 paired advances (ms)',min(advances),max(advances))


def linear_release(c):
    """Subtract two equilibria at the same residual. Read four speeds without changing A."""
    loop = plant.Loop(c)
    A,B,C,_ = loop.matrices()
    lhs = np.eye(loop.n)-A
    load = .032*B[:,2]
    x = np.linalg.solve(lhs,load)
    if not c.learn:
        # Constant eta enters only R(k+1). Test the deviation model away from zero.
        bias = np.zeros(loop.n)
        eta = np.deg2rad(.005)
        bias[loop.p+1] = eta
        x0 = np.linalg.solve(lhs,bias)
        close(np.linalg.solve(lhs,load+bias)-x0,x,atol=1e-10)
        a,bt,_,bw = loop.K
        close(C[3]@x0,(bt-(1-a)*.85*plant.G0)*eta/bw,rtol=1e-8)
    eig = np.linalg.eigvals(A)
    root = eig[np.argmax(abs(eig))]
    rate = np.log(complex(root))/plant.T
    k = np.arange(15001)
    taps = np.empty((len(k),4))
    for i in k:
        taps[i] = loop.speed_taps(x)/plant.RPM
        x = A@x
    close(taps[1:,2],taps[:-1,1],atol=1e-10)
    close(taps[1:,3],taps[:-1,2],atol=1e-10)
    n = taps[:,0]
    ip = np.argmin(n)
    times = [decay(k,v,0) for v in taps.T]
    mid = [r[0] for r in times]
    peak = [int(r[2])/HZ for r in times]
    print('path',c.law,'learn',c.learn,loop.n,'dominant',rate,
          'r/PLL/pub/used: peak',peak,'mid',np.round(mid,6))
    assert loop.n==(29 if c.learn else 27)
    expected = {('RF2',True):(-.19302,0.,1.394,1.394),
                ('D50',True):(-.16758,0.,1.154,1.154),
                ('RF2',False):(-1.21827,0.,1.448,1.446),
                ('D50',False):(-1.44465,.95374,1.178,1.178)}
    close([rate.real,abs(rate.imag),mid[0],mid[2]],expected[c.law,c.learn],atol=5.1e-6,rtol=0)
    if c.learn:
        close(peak, [1.008,1.022,1.024,1.026] if c.law=='RF2' else [.980,.992,.994,.996])
        close(mid,mid[0])
        print('linear',c.law,np.log(max(abs(eig)))/plant.T,n[ip],mid[0],'N20',abs(plant.response(c,20)[1,0]))
    return k/HZ,n,ip


def model(c,rs):
    assert c.learn
    trajectory = linear_release(c)
    linear_release(plant.replace(c,learn=False))
    for j in (0,2):
        N = round((rs[j+1]['origin_s']-rs[j]['origin_s'])*HZ)
        # Nonlinear reference management at the measured duration, ideal step edges.
        loop = plant.Loop(c,True)
        state = np.zeros(loop.n)
        speeds = []
        clips = 0
        for i in range(1000+N+4000):
            state,y = loop.step(state,(0.,0.,.32 if 1000<=i<1000+N else 0.))
            speeds.append(y[3]/plant.RPM)
            clips += int(y[4]!=y[1])
        tail = speeds[1000+N:]
        print('pulse',c.law,N/HZ,np.round([max(speeds[1000:1000+N]),tail[0],min(tail),clips],4))
    return trajectory


def verify_table(path, rows):
    def fmt(v):
        if isinstance(v,(float,np.floating)):
            return '' if not np.isfinite(v) else f'{v:.9g}'
        return str(v)
    with (DATA/path).open(encoding='utf-8-sig',newline='') as f:
        reference = list(csv.DictReader(f))
    for i,(r,expected) in enumerate(zip(rows,reference,strict=True),1):
        assert r.keys()==expected.keys(),(path,i)
        for key,v in r.items():
            assert fmt(v)==expected[key],(path,i,key,fmt(v),expected[key])
    print('Verified',path,len(rows),'rows')


def plots(records,rows,models,pairs,segment,cache):
    os.environ['MPLCONFIGDIR'] = cache
    import book_plot as book
    plt = book.setup()
    ink, blue, green, red, violet, gray = book.INK, book.BLUE, book.TEAL, book.RED, book.VIOLET, book.GRAY
    colors = (blue,red,green)

    def save(fig,name):
        book.export(fig, "ch06_" + name)

    def samples(axis,t,y,**kw):
        # Break the trace at missing control ticks. Keep isolated samples visible.
        gaps = np.flatnonzero(np.diff(t)>1.5/HZ)+1
        axis.plot(np.insert(t,gaps,np.nan),np.insert(y,gaps,np.nan),
                  marker='.',markersize=1.2,markeredgewidth=0,**kw)

    a = records['RF2']
    load,release = onsets(a,'RF2')[:2]
    fig,ax = plt.subplots(3,1,sharex=True,figsize=(11,7.5),layout='constrained')
    s = span(a,load,-9,78)
    t = a['t'][s]
    for axis in ax:
        axis.axvspan(load/HZ,release/HZ,color='#f5e6cc',alpha=.52)
        axis.set_xlim(t[0],t[-1])
    samples(ax[0],t,a['th'][s],color=blue,lw=1,label='估计倾角')
    samples(ax[0],t,a['ref'][s],color=red,lw=1.8,ls="--",label='当拍参考')
    ax[0].legend(loc='upper center',ncol=2)
    ax[0].set_ylabel('角度（°）')
    samples(ax[1],t,a['n'][s],color=green)
    ax[1].set_ylabel('相对转速（rpm）')
    for origin,expected,label_xy in ((load,84.338,(94,415)), (release,143.972,(108,-495))):
        window = span(a,origin,-2,8)
        i = window.start + np.argmax(abs(a['n'][window]))
        peak = a['t'][i],a['n'][i]
        close(peak[0],expected,atol=1e-9,rtol=0)
        ax[1].plot(*peak,'o',ms=5,color=green)
        ax[1].annotate(f'{peak[1]:+.1f} rpm',peak,xytext=label_xy,
                       arrowprops={'arrowstyle':'->','color':gray})
    samples(ax[2],t,a['iq'][s],color=violet,lw=1.6,label='反馈电流')
    samples(ax[2],t,a['u'][s]/.032,color=red,lw=1,ls='--',label='命令折算电流')
    ax[2].legend(ncol=2,loc='upper center')
    ax[2].set(ylabel='电流（A）',xlabel='记录时间（s）')
    save(fig,'cycle')

    fig,ax = plt.subplots(1,2,figsize=(10.4,4.2),layout='constrained')
    pairs = sorted(pairs,key=lambda p:p[0]['event'])
    x = np.arange(len(pairs))
    for g,key,label in zip(ax,('rec','cost'),('速率恢复时间（s）','命令峰值 / 速率幅值  [N·m/(°/s)]')):
        for dx,(name,col) in enumerate((('Dynamic',blue),('172',red))):
            g.bar(x+(dx-.5)*.36,[p[dx][key] for p in pairs],width=.35,label=name,color=col,hatch='///' if dx else None,edgecolor='white')
        g.set_xticks(x,[f"{o['event']} / {n['event']}" for o,n in pairs])
        g.set_xlabel('配对事件编号（Dynamic / 172）')
        g.set_title(label,loc='left')
        g.set_ylim(0,1.05 if key=='rec' else .88)
        g.legend(loc='upper center',ncol=2)
    save(fig,'push')

    fig,ax = plt.subplots(2,2,figsize=(11,6.5),layout='constrained',sharex=True,sharey=True)
    for j,g in enumerate(ax.flat):
        for (name,a),color in zip(records.items(),colors):
            o = rows[name][j]['origin_s']
            s = span(a,int(round(o*HZ)),-.6,6)
            samples(g,a['t'][s]-o,a['n'][s],color=color,label=name,
                    ls={'RF2':'-','D50a':'--','D50b':'-.'}[name])
        g.set_title(('第一侧加载','第一侧撤载','第二侧加载','第二侧撤载')[j],loc='left')
        g.axvline(0,lw=.7,color=gray)
        g.set_xlim(-.5,6)
        if j%2==0:
            g.set_ylabel('相对转速（rpm）')
        if j>=2:
            g.set_xlabel('距响应起点（s）')
    ax[0,1].legend(loc='upper right',ncol=3)
    save(fig,'events')

    x,c,seen,clip = segment
    ms = x*2
    fig,ax = plt.subplots(2,1,figsize=(10.6,6.0),layout='constrained')
    for g,lo,hi in zip(ax,(555,2395),(995,2425)):
        view = (ms>=lo)&(ms<=hi)
        for select,color,marker,size,label in (
                (seen,blue,'o',17,'原记录'),(~seen & np.isfinite(c),red,'D',28,'从下一拍读回')):
            take = view & select
            g.scatter(ms[take],c[take],s=size,c=color,marker=marker,label=label,
                      edgecolors='white',linewidths=.4,zorder=3)
        g.set_xlim(lo,hi)
        g.set_ylabel('基础命令（N·m）')
    g = ax[0]
    g.set_title('第一侧加载  |  200 拍有削顶标志，另有 17 拍可确认满幅',loc='left')
    g.set(xlim=(551,1001),ylim=(1.565,1.609))
    edge = ms[clip][[0,-1]]
    g.set_xticks([edge[0],650,750,850,950,edge[1]])
    g.vlines(edge,1.586,1.6,color=gray,lw=1,ls=':')
    g.annotate('',(edge[0],1.586),(edge[1],1.586),arrowprops={'arrowstyle':'<->','color':gray})
    g.text(edge.mean(),1.588,'首末采样相距 432 ms',ha='center',va='bottom',color=gray)
    g.legend(loc='lower center',ncol=2)
    g = ax[1]
    g.set_title('同一事件  |  连缺两拍时，后继记录只保留紧邻它的那一拍',loc='left')
    g.set_xticks(np.arange(2396,2425,4))
    g.set_xlabel('距加载响应起点（ms）')
    g.axvspan(2405,2407,color=gray,alpha=.14,lw=0)
    g.text(2406,-.442,'2406 ms 未知',ha='center',color=gray)
    g.annotate('从 2410 ms 读回',xy=(2408,c[x==1204].item()),xytext=(2413,-.449),
               arrowprops={'arrowstyle':'->','color':red},color=red)
    save(fig,'memory')

    fig,ax = plt.subplots(2,2,figsize=(11.2,6.7),layout='constrained',sharex=True,sharey=True)
    for side in (0,1):
        for j,(name,col) in enumerate(zip(records,colors)):
            a = records[name]
            row = rows[name][2*side+1]
            o = int(round(HZ*row['origin_s']))
            _,base,idx,_ = decay(a['k'],a['n'],o)
            s = span(a,a['k'][idx],0,3.51)
            y = abs((a['n'][s]-base)/(a['n'][idx]-base))
            axis = ax[side,int(j>0)]
            samples(axis,a['t'][s]-a['t'][idx],y,color=col,label=name,lw=2,
                    ls='-.' if name=='D50b' else '-')
        for j,name in enumerate(('RF2','D50a')):
            g = ax[side,j]
            t,n,ip = models[name]
            nm = n[(t>=15)&(t<25)].mean()
            idx = (t>=t[ip])&(t<t[ip]+3.51)
            g.plot(t[idx]-t[ip],abs((n[idx]-nm)/(n[ip]-nm)),color=gray,ls='--',label='线性模型')
            for level in (.8,.2):
                g.axhline(level,lw=.9,color=gray,ls=':')
            g.set(xlim=(0,3.5),ylim=(-.02,1.06))
            g.set_title(('第一侧','第二侧')[side]+(' · RF2',' · D50')[j],loc='left')
            if not j:
                g.set_ylabel('归一化轮速偏差')
            if side:
                g.set_xlabel('距各自撤载偏差峰（s）')
            else:
                g.legend(loc='upper right',ncol=3,fontsize=10,borderaxespad=.2)
    save(fig,'decay')

    fig,ax = plt.subplots(3,1,sharex=True,figsize=(10,6.6),layout='constrained')
    for name,col in zip(('RF2','D50a'),colors):
        a,r = records[name],rows[name][1]
        s = span(a,round(r['origin_s']*HZ),2,6)
        t = a['t'][s]-r['origin_s']
        for g,key,lim,lab in zip(ax,('n','err','qf'),(100,.05,.3),
                                ('转速幅值（rpm）','角度误差幅值（°）','滤后速率幅值（°/s）')):
            samples(g,t,abs(a[key][s]),color=col,label=name,lw=1.4,
                    ls='-' if name=='RF2' else '--')
            g.axvline(r['rec_s'],ls=':',color=col,lw=1.5)
            g.set_ylabel(lab)
            if name=='RF2':
                g.axhline(lim,lw=1,color=gray,ls='--')
    ax[0].legend(ncol=2)
    ax[2].set(xlim=(2,6),xlabel='距第一侧撤载响应起点（s）')
    save(fig,'joint')


def verify_text(rows):
    body = (HERE/'06_实验验证与系统评价.md').read_text(encoding='utf8')
    cells = [[v.strip().replace('−','-') for v in line.split('|')[1:-1]]
             for line in body.splitlines() if re.match(r'^\| (RF2|D50[ab]) \| [一二][载撤] ',line)]
    assert len(cells)==24
    keys = ('origin_s peak_rpm missing gap_ms clip_ms cmd_nm iq_a '
            'peak_t_s decay_s rpm_only_s rec_s rec_raw_s').split()
    for i,row in enumerate(sum(rows.values(),[])):
        a,b = cells[i],cells[i+12]
        assert a[:2]==b[:2]==[row['record'],row['event']]
        vals = a[2:4]+a[4].split(' / ')+a[5:]+b[2:]
        for val,key in zip(vals,keys,strict=True):
            decimals = len(val.partition('.')[2])
            assert abs(float(val)-row[key])<=.5001*10**(-decimals),(i,key,val,row[key])
    print('Verified tables 6-2 and 6-3 against tick-level calculations.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plot',action='store_true')
    args = parser.parse_args()
    verify_inputs()
    pushes,pairs,alternatives = short_push()
    records = pair_data()
    # §6.3: supplied settings, not parsed from the public time series or original headers.
    cases = {k:plant.replace(plant.BOTH,law='RF2' if k=='RF2' else 'D50',wheel=1.) for k in KEYS}
    rows = {k:measure(a,k) for k,a in records.items()}
    windows = [r for name,a in records.items() for r in release_checks(name,a,rows[name])]
    check_windows(windows)
    check_release_clipping(records)
    segment = plateau(records['D50a'],onsets(records['D50a'],'D50a')[0])
    grid = joint_grid(records,rows)
    check_onset_memory(records,grid)
    verify_text(rows)
    models = {name:model(c,rows[name]) for name,c in cases.items()}
    verify_table('ch06_events.csv',sum(rows.values(),[]))
    verify_table('ch06_matches.csv',alternatives)
    verify_table('ch06_joint_grid.csv',grid)
    verify_table('ch06_release_checks.csv',windows)
    verify_table('ch06_push.csv',[dict(record=name,**r) for name,group in
                   zip(('Dynamic','172'),pushes) for r in group])
    if args.plot:
        with TemporaryDirectory() as cache:
            plots(records,rows,models,pairs,segment,cache)
    print('Chapter 6 checks passed.')


if __name__=='__main__':
    main()
