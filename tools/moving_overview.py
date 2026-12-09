"""Dependency-free SVG overview of synchronized moving captures, not a performance score."""
import csv
import html
import math
from pathlib import Path


def rows(path):
    with Path(path).open(encoding='utf-8-sig') as file:
        yield from csv.DictReader(line for line in file if line.strip() and not line.startswith('#'))


def render(source):
    source = Path(source)
    series = {k: [] for k in ('angle', 'rate', 'wheel', 'target', 'actual', 'slow', 'slow_active', 'steer',
                            'bias_mean', 'bias_lp', 'bias_rate', 'bias_reference', 'bias_actual', 'bias_valid', 'bias_integrating')}
    buckets = {}
    end = 0.
    # Preserve per-50-ms extrema instead of selecting just one main sample.
    for row in rows(source):
        t = (int(row['tick'])-1)*.002
        end = max(end, t)
        if row['mode'] != '2':
            continue
        for key, field, scale in [('angle','observer_estimate_rad' if 'observer_estimate_rad' in row else 'roll_rad',180/math.pi),
                                  ('rate','rate_filtered_rad_s',180/math.pi),('wheel','wheel_rpm',1)]:
            value = float(row[field])*scale
            if not math.isfinite(value): continue
            bucket = (key, int(t/.05))
            if bucket not in buckets: buckets[bucket] = [(t,value),(t,value)]
            else:
                lo, hi = buckets[bucket]
                if value < lo[1]: buckets[bucket][0] = (t,value)
                if value > hi[1]: buckets[bucket][1] = (t,value)
    for (key, _), values in buckets.items(): series[key].extend(sorted(set(values)))
    for row in rows(source.with_suffix('.motion.csv')):
        t = (int(row['tick'])-1)*.002; flags = int(row['flags'])
        for key, field, valid, scale in [('target','rear_target_rpm',flags&4,1),
            ('actual','rear_actual_rpm',(flags&2) and (flags&64),1),
            ('steer','steer_command_rad',flags&16,180/math.pi)]:
            value = float(row[field])*scale if valid else float('nan')
            if math.isfinite(value): series[key].append((t,value))
    for row in rows(source.with_suffix('.slow.csv')):
        if int(row['slow_flags'])&1:
            series['slow'].append(((int(row['tick'])-1)*.002,float(row['slow_applied_rad'])*180/math.pi))
            series['slow_active'].append(((int(row['tick'])-1)*.002,float(bool(int(row['slow_flags'])&4))))
    events = [r for r in rows(source.with_suffix('.events.csv')) if int(r['event']) in (1,4,6)]
    panels = [('Angle (deg)', ['angle']),('LP8 rate (deg/s)',['rate']),
              ('Flywheel (rpm)',['wheel']),('Rear target / actual (FOC shaft rpm)',['target','actual']),
              ('Slow reference (deg)',['slow']),('Slow updating=1 / frozen=0; 10 Hz snapshots',['slow_active']),
              ('Steering HOST COMMAND (deg); actual feedback unavailable',['steer'])]
    bias_path = source.with_suffix('.bias.csv')
    if bias_path.exists():
        for row in rows(bias_path):
            t=(int(row['tick'])-1)*.002; flags=int(row['flags'])
            for key,field,valid,scale in [('bias_mean','mean_rad_s',flags&4,30/math.pi),
                ('bias_lp','continuous_lp_rad_s',flags&2,30/math.pi),
                ('bias_rate','proposal_rate_rad_s',flags&4,180/math.pi),
                ('bias_reference','proposal_reference_rad',flags&4,180/math.pi)]:
                if valid: series[key].append((t,float(row[field])*scale))
            if flags&1:
                series['bias_valid'].append((t,float(bool(flags&4))))
                series['bias_integrating'].append((t,float(bool(flags&8))))
        if series['bias_valid']:
            series['bias_actual']=series['slow']
            panels.extend([('Bias estimate (rpm): blue=two-turn mean, orange=continuous LP',['bias_mean','bias_lp']),
                ('Slow state (deg): blue=reported next/candidate, teal=actual applied',['bias_reference','bias_actual']),
                ('Bias rate (deg/s): v1=available proposal, v2/v3=admitted; see metadata',['bias_rate']),
                ('Bias state: blue=cycle valid, orange=integrating (see slow mode for application)',['bias_valid','bias_integrating'])])
    colors = {'target':'#dc7628','actual':'#187f99','bias_lp':'#dc7628','bias_actual':'#187f99','bias_integrating':'#dc7628'}
    periodic_path=source.with_suffix('.periodic.csv')
    if periodic_path.exists():
        for key in ('periodic_angle','periodic_rate','periodic_transfer','periodic_candidate','periodic_applied','periodic_ready','periodic_error'):
            series[key]=[]
        for row in rows(periodic_path):
            t=(int(row['tick'])-1)*.002;flags=int(row['flags'])
            if not flags&1:continue
            for key,field,valid,scale in [
                ('periodic_angle','periodic_angle_rad',flags&4,180/math.pi),
                ('periodic_rate','periodic_rate_rad_s',flags&4,180/math.pi),
                ('periodic_transfer','transfer_angle_rad',flags&256,180/math.pi),
                ('periodic_candidate','candidate_nm',True,1000),
                ('periodic_applied','applied_nm',True,1000),
                ('periodic_error','prediction_error_ratio',flags&4,1)]:
                if valid:series[key].append((t,float(row[field])*scale))
            series['periodic_ready'].append((t,float(bool(flags&8))))
        if series['periodic_ready']:
            panels.extend([('Periodic angle (deg): blue=local fit; orange=20->30 transfer',['periodic_angle','periodic_transfer']),
                ('Periodic rate (deg/s): blue=measured LP8; orange=prediction',['rate','periodic_rate']),
                ('Periodic torque (mNm): blue=candidate; orange=actually added',['periodic_candidate','periodic_applied']),
                ('Periodic admission: blue=ready; orange=previous-cycle prediction error ratio',['periodic_ready','periodic_error'])])
        colors.update(periodic_transfer='#dc7628',periodic_rate='#dc7628',periodic_applied='#dc7628',periodic_error='#dc7628')
    width, height, left, plotwidth = 1100, 165+175*len(panels), 110, 940
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<style>text{font-family:Arial,sans-serif;fill:#243544;font-size:12px}</style>',
           f'<text x="30" y="25">{html.escape(source.stem)}</text>',
           '<text x="30" y="47">MCU capture time; core traces only in BALANCE. Blue dashed: rear command/mode. Purple: manual marker.</text>',
           '<text x="30" y="65">Main traces retain 50 ms extrema. Gaps are not filled. Rear actual hidden when stale. Slow plot requires VALID.</text>']
    for index, (title, keys) in enumerate(panels):
        top, ph = 110+index*175, 125
        vals = [v for key in keys for _,v in series[key]]
        low, high = (min(vals),max(vals)) if vals else (-1,1)
        pad = max((high-low)*.1, .001); low -= pad; high += pad
        x = lambda t: left+plotwidth*t/max(end,.002)
        y = lambda v: top+ph-(v-low)/(high-low)*ph
        svg.append(f'<text x="{left}" y="{top-12}">{html.escape(title)}</text>')
        for j in range(5):
            v = low+(high-low)*j/4
            svg.append(f'<path d="M{left} {y(v):.2f}H{left+plotwidth}" stroke="#e3e8ec"/>')
            svg.append(f'<text x="{left-8}" y="{y(v)+4:.2f}" text-anchor="end">{v:.3g}</text>')
        for j in range(7):
            t = end*j/6
            svg.append(f'<text x="{x(t):.1f}" y="{top+ph+18}" text-anchor="middle">{t:.1f}s</text>')
        for r in events[:100]:
            t = max(0,(int(r['tick'])-1)*.002); color = '#9362ba' if r['event']=='6' else '#8aadc0'
            svg.append(f'<path d="M{x(t):.1f} {top}v{ph}" stroke="{color}" stroke-dasharray="3 4"/>')
        for key in keys:
            pieces=[]; previous=None
            gap = .22 if key in ('slow','slow_active') or key.startswith(('bias_','periodic_')) else .11
            for t,v in series[key]:
                op = 'M' if previous is None or t-previous>gap else 'L'
                pieces.append(f'{op}{x(t):.2f},{y(v):.2f}'); previous=t
            svg.append(f'<path d="{" ".join(pieces)}" fill="none" stroke="{colors.get(key,"#216bb0")}" stroke-width="1.1"/>')
        if not vals: svg.append(f'<text x="{left+20}" y="{top+50}">No valid data / source unavailable</text>')
        if index==3: svg.append(f'<text x="{left+560}" y="{top-12}">orange: target; teal: actual</text>')
    svg.append('</svg>')
    destination = source.parent/'analysis'/(source.stem+'_overview.svg')
    destination.parent.mkdir(exist_ok=True)
    with destination.open('x',encoding='utf-8') as file: file.write('\n'.join(svg))
    return destination


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path)
    print(render(p.parse_args().csv))
