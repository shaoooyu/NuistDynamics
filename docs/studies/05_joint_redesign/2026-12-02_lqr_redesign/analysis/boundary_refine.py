"""Constrain promising direct candidates using newly exposed boundary cases."""
import json
import numpy as np
import design as d

def main():
    path=d.OUT/'synthesis.json';data=json.loads(path.read_text());rows=[]
    for source in ['D116','R04','R18']:
        g=np.array(next(r['gains'] for r in data['candidates'] if r['name']==source))
        for weight in [.5,.75,.9]:
            gains=d.J1+weight*(g-d.J1)
            rows.append(dict(name=f'{source}_b{int(weight*100)}',kind='direct_boundary',gains=gains.tolist(),
                interpolation_from=['J1',source],interpolation_weight=weight,dc=(gains[1:]/(1-gains[0])).tolist(),
                noise_ratios=[float(d.noise(gains,f)/d.noise(d.J1,f)) for f in [3,8,20,40,80]]))
    names={r['name'] for r in rows};data['candidates']=[r for r in data['candidates'] if r['name'] not in names]+rows
    path.write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf8')
    d.run(names=[r['name'] for r in rows]+['R16','Q0_0'],stem='boundary')

if __name__=='__main__':main()
