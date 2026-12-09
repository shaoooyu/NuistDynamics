"""Local linearization of v2 after quiet admission, with all limits inactive.

This is a conditional small-signal calculation, not proof for hybrid guards,
saturation, changing contact conditions or the nonlinear IMU observer.
"""
import json
import numpy as np
import verify as v

def matrix(model,scale):
    a,b,_=v.plant(model)
    alpha=.9624025050933873;kt=4.814332377644679;kr=1.1485699847787554
    kw=.00014253052374603898*scale
    ae=-np.expm1(-2*np.pi*.4*.002);aw=-np.expm1(-2*np.pi*.1*.002)
    def step(x):
        y=np.zeros(17);w=x[7]+x[1]
        u=alpha*x[6]+kt*(x[0]-x[8])+kr*x[5]+kw*w
        y[:8]=a@x[:8]+b*u;y[6]=u
        measurement=np.array([x[0],x[1],w])
        y[9:12]=x[9:12]+ae*(measurement-x[9:12])
        delta=ae*(y[9:12]-x[12:15]);y[12:15]=x[12:15]+delta
        beta=y[12]-v.NOM[1]/v.NOM[0]*delta[1]/.002-v.NOM[2]/v.NOM[0]*delta[2]/.002
        y[16]=x[16]+aw*(w-x[16])
        y[15]=x[15]+.002*(-4.4e-6*y[16]-.10*x[15])
        y[8]=beta+y[15]
        return y
    return np.column_stack([step(x) for x in np.eye(17)])

def main():
    rows=[]
    for scale in [1,1.5,2,3,5]:
        radii=np.array([max(abs(np.linalg.eigvals(matrix(m,scale)))) for m in v.MODELS])
        row=dict(scale=scale,stable=int(sum(radii<1)),total=len(radii),radius_min=float(min(radii)),radius_max=float(max(radii)),
                 slowest_decay_per_s=float(-np.log(max(radii))/.002))
        rows.append(row);print(row)
    (v.OUT/'local_stability.json').write_text(json.dumps(dict(results=rows,conditions=__doc__),indent=2),encoding='utf8')

if __name__=='__main__':main()
