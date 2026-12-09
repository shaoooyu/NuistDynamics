"""Versioned dynamic controller contract shared by recording and audit tools."""
import math

TARGET = dict(version=1, k=100., w=.0036414, rate_high=8., rate_add=2.5,
              cutoff_hz=1.5, sample_ms=2, b=.009337054754, a=.981325890493)


def validate_metadata(line):
    fields = dict(token.split('=', 1) for token in line.split() if '=' in token)
    if fields.get('version') == '2':
        required = ('k','w','rate_high','rate_low','rate_add','cutoff_hz','sample_ms','b','a')
        try:
            values = {k: float(fields[k]) for k in required}
        except (KeyError, ValueError) as exc:
            raise ValueError('Missing/invalid variable dynamic metadata') from exc
        if not all(math.isfinite(v) for v in values.values()):
            raise ValueError('Nonfinite dynamic metadata')
        if not (.01 <= values['k'] <= 1000 and .01 <= values['rate_high'] <= values['rate_low'] <= 100 and 0 <= values['w'] <= 1 and .05 <= values['cutoff_hz'] <= 100 and values['sample_ms'] == 2):
            raise ValueError('Invalid dynamic parameters')
        t = math.tan(math.pi*values['cutoff_hz']*.002)
        expected = dict(b=t/(1+t), a=(1-t)/(1+t), rate_add=values['rate_low']-values['rate_high'])
        if any(not math.isclose(values[k],v,rel_tol=3e-6,abs_tol=1e-7) for k,v in expected.items()):
            raise ValueError('Dynamic derived coefficients mismatch')
        if fields.get('mode') not in ('0','1','2') or fields.get('source')!='rate_lp' or fields.get('limits')!='cascade_and_total':
            raise ValueError('Invalid dynamic contract')
        return {**fields, **values, 'mode':int(fields['mode'])}
    for name, expected in TARGET.items():
        try:
            actual = float(fields[name])
        except (KeyError, ValueError) as exc:
            raise ValueError(f'Missing/invalid dynamic metadata: {name}') from exc
        if not math.isclose(actual, expected, rel_tol=2e-7, abs_tol=1e-10):
            raise ValueError(f'Unsupported dynamic {name}={actual}; expected {expected}')
    if fields.get('mode') not in ('0', '1', '2'):
        raise ValueError('Invalid dynamic mode')
    for key, value in dict(source='lp8', limits='cascade_and_total', persistent='0').items():
        if fields.get(key) != value:
            raise ValueError(f'Unsupported dynamic {key}')
    return {**fields, 'mode': int(fields['mode'])}
