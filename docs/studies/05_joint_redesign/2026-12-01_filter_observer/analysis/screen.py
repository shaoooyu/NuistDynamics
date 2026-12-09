"""Joint rate-filter/memory/feedback screening; temporary kernels, no device IO.

Inherits the explicit plant limitations and source hashing of joint_design.
Candidate names describe a grid, not physical certainty or optimality.
"""
from pathlib import Path
import importlib.util

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
spec=importlib.util.spec_from_file_location('joint',ROOT/'experiments/2026-12-01_joint_design/analysis/screen.py')
j=importlib.util.module_from_spec(spec);spec.loader.exec_module(j)
base_patch=j.patch
base_harness=j.harness
j.OUT=OUT
designs={
    'base':dict(j.BASE),
    'J1':dict(j.CANDIDATES['joint_firm']),
    'damped':{**j.CANDIDATES['joint_firm'],'angle':1.,'rate':1.3},
    'firm':{**j.CANDIDATES['joint_firm'],'angle':1.2,'rate':1.3},
}
j.CANDIDATES={'P2_current':{**designs['base'],'filter_hz':8.},
              'J1_LP8':{**designs['J1'],'filter_hz':8.}}
for name,design in designs.items():
    for fc in (4.,6.,8.,10.,12.):
        for response in (.8,1.,1.2):
            label=f'{name}_f{fc:g}_s{response:g}'
            j.CANDIDATES[label]={**design,'filter_hz':fc,'response':response}

def patch(c):
    def apply(code):
        code=base_patch(c)(code)
        # Research-only removal of the historical LP8 lock. Runtime has not
        # been widened by this script. Preserve all other validation checks.
        needle='c->filter.cutoff_hz!=8'
        if needle in code: code=code.replace(needle,'!isfinite(c->filter.cutoff_hz)')
        code=code.replace('c.lqr_wheel_scale=RESEARCH_WHEEL;',
                          f'c.lqr_wheel_scale=RESEARCH_WHEEL;c.filter.cutoff_hz={c["filter_hz"]:.8f}f;')
        code+=f'\nfloat research_filter_hz(void) {{ return {c["filter_hz"]:.8f}f; }}\n'
        return code
    return apply

def harness():
    h=base_harness()
    h=h.replace('void round2_scenario(', 'extern float research_filter_hz(void);\nvoid round2_scenario(')
    h=h.replace('    app_balance_configure(&c);',
                '    c.filter.cutoff_hz=research_filter_hz();\n    app_balance_configure(&c);')
    # Recovery uses the candidate's actual q filter, rather than the plant
    # helper's fixed LP8 state. This is constant across comparisons for f=8.
    h=h.replace('fabs(x[5]) * deg > 0.3',
                'fabs(app_balance_debug.rate_filtered_rad_s) * deg > 0.3')
    return h

j.patch=patch
j.harness=harness
if __name__=='__main__':j.main()
