"""Build current-branch console fixtures, moving integration, then Python regressions."""
import subprocess
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
for name,defs in [('momentum',[]),('moving_reference',[]),('moving_bias',['-DAPP_MOVING_REFERENCE_ENABLE=0']),
                  ('moving_bias_disabled',['-DAPP_MOVING_BIAS_SHADOW_ENABLE=0']),('slow_reference',[])]:
    source='moving_bias' if name=='moving_bias_disabled' else name
    executable=ROOT/'build'/f'test_{name}.exe'
    subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror',*defs,'-IUser',
        f'tests/test_{source}.c','User/app_balance.c','User/app_observer.c',
        'User/app_moving_bias.c','User/pid.c','-lm','-o',str(executable)],cwd=ROOT,check=True)
    subprocess.run([str(executable)],cwd=ROOT,check=True)
sources=['User/app_debug.c','User/app_capture.c','User/app_config.c','User/app_control.c',
         'User/app_fault.c','User/app_balance.c','User/app_observer.c','User/app_moving_bias.c','User/app_identify.c','User/pid.c','User/app_storage.c']
for name in ['control_refactor','moving_capture','moving_control','capture_control_isolation']:
    executable=ROOT/'build'/f'test_{name}.exe'
    defs=['-DCOMM_SERVO_FAKE_H'] if name=='control_refactor' else []
    subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror',*defs,'-DAPP_DEBUG_SAMPLES=4',
        '-Itests/debug_stubs','-IUser',f'tests/test_{name}.c',*sources,'-lm','-o',str(executable)],cwd=ROOT,check=True)
    subprocess.run([str(executable)],cwd=ROOT,check=True)
subprocess.run([sys.executable,'-X','utf8','-m','unittest','discover','-s','tests','-p','test_*.py','-v'],cwd=ROOT,check=True)
