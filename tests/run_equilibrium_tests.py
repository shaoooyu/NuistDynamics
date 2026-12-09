"""Build current kernel/UI/capture fixtures; run reference and protocol regressions."""
from pathlib import Path
import subprocess,sys
ROOT=Path(__file__).resolve().parents[1]
kernel=['User/app_balance.c','User/app_observer.c','User/pid.c']
owner=['User/app_debug.c','User/app_capture.c','User/app_config.c','User/app_control.c','User/app_fault.c',
       'User/app_moving_bias.c','User/app_identify.c','User/app_storage.c',*kernel]
cases=[('fast_balance',[],kernel),('fast_balance_disabled',['-DAPP_FAST_BALANCE_ENABLE=0'],kernel),('eq_moving_disabled',['-DAPP_EQ_MOVING_ENABLE=0'],kernel),('equilibrium',[],kernel),('equilibrium_disabled',['-DAPP_EQUILIBRIUM_ENABLE=0'],kernel),
       ('lqr',[],kernel),('slow_reference',[],kernel),('momentum',[],kernel),
       ('control_refactor',['-DCOMM_SERVO_FAKE_H','-Itests/debug_stubs'],owner),
       ('ui_refactor',['-Itests/ui_stubs'],[p for p in owner if p not in ['User/app_debug.c','User/app_capture.c']]),
       ('moving_capture',['-Itests/debug_stubs'],owner),('moving_control',['-Itests/debug_stubs'],owner),
       ('capture_control_isolation',['-Itests/debug_stubs'],owner)]
cases += [('reference_guard', [], ['User/app_observer.c', 'User/pid.c']),
          ('feedback_redesign', [], kernel),
          ('fast_lead', [], ['User/app_observer.c', 'User/pid.c']),
          ('observer', [], ['User/app_observer.c']), ('observer_hold', [], ['User/app_observer.c'])]
for name,defs,sources in cases:
    source='fast_balance' if name in ('fast_balance_disabled','eq_moving_disabled') else 'equilibrium' if name=='equilibrium_disabled' else name
    exe=ROOT/'build'/f'test_{name}.exe'
    print('BUILD/RUN',name,flush=True)
    subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-DAPP_DEBUG_SAMPLES=4','-IUser',*defs,f'tests/test_{source}.c',*sources,'-lm','-o',str(exe)],cwd=ROOT,check=True)
    subprocess.run([str(exe)],cwd=ROOT,check=True)
sys.path.insert(0,str(ROOT/'tests'))
import unittest
suite=unittest.defaultTestLoader.loadTestsFromNames(['test_fast_capture','test_equilibrium_capture','test_lqr_capture','test_momentum_capture',
    'test_config_refactor','test_bike','test_moving_capture','test_moving_commands','test_legacy_periodic_capture','test_record_identification',
    'test_observer_replay','test_observer_capture'])
result=unittest.TextTestRunner(verbosity=2).run(suite)
if not result.wasSuccessful():sys.exit(1)
print(f'{len(cases)} C suites/variants + {result.testsRun} Python tests PASS',flush=True)
