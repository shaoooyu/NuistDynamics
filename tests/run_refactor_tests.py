"""Build fresh host binaries, run behavior suites and retained historical Python tests."""
import subprocess
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
COMMON=['gcc','-std=c11','-Wall','-Wextra','-Werror']
CONTROL=['User/app_config.c','User/app_control.c','User/app_fault.c','User/app_balance.c','User/app_observer.c','User/app_moving_bias.c','User/app_identify.c','User/pid.c','User/app_storage.c']
CASES=[
 ('equilibrium',['-IUser','tests/test_equilibrium.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('equilibrium_disabled',['-DAPP_EQUILIBRIUM_ENABLE=0','-IUser','tests/test_equilibrium.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('lqr',['-IUser','tests/test_lqr.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('lqr_disabled',['-DAPP_LQR_ENABLE=0','-IUser','tests/test_lqr.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('momentum',['-IUser','tests/test_momentum.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('momentum_disabled',['-DAPP_MOMENTUM_ENABLE=0','-IUser','tests/test_slow_reference.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('moving_bias',['-DAPP_MOVING_REFERENCE_ENABLE=0','-IUser','tests/test_moving_bias.c','User/app_moving_bias.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('moving_bias_disabled',['-DAPP_MOVING_BIAS_SHADOW_ENABLE=0','-IUser','tests/test_moving_bias.c','User/app_moving_bias.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('slow_reference',['-IUser','tests/test_slow_reference.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('uart_pipeline',['-Itests/uart_stubs','-IUser','tests/test_uart_pipeline.c']),
 ('refactor_kernel',['-IUser','tests/test_refactor_kernel.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('observer',['-IUser','tests/test_observer.c','User/app_observer.c']),
 ('observer_hold',['-IUser','tests/test_observer_hold.c','User/app_observer.c']),
 ('observer_disabled',['-DAPP_OBSERVER_ENABLE=0','-IUser','tests/test_observer.c','User/app_observer.c']),
 ('refactor_dynamic_disabled',['-DAPP_DYNAMIC_ENABLE=0','-IUser','tests/test_refactor_kernel.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('refactor_filter_disabled',['-DAPP_RATE_FILTER_ENABLE=0','-IUser','tests/test_refactor_kernel.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('refactor_default_on',['-DAPP_DYNAMIC_DEFAULT_MODE=2','-DAPP_RATE_FILTER_DEFAULT_MODE=2','-IUser','tests/test_refactor_kernel.c','User/app_balance.c','User/app_observer.c','User/pid.c']),
 ('control_refactor',['-DAPP_DEBUG_SAMPLES=4','-Itests/debug_stubs','-IUser','tests/test_control_refactor.c','User/app_debug.c','User/app_capture.c',*CONTROL]),
 ('ui_refactor',['-Itests/ui_stubs','-IUser','tests/test_ui_refactor.c',*CONTROL]),
 ('app_control',['-Itests/ui_stubs','-IUser','tests/test_app_control.c','tests/capture_status_fake.c',*CONTROL]),
 ('app_identify',['-IUser','tests/test_app_identify.c','User/app_identify.c']),
 ('identify_disabled',['-DAPP_IDENTIFICATION_ENABLE=0','-IUser','tests/test_app_identify.c','User/app_identify.c']),
 ('driver_motor',['-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_driver_motor.c']),
 ('driver_motor_reversed',['-DMOTOR_REACTION_SIGN=-1','-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_driver_motor.c']),
 ('driver_motor_rear_reversed',['-DMOTOR_REAR_SIGN=-1','-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_driver_motor.c']),
 ('foc_integration',['-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_foc_integration.c','User/app_identify.c','User/app_observer.c','tests/capture_status_fake.c']),
 ('foc_integration_reversed',['-DMOTOR_REACTION_SIGN=-1','-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_foc_integration.c','User/app_identify.c','User/app_observer.c','tests/capture_status_fake.c']),
 ('foc_integration_rear_reversed',['-DMOTOR_REAR_SIGN=-1','-Itests/motor_stubs','-Itests/foc_stubs','-IUser','tests/test_foc_integration.c','User/app_identify.c','User/app_observer.c','tests/capture_status_fake.c']),
 ('foc_feedback',['tests/test_foc_can_feedback.c']),
 ('driver_key',['-Itests/key_stubs','-IUser','tests/test_driver_key.c','User/driver_key.c']),
 ('tft_ui',['-Itests/tft_stubs','-IUser','tests/test_tft_ui.c']),
]
for name,args in CASES:
    binary=ROOT/'build'/('test_'+name+'.exe')
    print('BUILD / RUN',name,flush=True)
    subprocess.run([*COMMON,*args,'-lm','-o',str(binary)],cwd=ROOT,check=True)
    subprocess.run([str(binary)],cwd=ROOT,check=True)
subprocess.run([sys.executable,'-X','utf8','-m','unittest','discover','-s','tests','-p','test_*.py','-v'],cwd=ROOT,check=True)
print(f'Passed {len(CASES)} C suites/variants and Python discovery.',flush=True)
