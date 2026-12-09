"""Focused flywheel driver, real control/CAN, UI and storage regressions."""
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONTROL = [f"User/{name}.c" for name in (
    "app_config", "app_control", "app_fault", "app_balance", "app_observer",
    "app_moving_bias", "app_identify", "pid", "app_storage")]
CASES = [
    ("driver_motor", ["-Itests/motor_stubs", "-Itests/foc_stubs", "-IUser",
                      "tests/test_driver_motor.c"]),
    ("foc_integration", ["-Itests/motor_stubs", "-Itests/foc_stubs", "-IUser",
                         "tests/test_foc_integration.c", "User/app_identify.c",
                         "User/app_observer.c",
                         "tests/capture_status_fake.c"]),
]
CASES += [(name + "_reversed", ["-DMOTOR_REACTION_SIGN=-1", *args])
          for name, args in CASES.copy()]
CASES += [
    ("flywheel_ui", ["-Itests/ui_stubs", "-IUser", "tests/test_flywheel_ui.c", *CONTROL]),
    ("control_refactor", ["-DAPP_DEBUG_SAMPLES=4", "-Itests/debug_stubs", "-IUser",
                          "tests/test_control_refactor.c", "User/app_debug.c",
                          "User/app_capture.c", *CONTROL]),
]
for name, args in CASES:
    binary = ROOT / "build" / f"test_{name}.exe"
    binary.parent.mkdir(exist_ok=True)
    print("BUILD / RUN", name, flush=True)
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", *args,
                    "-lm", "-o", str(binary)], cwd=ROOT, check=True)
    subprocess.run([str(binary)], cwd=ROOT, check=True)
print(f"Passed {len(CASES)} flywheel stop suites/variants.")
