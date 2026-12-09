"""Offline sizing estimate; no hardware access or firmware changes."""
from pathlib import Path
import csv
import io
import json
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
MASS, HEIGHT, GRAVITY = 10.0, 0.3, 9.81
KT, WHEEL_J = 0.032, 0.006632096
BODY_J = [1.0, 1.5]  # Assumed, not measured; m*h*h alone is 0.9.
RECOVERY_S = 0.5


def recovery(degrees, body_j):
    """Prescribed cubic lean trajectory, initially/finally at rest.

    Effective body roll inertia excludes independently spinning axial inertia.
    Wheel torque u is positive for increasing wheel angular momentum:
    body_j * theta_ddot = mgh*sin(theta) - u.
    No steering, friction, flex, delay, saturation or external disturbance.
    """
    t = np.linspace(0, RECOVERY_S, 10001)
    s = t / RECOVERY_S
    a = math.radians(degrees)
    theta = a * (1 - 3*s*s + 2*s*s*s)
    acceleration = a * (-6 + 12*s) / RECOVERY_S**2
    torque = MASS * GRAVITY * HEIGHT * np.sin(theta) - body_j * acceleration
    momentum = np.r_[0.0, np.cumsum((torque[:-1] + torque[1:]) * np.diff(t)/2)]
    return t, torque, momentum


rows = []
for deg in [0.5, 1, 3, 5, 10]:
    gravity_torque = MASS * GRAVITY * HEIGHT * math.sin(math.radians(deg))
    dynamic = []
    for inertia in BODY_J:
        _, torque, momentum = recovery(deg, inertia)
        dynamic.append({"body_j": inertia,
                        "peak_torque_nm": float(np.max(np.abs(torque))),
                        "peak_added_momentum_nms": float(np.max(np.abs(momentum))),
                        "final_added_momentum_nms": float(momentum[-1])})
    rows.append({"lean_deg": deg, "gravity_nm": gravity_torque,
                 "gravity_iq_a": gravity_torque/KT, "recovery": dynamic})

capacity = []
for rpm in [600, 1500, 3000, 6000]:
    speed = rpm * math.pi/30
    h = WHEEL_J * speed
    capacity.append({"rpm": rpm, "momentum_nms": h, "energy_j": WHEEL_J*speed**2/2,
                     "seconds_from_rest_at_0_384_nm": h/0.384,
                     "seconds_from_rest_at_3_nm": h/3,
                     "seconds_from_rest_at_5_nm": h/5})

captures = []
for path in sorted((ROOT/'experiments/2026-10-26_torque/raw').glob('*.csv')):
    lines = path.read_text(encoding='utf-8-sig').splitlines()
    data = list(csv.DictReader(io.StringIO('\n'.join(x for x in lines if not x.startswith('#')))))
    driven = [r for r in data if int(r['stage']) == 1 and int(r['flags']) & 128]
    if not driven:
        continue
    start, target = int(driven[0]['ms']), int(driven[0]['target_ma'])
    first95 = next((int(r['ms'])-start for r in driven
                    if int(r['iq_ma']) * (1 if target > 0 else -1) >= abs(target)*0.95), None)
    captures.append({"file": path.name, "target_ma": target,
                     "first_observed_95_percent_after_first_drive_feedback_ms": first95})

summary = {"assumptions": {"mass_kg": MASS, "height_m": HEIGHT,
            "kt_nm_per_a": KT, "wheel_j": WHEEL_J, "body_j_assumed": BODY_J,
            "recovery_s": RECOVERY_S}, "lean_requirements": rows,
           "wheel_capacity": capacity, "existing_capture_observations": captures}
(OUT/'estimate.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')

plt.rcParams.update({'font.size': 10})
fig, axs = plt.subplots(1, 3, figsize=(15, 4.5), layout='constrained')
angles = np.linspace(0, 6, 200)
gravity = MASS * GRAVITY * HEIGHT * np.sin(np.radians(angles))
axs[0].plot(angles, gravity, label='Gravity only', color='#2463a5')
axs[0].fill_between(angles, gravity + 6*BODY_J[0]*np.radians(angles)/RECOVERY_S**2,
                    gravity + 6*BODY_J[1]*np.radians(angles)/RECOVERY_S**2,
                    color='#e19b36', alpha=.5, label='0.5 s recovery peak, J=1.0-1.5')
axs[0].axhline(.384, color='#b53535', linestyle='--', label='12 A estimate: 0.384 Nm')
axs[0].set(xlabel='Initial lean (deg)', ylabel='Torque (Nm)', title='Torque requirement')
axs[0].legend(fontsize=8)
for deg, color in [(3, '#2463a5'), (5, '#c16a20')]:
    t, torque, momentum = recovery(deg, 1.2)
    axs[1].plot(t, torque, label=f'{deg} deg, J=1.2', color=color)
    axs[2].plot(t, momentum, label=f'{deg} deg recovery', color=color)
axs[1].axhline(.384, linestyle='--', color='#b53535')
axs[1].axhline(-.384, linestyle='--', color='#b53535')
axs[1].set(xlabel='Time (s)', ylabel='Torque (Nm)', title='Prescribed recovery: torque')
axs[1].legend(fontsize=8)
for rpm, color in [(600, '#b53535'), (1500, '#777777'), (3000, '#777777')]:
    axs[2].axhline(WHEEL_J*rpm*math.pi/30, color=color, linestyle='--', label=f'{rpm} rpm capacity from rest')
axs[2].set(xlabel='Time (s)', ylabel='Added wheel momentum (Nms)', title='Prescribed recovery: momentum')
axs[2].legend(fontsize=8)
for ax in axs:
    ax.grid(alpha=.2)
fig.suptitle('10 kg, 0.3 m CoM | sizing model, not a validated closed-loop simulation')
fig.savefig(OUT/'sizing.png', dpi=180)
plt.close(fig)
print(json.dumps(summary, indent=2))
