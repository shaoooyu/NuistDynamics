"""Offline consistency checks for schema-6 slow-reference telemetry."""
import numpy as np
from config_contract import ConfigMetadata


def audit_slow(lines, d, valid, continuous, wheel):
    cfg = ConfigMetadata()
    for line in lines:
        cfg.feed(line)
    if not cfg.complete():
        raise ValueError('Missing full configuration for slow-reference audit')
    limit = float(cfg.values['slow.limit_deg']) / 57.2957795131
    applied = d['slow_applied_rad']
    nxt = d['slow_next_rad']
    lp = d['slow_wheel_rad_s']
    flags = d['slow_flags'].astype(int)
    if not all(np.isfinite(d[k]).all() for k in ('slow_applied_rad','slow_next_rad','slow_wheel_rad_s','slow_candidate_nm','slow_quiet_ms')):
        raise ValueError('Nonfinite slow-reference telemetry')
    if np.any(np.maximum(abs(applied), abs(nxt)) > limit + 3e-6):
        raise ValueError('slow_reference_limit')
    errors = {}
    def check(name, diff, mask, tol=3e-6):
        value = float(np.max(abs(diff[mask]), initial=0))
        errors[name] = value
        if value > tol:
            raise ValueError(f'{name} mismatch: {value:.9g} > {tol}')
    # ON consumes the previous state.  Shadow has zero applied correction but
    # still evolves the diagnostic next state.
    if np.any(d['slow_applied_rad'][valid] != 0) and np.any(continuous):
        check('slow_applied_previous_state', applied[1:] - nxt[:-1], continuous)
    frozen = continuous & ((flags[1:] & (8|16|32)) != 0)
    if np.any(abs(nxt[1:][frozen] - nxt[:-1][frozen]) > 3e-6):
        raise ValueError('slow_frozen_state_changed')
    return dict(error_max=errors, limit_rad=limit,
                valid_samples=int(valid.sum()),
                updated_samples=int(np.count_nonzero(flags[valid] & 4)),
                frozen_samples=int(np.count_nonzero(flags[valid] & (8|16|32))),
                limit_samples=int(np.count_nonzero(flags[valid] & 128)),
                slew_limited_samples=int(np.count_nonzero(flags[valid] & 256)),
                correction_min_rad=float(np.min(applied[valid], initial=0)),
                correction_max_rad=float(np.max(applied[valid], initial=0)),
                wheel_lp_mean_rad_s=float(np.mean(lp[valid])) if valid.any() else 0.0)
