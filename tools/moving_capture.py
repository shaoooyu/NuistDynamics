"""NDX1 low-rate records. All tick/ms values are MCU time, never host interpolation."""
import math
import struct

MOTION, SLOW, EVENT, AUX_END = 6, 7, 8, 9
BIAS = 10
PERIODIC = 11
MOMENTUM = 12
EQUILIBRIUM = 13
FAST = 14
LAYOUTS = {MOTION: struct.Struct('<IIffIIffI'), SLOW: struct.Struct('<IIfffI'),
           EVENT: struct.Struct('<6I'), AUX_END: struct.Struct('<4I'), BIAS: struct.Struct('<II7fII'),
           PERIODIC: struct.Struct('<II7fII'), MOMENTUM: struct.Struct('<II8fI'), EQUILIBRIUM: struct.Struct('<II8fI'), FAST: struct.Struct('<II8fI')}
HEADERS = {
    FAST: 'tick,ms,beta_rad,uncompensated_nm,candidate_nm,applied_nm,shadow_total_nm,moving_candidate_rad,moving_rate_rad_s,blend,flags',
    EQUILIBRIUM: 'tick,ms,beta_rad,body_term_rad,wheel_term_rad,residual_rad,target_rad,candidate_rad,applied_rad,wheel_lp_rad_s,flags',
    MOTION: 'tick,ms,rear_target_rpm,rear_actual_rpm,rear_age_ms,flags,steer_command_rad,steer_actual_rad,steer_command_age_ms',
    SLOW: 'tick,ms,slow_applied_rad,slow_wheel_rad_s,slow_quiet_ms,slow_flags',
    EVENT: 'tick,ms,event,a,b,c',
    BIAS: 'tick,ms,mean_rad_s,continuous_lp_rad_s,window_s,covered_turns,proposal_rate_rad_s,proposal_delta_rad,proposal_reference_rad,flags,resets',
    PERIODIC: 'tick,ms,phase_rad,periodic_angle_rad,periodic_rate_rad_s,transfer_angle_rad,candidate_nm,applied_nm,prediction_error_ratio,flags,cycles',
    MOMENTUM: 'tick,ms,mean_rpm,trend_rpm_s,positive_margin_rpm,negative_margin_rpm,outward_horizon_s,gain,candidate_rate_rad_s,applied_rate_rad_s,flags',
}


class AuxiliaryDecoder:
    def __init__(self, motion=None, slow=None, events=None, required=False, bias=None, periodic=None, momentum=None, equilibrium=None, fast=None):
        self.files = {MOTION: motion, SLOW: slow, EVENT: events, BIAS: bias, PERIODIC: periodic, MOMENTUM: momentum, EQUILIBRIUM: equilibrium, FAST: fast}
        self.fast_declared = False
        self.fast_algorithm = None
        self.last_fast = None
        self.equilibrium_declared = False
        self.equilibrium_algorithm = None
        self.last_equilibrium = None
        self.momentum_declared = False
        self.last_momentum = None
        self.periodic_declared = False
        self.periodic_algorithm = None
        self.bias_declared = False
        self.bias_control = False
        self.bias_version = 0
        self.bias_algorithm = None
        self.required = required
        self.metadata = False
        self.counts = {kind: 0 for kind in HEADERS}
        self.last_tick = {}
        self.end = None
        for kind, file in self.files.items():
            if file is not None:
                file.write((HEADERS[kind] + '\r\n').encode('ascii'))

    def meta(self, payload):
        if not payload.startswith(b'# moving_v1 '):
            return
        if self.metadata:
            raise ValueError('Duplicate moving metadata')
        fields = dict(p.split('=', 1) for p in payload.decode('ascii').split() if '=' in p)
        expected = dict(main_hz='500', motion_hz='20', slow_hz='10', event_max_hz='10',
                        aux_frame_bytes='64', rear_axis='foc_shaft', steering='host_command',
                        actual_steering='unavailable')
        if any(fields.get(k) != v for k, v in expected.items()):
            raise ValueError('Unsupported moving metadata')
        if 'fast' in fields:
            contract = dict(fast_hz='10',fast_limit_nm='0.6')
            if fields['fast']=='momentum_fast_v1':
                contract.update(fast_fc='1.6',fast_gain='0.65')
            elif fields['fast']=='momentum_fast_v2':
                contract.update(fast_profile='config')
            elif fields['fast']=='momentum_fast_v3':
                contract.update(fast_profile='config',fast_lead_profile='3',fast_lead_gain='0.5',fast_lead_hz='4')
            else:
                raise ValueError('Unsupported fast algorithm')
            if any(fields.get(k)!=v for k,v in contract.items()):
                raise ValueError('Unsupported fast metadata')
            self.fast_declared=True
            self.fast_algorithm=fields['fast']
        if 'momentum' in fields:
            if fields['momentum'] != 'reserve_reference_v1' or fields.get('momentum_hz') != '10':
                raise ValueError('Unsupported momentum metadata')
            self.momentum_declared = True
        if 'equilibrium' in fields:
            if (fields['equilibrium'] not in ('momentum_equilibrium_v1','momentum_equilibrium_v2','momentum_equilibrium_v3') or fields.get('equilibrium_hz') != '10' or
                fields.get('eq_jg') != '0.052483054085' or fields.get('eq_jwg') != '0.000143251770164'):
                raise ValueError('Unsupported equilibrium metadata')
            self.equilibrium_declared = True
            self.equilibrium_algorithm = fields['equilibrium']
        if 'periodic' in fields:
            if fields['periodic'] not in ('harmonic_damping_v1','harmonic_damping_v2') or fields.get('periodic_hz')!='10':
                raise ValueError('Unsupported periodic metadata')
            self.periodic_declared = True
            self.periodic_algorithm = fields['periodic']
        if 'bias' in fields:
            versions={'two_turn_shadow_v1':1,'two_turn_control_v2':2,'two_turn_control_v3':3}
            if fields['bias'] not in versions:
                raise ValueError('Unsupported moving bias metadata')
            self.bias_version=versions[fields['bias']]
            self.bias_algorithm=fields['bias']
            self.bias_control=self.bias_version>=2
            bias_contract = dict(bias=self.bias_algorithm, bias_hz='10', bias_bucket_ms='40',
                                 bias_turns='2', bias_min_rpm='15', bias_max_rpm='60', bias_settle_ms='1000')
            if self.bias_control:
                bias_contract.update(bias_rate_gate_dps='2', bias_angle_gate_deg='0.75',
                    bias_tracking_fraction='0.15', bias_tracking_floor_rpm='2', bias_stop_rpm='2', bias_stop_ms='1000')
            if self.bias_version>=3:
                bias_contract.update(bias_actual_min_rpm='2',bias_max_window_s='10',
                    bias_hold_fraction='0.25',bias_hold_floor_rpm='4')
            if any(fields.get(k) != v for k, v in bias_contract.items()):
                raise ValueError('Unsupported moving bias metadata')
            self.bias_declared = True
        self.metadata = self.required = True

    def feed(self, kind, payload):
        if not self.metadata or self.end is not None:
            raise ValueError('Auxiliary data outside declared moving stream')
        values = LAYOUTS[kind].unpack(payload)
        if kind == AUX_END:
            self.end = dict(zip(('produced', 'sent', 'dropped', 'events_suppressed'), values))
            if self.end['produced'] != self.end['sent'] + self.end['dropped']:
                raise ValueError('Inconsistent auxiliary END totals')
            if self.end['sent'] < sum(self.counts.values()):
                raise ValueError('Auxiliary END has fewer rows than received')
            return
        tick = values[0]
        if tick < self.last_tick.get(kind, 0) or (kind != EVENT and tick == self.last_tick.get(kind, -1)):
            raise ValueError('Nonmonotonic auxiliary sample')
        if kind == MOTION:
            flags = values[5]
            if flags & ~127:
                raise ValueError('Unknown motion flags')
            for bit, index in ((4, 2), (2, 3), (16, 6), (32, 7)):
                if bool(flags & bit) != math.isfinite(values[index]):
                    raise ValueError('Motion validity/value mismatch')
        elif kind == SLOW:
            if values[5] & ~511 or not all(math.isfinite(v) for v in values[2:5]):
                raise ValueError('Invalid slow telemetry')
        elif kind == BIAS:
            if not self.bias_declared:
                raise ValueError('Moving bias frame without metadata')
            flags = values[9]
            if (flags & ~(0xffffff if self.bias_version>=3 else 0xfffff if self.bias_control else 0x1ffff) or
                (self.bias_version>=3 and flags & 8 and flags & (1048576|2097152|4194304|8388608)) or
                (self.bias_version>=3 and flags & 4 and (values[4]>10.0001 or flags & (16|32|64|128|512|1048576|2097152|8388608))) or
                (flags & 262144 and not flags & 131072) or
                (self.bias_control and flags & 8 and not flags & 131072) or
                bool(flags & 4) != math.isfinite(values[2]) or
                bool(flags & 2) != math.isfinite(values[3]) or
                not all(math.isfinite(v) for v in values[4:9]) or
                values[4] < 0 or not 0 <= values[5] <= 2.001 or
                (not flags & 4 and not math.isnan(values[2])) or
                (not flags & 2 and not math.isnan(values[3])) or
                (flags & 4 and (flags & 3 != 3 or values[4] <= 0 or abs(values[5]-2) > .001)) or
                (flags & 8 and (not flags & 4 or flags & (1024|32768)))):
                raise ValueError('Invalid moving bias telemetry')
        elif kind == FAST:
            flags=values[10]
            if (not self.fast_declared or flags & ~8191 or
                not all(math.isfinite(v) for v in values[2:10]) or
                (flags and not flags & 1) or (flags & 2 and flags & 4) or
                (not flags and any(v!=0 for v in values[2:10])) or
                max(abs(values[4]),abs(values[5]))>.60001 or abs(values[6])>1.60001 or
                not 0<=values[9]<=1.00001 or (not flags & 4 and values[5]!=0) or
                (flags & 512 and flags & 1024) or abs(values[8])>math.radians(.0501)):
                raise ValueError('Invalid fast telemetry')
            self.last_fast=dict(zip(HEADERS[FAST].split(','),values))
        elif kind == EQUILIBRIUM:
            flags=values[10]
            v3=self.equilibrium_algorithm=='momentum_equilibrium_v3'
            v2=v3 or self.equilibrium_algorithm=='momentum_equilibrium_v2'
            blocked=(32|256|(0 if v3 and flags & 131072 else 2048)) if v2 else (32|64|128|256|2048)
            if (not self.equilibrium_declared or flags & ~(262143 if v3 else 131071 if v2 else 16383) or
                not all(math.isfinite(v) for v in values[2:10]) or
                (not flags and any(v!=0 for v in values[2:10])) or
                (flags and not flags & 1) or (flags & 2 and flags & 4) or
                (flags & 1 and not flags & (2|4)) or
                (flags & 16 and (not flags & 8 or flags & blocked)) or
                abs(values[5]) > math.radians(.2001) or abs(values[7]) > math.radians(1.2001 if v2 else .5001)):
                raise ValueError('Invalid equilibrium telemetry')
            self.last_equilibrium=dict(zip(HEADERS[EQUILIBRIUM].split(','),values))
        elif kind == MOMENTUM:
            flags = values[10]
            if (not self.momentum_declared or flags & ~65535 or
                not all(math.isfinite(values[i]) for i in (2,3,4,5,7,8,9)) or
                min(values[4:6]) < 0 or flags & 4 and flags & 8 or
                (flags and not flags & 1) or
                (flags & 1 and not 1 <= values[7] <= 2.00001) or
                (not flags and any(values[i] != 0 for i in (2,3,4,5,7,8,9))) or
                (flags & 16384 and (not flags & 2 or not math.isfinite(values[6]) or values[6] < 0)) or
                (not flags & 16384 and not math.isnan(values[6])) or
                (flags & 32 and (not flags & 8 or not flags & 2 or flags & 64 or values[7] <= 1)) or
                (flags & 64 and (values[8] != 0 or values[9] != 0)) or
                max(abs(values[8]), abs(values[9])) > math.radians(.0101)):
                raise ValueError('Invalid momentum telemetry')
            self.last_momentum = dict(zip(HEADERS[MOMENTUM].split(','), values))
        elif kind == PERIODIC:
            flags=values[9]
            if (not self.periodic_declared or flags & ~1023 or
                not all(math.isfinite(v) for v in values[2:9]) or
                not 0<=values[2]<6.284 or values[8]<0 or
                abs(values[6])>.050001 or abs(values[7])>.050001 or
                (flags & 8 and not flags & 4) or
                (not flags & 16 and values[7]!=0) or
                (values[7]!=0 and (not flags & 8 or flags & (32|512))) or
                (flags & 16 and abs(values[6]-values[7])>1e-7)):
                raise ValueError('Invalid periodic telemetry')
        elif values[2] not in (1, 2, 3, 4, 6):
            raise ValueError('Unknown moving event')
        self.last_tick[kind] = tick
        self.counts[kind] += 1
        file = self.files[kind]
        if file is not None:
            file.write((','.join(format(v, '.9g') if isinstance(v, float) else str(v)
                                 for v in values) + '\r\n').encode('ascii'))

    def quality(self):
        received = sum(self.counts.values())
        missing = None if self.end is None else self.end['sent'] - received
        result = dict(required=self.required, metadata_received=self.metadata,
                    received_motion=self.counts[MOTION], received_slow=self.counts[SLOW],
                    received_events=self.counts[EVENT], end=self.end, unavailable_transmitted=missing,
                    complete_without_loss=bool(self.metadata and self.end and missing == 0 and
                                              self.end['dropped'] == 0 and self.end['events_suppressed'] == 0))
        if self.bias_declared:
            result.update(bias_declared=True, received_bias=self.counts[BIAS])
            if self.bias_control:
                result['bias_algorithm'] = self.bias_algorithm or 'two_turn_control_v2'
        if self.periodic_declared:
            result.update(periodic_algorithm=self.periodic_algorithm,received_periodic=self.counts[PERIODIC])
        if self.momentum_declared:
            result.update(momentum_algorithm='reserve_reference_v1', received_momentum=self.counts[MOMENTUM])
        if self.fast_declared:
            result.update(fast_algorithm=self.fast_algorithm,received_fast=self.counts[FAST])
        if self.equilibrium_declared:
            result.update(equilibrium_algorithm=self.equilibrium_algorithm,received_equilibrium=self.counts[EQUILIBRIUM])
        return result
