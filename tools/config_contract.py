"""Current configuration v17; v5-v16 decode compatibility. IDs hash canonical SI float words."""
import math
import struct

FIELDS = []
for loop, limit in zip(('speed','angle','rate'),('speed_trim_rad','rate_ref_rad_s','torque_nm')):
    FIELDS += [f'pid.{loop}.{term}' if term!='output_limit' else f'limit.{limit}'
               for term in ('kp','ki','kd','output_limit','integral_limit','d_cutoff_hz','terms')]
FIELDS += ['reference.trim_deg','limit.roll_ref_rad','dynamic.mode','dynamic.k','dynamic.w',
           'dynamic.rate_high','dynamic.rate_low','dynamic.cutoff_hz','filter.rate.mode',
           'filter.rate.cutoff_hz','limit.wheel_rpm']
FIELDS_V5 = FIELDS.copy()
FIELDS += ['slow.mode','slow.ki','slow.cutoff_hz','slow.limit_deg','slow.slew_deg_s',
           'slow.rate_gate_deg_s','slow.angle_gate_deg','slow.quiet_ms']
FIELDS_V6 = FIELDS.copy()
FIELDS += ['observer.mode','observer.cutoff_hz','observer.limit_deg','observer.slew_deg_s',
           'observer.bias_ki','observer.bias_limit_deg_s','observer.motion_gate_deg_s','observer.quiet_ms']
FIELDS_V7 = FIELDS.copy()
FIELDS_V8 = FIELDS_V7 + ['periodic.mode','periodic.damping','periodic.limit_nm']
FIELDS_V9 = FIELDS.copy()
FIELDS += ['momentum.mode','momentum.start_fraction','momentum.full_fraction','momentum.gain_max','momentum.slew_max_deg_s']
FIELDS_V10 = FIELDS.copy()
FIELDS += ['lqr.mode']
FIELDS_V11 = FIELDS.copy()
FIELDS += ['equilibrium.mode','equilibrium.cutoff_hz','equilibrium.ki','equilibrium.limit_deg',
           'equilibrium.slew_deg_s','equilibrium.residual_limit_deg']
FIELDS_V12 = FIELDS.copy()
FIELDS += ['lqr.wheel_scale']
FIELDS_V13 = FIELDS.copy()
FIELDS += ['lqr.response_scale']
FIELDS_V14 = FIELDS.copy()
FIELDS += ['fast.mode','equilibrium.moving_mode']
FIELDS_V15 = FIELDS.copy()
FIELDS += ['fast.profile']
FIELDS_V16 = FIELDS.copy()
FIELDS += ['lqr.feedback_profile']
DEG_FIELDS = {'reference.trim_deg','slow.limit_deg','slow.slew_deg_s','slow.rate_gate_deg_s','slow.angle_gate_deg',
              'observer.limit_deg','observer.slew_deg_s','observer.bias_limit_deg_s','observer.motion_gate_deg_s',
              'momentum.slew_max_deg_s','equilibrium.limit_deg','equilibrium.slew_deg_s','equilibrium.residual_limit_deg'}
def field_scale(name): return 57.2957795131 if name in DEG_FIELDS else 1

class ConfigMetadata:
    def __init__(self):
        self.header = None
        self.values = {}
        self.bits = {}
        self.required = False
        self.fields = FIELDS_V5
    def feed(self, line):
        if 'config_version=' in line:
            self.required = True
        if line.startswith('# config '):
            if self.header is not None: raise ValueError('Duplicate config header')
            self.required = True
            self.header = dict(t.split('=',1) for t in line.split() if '=' in t)
            version=self.header.get('version')
            versions={str(v):fields for v,fields in enumerate((FIELDS_V5,FIELDS_V6,FIELDS_V7,FIELDS_V8,
                FIELDS_V9,FIELDS_V10,FIELDS_V11,FIELDS_V12,FIELDS_V13,FIELDS_V14,FIELDS_V15,FIELDS_V16,FIELDS),5)}
            self.fields=versions.get(version,[])
            if version not in versions or self.header.get('fields')!=str(len(self.fields)):
                raise ValueError('Unsupported config version/field count')
        elif line.startswith('# cfg '):
            self.required = True
            tokens = line.split()
            if (len(tokens)!=4 or tokens[2].count('=')!=1 or
                    not tokens[3].startswith('bits=') or tokens[3].count('=')!=1):
                raise ValueError('Malformed config field line (possible transport corruption): '+repr(line))
            name, value = tokens[2].split('=',1)
            if not self.header or name not in self.fields or name in self.values: raise ValueError('Unknown/duplicate config field: '+name)
            words = dict(t.split('=',1) for t in tokens[3:])
            if len(words['bits'])!=8 or any(c not in '0123456789abcdefABCDEF' for c in words['bits']):
                raise ValueError('Malformed config bits: '+repr(line))
            bits = int(words['bits'],16)
            si = struct.unpack('<f', struct.pack('<I',bits))[0]
            value = float(value)
            scale = field_scale(name)
            if not math.isfinite(si) or not math.isfinite(value) or not math.isclose(si*scale,value,rel_tol=2e-7,abs_tol=1e-10):
                raise ValueError('Config value/bits mismatch: '+name)
            self.bits[name] = 0 if si==0 else bits
            self.values[name] = value
        if self.header and len(self.values)==len(self.fields):
            h=2166136261
            for name in self.fields:
                for b in struct.pack('<I',self.bits[name]): h=((h^b)*16777619)&0xffffffff
            if f'{h:08x}' != self.header['id'].lower(): raise ValueError('Config digest mismatch')
    def complete(self):
        return not self.required or self.header is not None and len(self.values)==len(self.fields)


def parameter_commands(*, dynamic=None, rate_filter=None, observer=None):
    """One apply/save for a complete requested configuration; no implicit changes."""
    edits=[]
    if dynamic is not None: edits.append(f'param set dynamic.mode {dynamic}')
    if rate_filter is not None: edits.append(f'param set filter.rate.mode {rate_filter}')
    if observer is not None: edits.append(f'param set observer.mode {observer}')
    return ['param begin',*edits,'param apply'] if edits else []


def configure_port(port, *, dynamic=None, rate_filter=None, observer=None, clock=None):
    """Single-reader STOP transaction and full readback before capture starts."""
    import time
    from debug_binary import WireDecoder
    clock = clock or time.monotonic
    decoder = WireDecoder()
    snapshot = ConfigMetadata()
    commands=parameter_commands(dynamic=dynamic,rate_filter=rate_filter,observer=observer)+['param show']
    for i, command in enumerate(commands):
        request=8800+i
        port.write(f'@{request} {command}\n'.encode())
        deadline=clock()+10
        done=False
        while clock()<deadline and not done:
            for kind,payload in decoder.feed(port.read(4096)):
                if kind!=0: raise ValueError('Existing binary stream; stop/drain capture first')
                line=payload.decode('ascii').strip()
                if command=='param show': snapshot.feed(line)
                if line.startswith(f'# R id={request} '):
                    fields=dict(t.split('=',1) for t in line.split() if '=' in t)
                    if fields.get('result')=='error': raise ValueError('Configuration rejected: '+line)
                    done=fields.get('result')==('end' if command=='param show' else 'ok')
        if not done: raise TimeoutError('Configuration acknowledgement timed out: '+command)
    if not snapshot.header or not snapshot.complete(): raise ValueError('Incomplete config readback')
    for name, mode in (('dynamic.mode',dynamic),('filter.rate.mode',rate_filter),('observer.mode',observer)):
        if mode is not None and snapshot.values[name] != {'off':0,'shadow':1,'on':2}[mode]:
            raise ValueError('Configuration readback mismatch: '+name)
    return snapshot
