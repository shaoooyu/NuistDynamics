import io
from pathlib import Path
import struct
import sys
import unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from moving_capture import AuxiliaryDecoder,PERIODIC,LAYOUTS
from config_contract import ConfigMetadata, FIELDS, FIELDS_V8, FIELDS_V9, FIELDS_V10, FIELDS_V11, FIELDS_V12, FIELDS_V13, FIELDS_V14, FIELDS_V15, FIELDS_V16, field_scale
import bike

class PeriodicTests(unittest.TestCase):
    def test_legacy_v8_and_current_v9_config_digests(self):
        for version, fields in ((8, FIELDS_V8), (9, FIELDS_V9), (10, FIELDS_V10), (11, FIELDS_V11), (12, FIELDS_V12), (13,FIELDS_V13), (14,FIELDS_V14), (15,FIELDS_V15), (16,FIELDS_V16), (17,FIELDS)):
            digest = 2166136261
            rows = []
            for name in fields:
                value = 2.0 if name == 'periodic.mode' else 1.0
                bits = struct.unpack('<I', struct.pack('<f', value))[0]
                for byte in struct.pack('<I', bits):
                    digest = ((digest ^ byte) * 16777619) & 0xffffffff
                rows.append(f'# cfg {name}={value * field_scale(name):.9g} bits={bits:08x}')
            config = ConfigMetadata()
            config.feed(f'# config version={version} revision=1 id={digest:08x} fields={len(fields)}')
            for row in rows:
                config.feed(row)
            self.assertTrue(config.complete())
            self.assertEqual('periodic.mode' in config.values, version == 8)
        self.assertEqual(len(FIELDS_V11),54)
        self.assertEqual(len(FIELDS_V12), 60)
        self.assertEqual(len(FIELDS_V13), 61)
        self.assertEqual(len(FIELDS_V14), 62)
        self.assertEqual(len(FIELDS_V15), 64)
        self.assertEqual(len(FIELDS), 66)

    def test_validation_algorithm_version_is_preserved(self):
        prefix=b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
        for version in ('harmonic_damping_v1','harmonic_damping_v2'):
            d=AuxiliaryDecoder()
            d.meta(prefix+f'periodic={version} periodic_hz=10'.encode())
            self.assertEqual(d.quality()['periodic_algorithm'],version)
        with self.assertRaises(ValueError):
            AuxiliaryDecoder().meta(prefix+b'periodic=harmonic_damping_v99 periodic_hz=10')
    def test_strict_periodic_states(self):
        def feed(flags,candidate=0,applied=0,phase=1):
            d=AuxiliaryDecoder();d.metadata=d.periodic_declared=True
            d.feed(PERIODIC,LAYOUTS[PERIODIC].pack(1,2,phase,0,0,0,candidate,applied,.4,flags,2))
        feed(1|4|8,.01,0);feed(1|4|8|16,.01,.01);feed(1|16|32)
        for flags,candidate,applied in [(1|4|8,.01,.01),(1|16,.01,.01),(1|4|8|16|32,.01,.01),(1|4|8|16,.06,.06),(1|4|8|16,.01,.02),(1|8,0,0),(2048,0,0)]:
            with self.assertRaises(ValueError):feed(flags,candidate,applied)
        with self.assertRaises(ValueError):feed(1,phase=float('nan'))
        d=AuxiliaryDecoder();d.metadata=True
        with self.assertRaises(ValueError):d.feed(PERIODIC,LAYOUTS[PERIODIC].pack(1,2,0,0,0,0,0,0,0,0,0))
    def test_cli_modes_and_backward_config(self):
        for assignment in ('periodic=shadow', 'periodic=on', 'periodic.damping=3'):
            with self.assertRaises(ValueError):bike.assignments([assignment])
        d=CaptureDecoder(io.BytesIO())
        path=next((ROOT/'experiments/2026-11-19_moving_reference_v3').glob('*V3_20_30_20*.bin'),None)
        if path is None:self.skipTest('Local measured v7 recording unavailable')
        with path.open('rb') as f:
            while chunk:=f.read(65536):d.feed(chunk)
        self.assertEqual(d.config.header['version'],'7')
        self.assertTrue(d.config.complete())
        self.assertNotIn('periodic.mode',d.config.values)

if __name__=='__main__':unittest.main()
