import csv
import io
import math
from pathlib import Path
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from moving_capture import AuxiliaryDecoder, MOMENTUM, LAYOUTS
from bike_view import display_progress
import bike

META = (b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 '
        b'aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
        b'momentum=reserve_reference_v1 momentum_hz=10')

class MomentumCaptureTests(unittest.TestCase):
    def test_real_firmware_sidecar_and_crc_accounting(self):
        raw = (ROOT/'build/moving_normal.bin').read_bytes()
        side = io.BytesIO()
        d = CaptureDecoder(io.BytesIO(), moving=True, momentum_file=side)
        for n in range(0, len(raw), 137):
            d.feed(raw[n:n+137])
        self.assertTrue(d.quality()['complete_without_loss'])
        self.assertEqual(d.config.values['momentum.mode'], 1)
        self.assertEqual(d.quality()['moving']['received_momentum'], 20)
        rows = list(csv.DictReader(io.StringIO(side.getvalue().decode())))
        self.assertEqual([int(r['tick']) for r in rows], list(range(1,1001,50)))
        valid = [r for r in rows if int(r['flags']) & 1]
        self.assertGreater(len(valid), 0)
        self.assertTrue(all(int(r['flags']) & 4 for r in valid))
        self.assertTrue(all(int(r['flags']) == 0 for r in rows if not int(r['flags']) & 1))
        self.assertTrue(all(math.isnan(float(r['outward_horizon_s'])) for r in rows))
        damaged = bytearray(raw)
        p = raw.index(b'NDX1')
        while raw[p+5] != MOMENTUM:
            p = raw.index(b'NDX1', p+64)
        damaged[p+20] ^= 1
        d = CaptureDecoder(io.BytesIO(), moving=True)
        d.feed(damaged)
        self.assertEqual(d.samples, 1000)
        self.assertEqual(d.quality()['moving']['received_momentum'], 19)
        self.assertEqual(d.quality()['moving']['unavailable_transmitted'], 1)
        self.assertFalse(d.quality()['complete_without_loss'])

    def test_metadata_and_invalid_states(self):
        def feed(flags=1|2|4, **changes):
            d = AuxiliaryDecoder(); d.meta(META)
            values = [1, 2, 1600., 20., 1400., 4600., math.nan, 1.5, -.0001, -.00005, flags]
            for key, value in changes.items(): values[int(key)] = value
            d.feed(MOMENTUM, LAYOUTS[MOMENTUM].pack(*values))
            return d
        feed()
        feed(1|2|8|32)
        feed(1|2|4|16384, **{'6':70})
        feed(0, **{str(i):0 for i in (2,3,4,5,7,8,9)})
        for flags, changes in ((1|4|8,{}),(1|4|32,{}),(1|2|4|64,{}),
                               (1|4|16384,{'6':70}),(1|2|4,{'6':70}),
                               (1|2|4,{'7':3}),(0,{}),(65536,{}),
                               (1,{'9':.01}),(1,{'4':-1})):
            with self.assertRaisesRegex(ValueError,'Invalid momentum'): feed(flags, **changes)
        d=AuxiliaryDecoder(); d.metadata=True
        with self.assertRaises(ValueError):
            d.feed(MOMENTUM,LAYOUTS[MOMENTUM].pack(1,2,0,0,3000,3000,math.nan,1,0,0,1))
        with self.assertRaises(ValueError): AuxiliaryDecoder().meta(META.replace(b'reserve_reference_v1',b'reserve_reference_v99'))

    def test_cli_and_stale_display(self):
        self.assertEqual(bike.assignments(['momentum=on']), {'momentum.mode':2})
        with self.assertRaises(ValueError): bike.assignments(['momentum=on','slow=shadow'])
        status=dict(stage='recording',elapsed_s=6,limit_s=120,samples=3000,tick_gaps=0,crc_errors=0,
            momentum=dict(flags=1|2|4, positive_margin_rpm=1400,negative_margin_rpm=4600,
                          trend_rpm_s=20,outward_horizon_s=math.nan,gain=1.5,
                          candidate_rate_rad_s=-.0001,applied_rate_rad_s=-.00005),momentum_age_s=.1)
        with mock.patch('sys.stdout',new=io.StringIO()) as out:
            display_progress(status)
        self.assertIn('1400',out.getvalue()); self.assertIn('shadow',out.getvalue())
        status['momentum_age_s']=2
        with mock.patch('sys.stdout',new=io.StringIO()) as out: display_progress(status)
        self.assertNotIn('1400',out.getvalue())

if __name__ == '__main__': unittest.main()
