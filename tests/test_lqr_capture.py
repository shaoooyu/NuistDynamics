"""Production schema8 C -> binary -> CSV -> recurrence audit and live recorder."""
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import debug_binary as binary
from analyze_lqr import audit
from bike import assignments
from record_identification import record
from test_record_identification import DynamicPort, DelayedActionQueue


class LqrCaptureTests(unittest.TestCase):
    def fixture(self, mode):
        return (ROOT/'build'/f'lqr_capture_{mode}.bin').read_bytes()

    def test_production_encoder_and_independent_audit(self):
        for mode in (1, 2):
            for chunk in (1, 137, 8192):
                raw = self.fixture(mode)
                sink = io.BytesIO()
                decoder = binary.CaptureDecoder(sink)
                for i in range(0, len(raw), chunk):
                    decoder.feed(raw[i:i+chunk])
                self.assertTrue(decoder.quality()['complete_without_loss'])
                self.assertEqual(decoder.begin['schema'], 8)
                self.assertEqual(decoder.config.header['version'], '17')
                self.assertEqual(decoder.config.values['lqr.mode'], mode)
                with tempfile.TemporaryDirectory() as td:
                    path = Path(td)/'test.csv'
                    path.write_bytes(sink.getvalue())
                    result = audit(path)
                    path.with_suffix('.bin').write_bytes(raw)
                    from analyze_phase_blocks import load_audited
                    _, arrays, quality, _ = load_audited(path)
                    self.assertIn('lqr_raw_nm', arrays)
                    self.assertTrue(quality['metadata_complete'])
                    self.assertTrue(result['passed'], result)
                    self.assertEqual(result['legacy_unavailable_samples'], 1 if mode==2 else 0)
                    self.assertGreater(result['checked_memory_pairs'], 300)
                    self.assertGreater(result['checked_rate_filter_pairs'],300)
                    self.assertEqual(result['rate_filter_cutoff_hz'],6 if mode==2 else 8)
                    # Deliberate sign error must not pass the mathematical audit.
                    lines = sink.getvalue().decode().splitlines()
                    meta = [s for s in lines if s.startswith('#')]
                    rows = list(csv.DictReader(s for s in lines if not s.startswith('#')))
                    for r in rows:
                        if int(r['lqr_flags']) & 1:
                            r['lqr_raw_nm'] = str(-float(r['lqr_raw_nm']) + .01)
                    with path.open('w', newline='') as f:
                        f.write('\n'.join(meta)+'\n')
                        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                        writer.writeheader(); writer.writerows(rows)
                    self.assertFalse(audit(path)['passed'])

    def test_unavailable_legacy_is_not_a_zero_torque_comparison(self):
        sink=io.BytesIO();binary.CaptureDecoder(sink).feed(self.fixture(2))
        lines=sink.getvalue().decode().splitlines()
        meta=[s for s in lines if s.startswith('#')]
        rows=list(csv.DictReader(s for s in lines if not s.startswith('#')))
        for r in rows:
            if int(r['lqr_flags'])&1:
                r['lqr_flags']=str(int(r['lqr_flags'])|64)
                r['lqr_legacy_nm']='0'
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'diagnostic_failure.csv'
            with path.open('w',newline='') as f:
                f.write('\n'.join(meta)+'\n')
                writer=csv.DictWriter(f,fieldnames=rows[0].keys())
                writer.writeheader();writer.writerows(rows)
            result=audit(path)
        self.assertTrue(result['passed'])
        self.assertEqual(result['legacy_comparison_samples'],0)
        self.assertEqual(result['legacy_unavailable_samples'],result['samples'])
        self.assertIsNone(result['candidate_minus_legacy_rms_nm'])

    def test_live_recorder_accepts_schema8_and_keeps_baseline_unexcited(self):
        for mode in (1, 2):
            raw = self.fixture(mode)
            start = raw.find(b'NDB3')
            while raw[start+5] & 63 != binary.SAMPLE:
                start += 164
            boundary = start+164
            actions = DelayedActionQueue('s')
            port = DynamicPort(b'# R id=9000 result=ok\r\n'+raw[:boundary], raw[boundary:], actions)
            now = 0.
            def clock():
                nonlocal now
                now += .01
                return now
            quality = io.StringIO()
            messages = []
            record(port, io.BytesIO(), io.BytesIO(), quality, profile=1, baseline=True,
                   actions=actions, clock=clock, seconds=30, announce=messages.append)
            result = json.loads(quality.getvalue())
            self.assertTrue(result['complete_without_loss'])
            self.assertEqual(result['received_samples'], 400)
            self.assertNotIn(b'@9003 ident start\n', port.commands)
            self.assertTrue(any('Recording ready' in s for s in messages))

    def test_cli_switch_changes_only_requested_mode(self):
        self.assertEqual(assignments(['lqr=shadow']), {'lqr.mode': 1})
        self.assertEqual(assignments(['lqr=on']), {'lqr.mode': 2})
        self.assertEqual(assignments(['lqr=off']), {'lqr.mode': 0})

    def test_wheel_feedback_publication_after_control_and_missing_ticks(self):
        # The old fake motor was constant and concealed real TIM7 ordering.
        # A changing post-control wheel sample must be compared one tick later.
        sink = io.BytesIO(); binary.CaptureDecoder(sink).feed(self.fixture(2))
        lines = sink.getvalue().decode().splitlines()
        meta = [s for s in lines if s.startswith('#')]
        rows = list(csv.DictReader(s for s in lines if not s.startswith('#')))
        prev_u = 0.
        prev_w = 20.
        for i, r in enumerate(rows):
            w = 20 + i*.05
            r['wheel_rpm'] = str(w)
            if int(r['flags']) & 128:
                omega = prev_w*math.pi/30 + float(r['rate_rad_s'])
                raw = (.962402522564*prev_u + 4.8143324852*(float(r['observer_estimate_rad'])-float(r['lqr_reference_rad']))
                       + 1.14856994152*float(r['rate_filtered_rad_s']) + .00014253052359*omega)
                r.update(lqr_wheel_rad_s=str(omega), lqr_previous_nm=str(prev_u),
                         lqr_raw_nm=str(raw), lqr_limited_nm=str(raw), base_nm=str(raw), torque_cmd_nm=str(raw))
                prev_u = raw
            else:
                prev_u = 0.
            prev_w = w
        # Remove two received rows; neither memory nor wheel audit may invent
        # the missing state or accidentally compare nonadjacent samples.
        rows = [r for i, r in enumerate(rows) if i not in (100, 300)]
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)/'ordered.csv'
            def write_rows():
                with path.open('w', newline='') as f:
                    f.write('\n'.join(meta)+'\n')
                    writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                    writer.writeheader(); writer.writerows(rows)
            write_rows()
            result = audit(path)
            self.assertTrue(result['passed'], result)
            for r in rows:
                if int(r['flags']) & 128:
                    r['lqr_wheel_rad_s'] = str(float(r['wheel_rpm'])*math.pi/30+float(r['rate_rad_s']))
            write_rows()
            self.assertGreater(audit(path)['max_residual']['wheel'], .001)


if __name__ == '__main__':
    unittest.main()
