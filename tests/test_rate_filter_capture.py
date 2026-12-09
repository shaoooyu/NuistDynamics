"""End-to-end raw/filtered telemetry, including transport loss and host gates."""
import io
from pathlib import Path
import struct
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from test_identification import frame
from test_analyze_identification import metadata
import test_record_identification as recorder_tests
import debug_binary as binary
import analyze_rate_filter as analysis


def fixture(mode=2, samples=3000, losses=(), corrupt_filter=False, omit_meta=False):
    packets = []
    sequence = 0

    def add(kind, payload, drop=False):
        nonlocal sequence
        if not drop:
            packets.append(frame(kind, sequence, payload))
        sequence += 1

    add(binary.BEGIN, struct.pack('<6I', 9001, 170000000, 1, 2, 4, 3))
    for line in metadata(16):
        if omit_meta and line.startswith('# rate_filter '):
            continue
        value = (line.replace('mode=0 ', f'mode={mode} ') + '\r\n').encode()
        for offset in range(0, len(value), 84):
            add(binary.META | (binary.FIRST if offset == 0 else 0) |
                (binary.LAST if offset + 84 >= len(value) else 0), value[offset:offset+84])
    first = b''.join(packets)
    packets.clear()
    previous_raw = previous_filtered = np.float32(0)
    for k in range(samples):
        raw = np.float32(.01*np.sin(2*np.pi*.7*k*.002) + .04*np.sin(2*np.pi*23.4*k*.002))
        filtered = raw if not mode or k == 0 else np.float32(
            np.float32(.04789820313)*raw + np.float32(.04789820313)*previous_raw +
            np.float32(.90420359374)*previous_filtered)
        previous_raw, previous_filtered = raw, filtered
        # Exercise profile bit 15, filter-valid bit 31, and both signed currents.
        status = 2 | (1 << 3) | (16 << 11) | (159 << 16) | (int(mode != 0) << 31)
        values = [k+1, 100+2*k, k+1, filtered + (.001 if corrupt_filter and k == 400 else 0),
                  0, 0, 0, status, .001, raw, -250, .02, 0, 0, .02, 0, 0,
                  100, -200, 231, 50000, k % 65536, k % 65536, -100, 22000]
        add(binary.SAMPLE, binary.IDENT3_STRUCT.pack(*values), k in losses)
    add(binary.END, struct.pack('<12I', 9001, 0, samples, 0, samples, 340000, 340000, 10000, 0, 0, 0, 0))
    return first, b''.join(packets)


class RateFilterCaptureTests(unittest.TestCase):
    def test_replay_modes_and_dropouts(self):
        for mode in (0, 1, 2):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                out = Path(tmp)
                raw = b''.join(fixture(mode=mode, losses={1500}))
                sink = io.BytesIO()
                decoder = binary.CaptureDecoder(sink)
                decoder.feed(raw)
                self.assertEqual(decoder.last_sample['ident_profile'], 16)
                self.assertEqual(decoder.last_sample['filter_valid'], int(mode != 0))
                self.assertEqual(decoder.last_sample['iq_ma'], -400)
                path = out / 'baseline.csv'
                path.write_bytes(sink.getvalue())
                path.with_suffix('.bin').write_bytes(raw)
                result = analysis.analyze(path, out)
                self.assertEqual(result['quality']['unavailable_transmitted'], 1)
                self.assertLess(result['filter_recurrence_max_error_rad_s'], 1e-7)
                window = result['windows'][0]
                if mode:
                    self.assertLess(window['filtered_high_band']['rate_rms_20_200_deg_s'],
                                    .4*window['raw_high_band']['rate_rms_20_200_deg_s'])
                self.assertTrue((out / 'baseline_filter.png').exists())

    def test_incorrect_filter_recurrence_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            raw = b''.join(fixture(corrupt_filter=True))
            sink = io.BytesIO()
            binary.CaptureDecoder(sink).feed(raw)
            path = out / 'bad.csv'
            path.write_bytes(sink.getvalue())
            path.with_suffix('.bin').write_bytes(raw)
            with self.assertRaisesRegex(ValueError, 'recurrence mismatch'):
                analysis.analyze(path, out)

    def test_record_filter_handshake_and_baseline(self):
        first, rest = fixture(samples=3)
        prefix = (b'# R id=8990 result=ok\r\n# R id=8991 result=ok\r\n# R id=8992 result=ok\r\n'
                  b'# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=3\r\n')
        # First sample must precede the delayed user action, as on the real port.
        first += rest[:100]
        rest = rest[100:]
        helper = recorder_tests.IdentificationRecorderTests()
        port, quality, messages = helper.run_record(prefix+first, rest, 's', rate_filter='on', baseline=True)
        self.assertEqual(port.commands[:5], [b'@8990 param begin\n', b'@8991 param set filter.rate.mode on\n',
            b'@8992 param apply\n', b'@9000 ident configure 1\n', b'@9001 ident record\n'])
        self.assertNotIn(b'@9003 ident start\n', port.commands)
        self.assertTrue(quality['complete_without_loss'])
        self.assertTrue(any('Recording ready: baseline only' in m for m in messages))

    def test_record_rejects_filter_ack_or_metadata_mismatch(self):
        helper = recorder_tests.IdentificationRecorderTests()
        first, rest = fixture(mode=1, samples=3)
        for ack_result, error in (('error code=FLASH_IO_ERROR', 'configuration rejected'), ('ok', 'metadata does not match')):
            prefix = (f'# R id=8990 result=ok\r\n# R id=8991 result=ok\r\n# R id=8992 result={ack_result}\r\n'
                      '# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=3\r\n').encode()
            with self.subTest(ack_result=ack_result), self.assertRaisesRegex(ValueError, error):
                helper.run_record(prefix+first, rest, 's', rate_filter='on')

    def test_record_rejects_missing_filter_metadata(self):
        first, rest = fixture(samples=3, omit_meta=True)
        prefix = (b'# R id=8990 result=ok\r\n# R id=8991 result=ok\r\n# R id=8992 result=ok\r\n'
                  b'# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=3\r\n')
        port, quality, messages = recorder_tests.IdentificationRecorderTests().run_record(
            prefix+first+rest[:100], rest[100:], 's', rate_filter='on', expect_error=True)
        self.assertNotIn(b'@9003 ident start\n', port.commands)
        self.assertFalse(quality['metadata_complete'])


if __name__ == '__main__':
    unittest.main()
