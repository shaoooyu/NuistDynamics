import io
import json
from pathlib import Path
import queue
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests"))
import record_identification as recorder
from test_identification import identification_fixture


class DynamicPort:
    def __init__(self, first, rest, actions):
        self.chunks = [first]
        self.rest = rest
        self.commands = []
        self.actions = actions
        self.read_count = 0
        self.rest_sent = False

    def write(self, data):
        self.commands.append(data)
        if data == b"@9003 ident start\n":
            self.chunks.append(self.rest)
            self.rest_sent = True

    def read(self, size):
        self.read_count += 1
        if self.read_count == 1:
            self.actions.armed = True
        if not self.chunks and not self.rest_sent:
            self.chunks.append(self.rest)
            self.rest_sent = True
        return self.chunks.pop(0) if self.chunks else b""


class DelayedActionQueue(queue.Queue):
    def __init__(self, action):
        super().__init__()
        self.action = action
        self.armed = False

    def empty(self):
        return not self.armed

    def get_nowait(self):
        self.armed = False
        return self.action


def split_identification(raw):
    frames = [raw[i:i + 100] for i in range(0, len(raw), 100)]
    end = next(i for i, packet in enumerate(frames) if packet[5] & 0x3f == 5)
    # Keep BEGIN, all metadata, and one sample in the first read.
    first = frames[:end - 2]
    return b"".join(first), b"".join(frames[end - 2:])


class IdentificationRecorderTests(unittest.TestCase):
    def test_rejection_hint_uses_board_limit_and_labels_legacy_sample(self):
        hint = recorder.rejection_hint(
            "# R id=9003 result=error code=IDENT_NOT_READY reason=WHEEL_SPEED wheel_rpm=-780.2 start_limit_rpm=500", None)
        self.assertIn("-780.2 rpm", hint)
        self.assertIn("< 500 rpm", hint)
        self.assertIn("explicitly press Enter", hint)
        hint = recorder.rejection_hint("# R id=9003 result=error code=IDENT_NOT_READY",
                                      dict(mode=2, wheel_rpm=744.1, ident_phase=1))
        self.assertIn("744.1", hint)
        self.assertIn("may lag", hint)
        self.assertIsNone(recorder.rejection_hint("# R id=9003 result=accepted", None))

    def run_record(self, initial, rest, action, expect_error=False, **kwargs):
        actions = DelayedActionQueue(action)
        port = DynamicPort(initial, rest, actions)
        raw_file, csv_file, quality = io.BytesIO(), io.BytesIO(), io.StringIO()
        now = 0.0

        def clock():
            nonlocal now
            now += 0.01
            return now

        messages = []
        def run():
            recorder.record(port, raw_file, csv_file, quality, profile=1,
                            actions=actions, seconds=30, clock=clock,
                            announce=messages.append, **kwargs)
        if expect_error:
            with self.assertRaisesRegex(ValueError, "Capture startup incomplete"):
                run()
        else:
            run()
        return port, json.loads(quality.getvalue()), messages

    def test_start_waits_for_record_ack_and_schema(self):
        stream = identification_fixture(samples=3, ident_phase=1)
        first, rest = split_identification(stream)
        prefix = b"# R id=9000 result=ok\r\n# R id=9001 result=ok format=bin binary_protocol=1 frame_bytes=100 sample_schema=2\r\n"
        port, quality, messages = self.run_record(prefix + first, rest, "s")
        self.assertIn(b"@9001 ident record\n", port.commands)
        self.assertIn(b"@9003 ident start\n", port.commands)
        self.assertTrue(quality['complete_without_loss'])
        self.assertIsNone(quality['identification_startup_error'])
        self.assertEqual(sum(m.startswith("Recording ready:") for m in messages), 1)

    def test_start_is_blocked_without_record_ack(self):
        stream = identification_fixture(samples=3, ident_phase=1)
        first, rest = split_identification(stream)
        prefix = b"# R id=9000 result=ok\r\n"
        port, quality, messages = self.run_record(prefix + first, rest, "s", expect_error=True)
        self.assertIn(b"@9001 ident record\n", port.commands)
        self.assertNotIn(b"@9003 ident start\n", port.commands)
        self.assertIn("acknowledgement", quality['identification_startup_error'])
        self.assertFalse(any(m.startswith("Recording ready") for m in messages))

    def test_baseline_enter_never_injects(self):
        stream=identification_fixture(samples=3,ident_phase=1)
        first,rest=split_identification(stream)
        prefix=b'# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=2\r\n'
        port,quality,messages=self.run_record(prefix+first,rest,'s',baseline=True)
        self.assertNotIn(b'@9003 ident start\n',port.commands)
        self.assertTrue(any('Baseline-only' in m for m in messages))

    def test_rear_control_is_not_enabled_for_ordinary_capture(self):
        first,rest=split_identification(identification_fixture(samples=3,ident_phase=1))
        prefix=b'# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=2\r\n'
        port,quality,_=self.run_record(prefix+first,rest,'rear speed 30',baseline=True)
        self.assertFalse(any(b'rear ' in x for x in port.commands))
        self.assertTrue(quality['complete_without_loss'])

    def test_lost_or_corrupt_header_never_announces_ready_or_starts(self):
        prefix = b"# R id=9000 result=ok\r\n# R id=9001 result=ok format=bin binary_protocol=1 frame_bytes=100 sample_schema=2\r\n"
        stream = identification_fixture(samples=3, ident_phase=1)
        damaged = bytearray(stream[100:200])
        damaged[50] ^= 1  # Damage the first stream-header fragment's CRC.
        for replacement in (b"", bytes(damaged)):
            with self.subTest(corrupt=bool(replacement)):
                first, rest = split_identification(stream[:100] + replacement + stream[200:])
                port, quality, messages = self.run_record(prefix + first, rest, "s", expect_error=True)
                self.assertNotIn(b"@9003 ident start\n", port.commands)
                self.assertIn(b"@9002 capture stop\n", port.commands)
                self.assertFalse(any(m.startswith("Recording ready") for m in messages))
                self.assertIn("# identify_stream_v1", quality['missing_metadata'])
                self.assertIn("# identify_stream_v1", quality['identification_startup_error'])
                self.assertTrue(quality['end_received'])
                self.assertFalse(quality['complete_without_loss'])


if __name__ == "__main__":
    unittest.main()
