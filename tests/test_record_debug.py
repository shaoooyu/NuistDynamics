import importlib.util
import contextlib
import io
from pathlib import Path
import sys
import types
import unittest
import uuid
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

spec = importlib.util.spec_from_file_location("record_debug", Path(__file__).resolve().parents[1] / "tools/record_debug.py")
recorder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recorder)


class Port:
    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.commands = []

    def write(self, value):
        self.commands.append(value)
        return len(value)

    def read(self, size):
        value = next(self.chunks, b"")
        if isinstance(value, BaseException):
            raise value
        return value


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0

    def clock(self):
        self.now += 0.1
        return self.now

    def test_fragmented_input_and_duration_stop(self):
        chunks = [b"# debug_str", b"eam_v1 clock_hz=170000000\n", b"1,2,3\n"]
        chunks += [b""] * 10
        chunks += [b"# stream_end samples=1 dropped=0\n# end\n"]
        port, file = Port(chunks), io.BytesIO()
        size = recorder.record(port, file, seconds=0.3, clock=self.clock)
        self.assertEqual(file.getvalue(), b"".join(chunks))
        self.assertEqual(size, len(file.getvalue()))
        self.assertEqual(port.commands, [b"@9001 capture stream 500\n", b"@9002 capture stop\n"])

    def test_read_drains_available_bytes_without_waiting_for_large_block(self):
        owner = self
        class BufferedPort(Port):
            in_waiting = 128
            def read(self, size):
                owner.assertEqual(size, 128)
                return super().read(size)
        port = BufferedPort([b"# debug_stream_v1 clock_hz=1\n# stream_end samples=0\n# end\n"])
        recorder.record(port, io.BytesIO(), clock=self.clock)

    def test_keyboard_stop_drains(self):
        port = Port([b"# debug_stream_v1 clock_hz=1\n", KeyboardInterrupt(), b"# stream_end samples=0\n# end\n"])
        recorder.record(port, io.BytesIO(), rate=100, clock=self.clock)
        self.assertEqual(port.commands, [b"@9001 capture stream 100\n", b"@9002 capture stop\n"])

    def test_explicit_rates(self):
        for rate in (100, 250, 500):
            port = Port([b"# debug_stream_v1 clock_hz=1\n", KeyboardInterrupt(),
                         b"# stream_end samples=0\n# end\n"])
            recorder.record(port, io.BytesIO(), rate=rate, clock=self.clock)
            self.assertEqual(port.commands, [f"@9001 capture stream {rate}\n".encode(), b"@9002 capture stop\n"])
        port = Port([])
        with self.assertRaises(ValueError):
            recorder.record(port, io.BytesIO(), rate=50, cancel_existing=True)
        self.assertEqual(port.commands, [])

    def test_cli_rejects_removed_options_and_unsupported_rates(self):
        for args in (["--fast"], ["--long"], ["--rate", "50"], ["--rate", "501"]):
            with mock.patch.object(sys, "argv", ["record_debug.py", "FAKE", "unused.csv", *args]), \
                 contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as raised:
                    recorder.main()
                self.assertEqual(raised.exception.code, 2)

    def test_rejection_does_not_stop_existing_capture(self):
        port = Port([b"# R id=9001 result=error code=OUTPUT_BUSY\n"])
        with self.assertRaisesRegex(ValueError, "--cancel-output"):
            recorder.record(port, io.BytesIO(), clock=self.clock)
        self.assertEqual(port.commands, [b"@9001 capture stream 500\n"])

    def test_explicit_cancel_waits_and_discards_previous_stream(self):
        owner = self
        class RecoverPort(Port):
            def read(self, size):
                if len(self.commands) == 1:
                    owner.assertEqual(self.commands, [b"@9000 output cancel\n"])
                return super().read(size)
        chunks = [b"51501,old,data\n# R id=9001 result=cancelled\n# R id=9000 res",
                  b"ult=ok\r\n# E seq=8 event=mode\n",
                  b"# R id=9001 result=ok\n# debug_stream_v1 clock_hz=1\n",
                  b"# stream_end samples=0\n# end\n"]
        port, file = RecoverPort(chunks), io.BytesIO()
        size = recorder.record(port, file, cancel_existing=True, clock=self.clock)
        self.assertEqual(port.commands, [b"@9000 output cancel\n", b"@9001 capture stream 500\n"])
        self.assertEqual(file.getvalue(), b"".join(chunks[2:]))
        self.assertEqual(size, len(file.getvalue()))

    def test_cancel_failure_never_starts_new_capture(self):
        for chunks in ([b"# R id=9000 result=error code=RX_LOSS\n"],
                       [b"# R id=9001 result=ok\n"]):
            with self.subTest(chunks=chunks):
                self.now = 0
                port, file = Port(chunks), io.BytesIO()
                with self.assertRaises((ValueError, TimeoutError)):
                    recorder.record(port, file, cancel_existing=True, clock=self.clock)
                self.assertEqual(port.commands, [b"@9000 output cancel\n"])
                self.assertEqual(file.getvalue(), b"")

    def test_no_false_completion(self):
        port = Port([b"# debug_stream_v1 clock_hz=1\n# end\n"])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            recorder.record(port, io.BytesIO(), clock=self.clock)
        self.assertIn("unknown final loss count", output.getvalue())
        port = Port([])
        with self.assertRaises(TimeoutError):
            recorder.record(port, io.BytesIO(), clock=self.clock)

    def test_damaged_data_or_missing_end_marker_does_not_abort_recording(self):
        chunks = [b"# debug_stream_v1 clock_hz=1\n", b"x" * 5000,
                  b"\n# R id=9001 result=end\n"]
        file, messages = io.BytesIO(), io.StringIO()
        with contextlib.redirect_stdout(messages):
            recorder.record(Port(chunks), file, clock=self.clock)
        self.assertEqual(file.getvalue(), b"".join(chunks))
        self.assertIn("unknown final loss count", messages.getvalue())

    def test_cli_checks_file_after_end_and_preserves_invalid_bytes(self):
        analyzer_spec = importlib.util.spec_from_file_location("analyze_debug", Path(recorder.__file__).with_name("analyze_debug.py"))
        analyzer = importlib.util.module_from_spec(analyzer_spec)
        analyzer_spec.loader.exec_module(analyzer)
        columns = ",".join(analyzer.StreamAnalysis.columns)
        base = ("# debug_stream_v1 clock_hz=170000000 imu_only=0 divider=1 control_period_ms=2\n"
                "# motor_config reaction_sign=1\n# tuning rate_limit_nm=0.384\n" + columns + "\n")
        for case in (0, 1, 2):
            payload = (base + ("1,damaged\n" if case == 1 else "") +
                       f"# stream_end samples={case == 1:d} dropped=0 ticks={case == 1:d}\n# end\n").encode()
            if case == 2:
                payload = payload.replace(b"# tuning rate_limit_nm=0.384\n", b"")
            class SerialPort(Port):
                def __init__(self):
                    super().__init__([payload])
                def open(self): pass
                def close(self): pass
                def set_buffer_size(self, **kwargs):
                    self.buffer_size = kwargs
                def write(self, value):
                    if value.startswith(b"@9001 "):
                        assert value == b"@9001 capture stream 500\n"
                    return super().write(value)
            target = Path(__file__).resolve().parents[1] / "build" / f"record-test-{uuid.uuid4().hex}.csv"
            try:
                output, errors = io.StringIO(), io.StringIO()
                with mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=SerialPort), "analyze_debug": analyzer}), \
                     mock.patch.object(sys, "argv", ["record_debug.py", "FAKE", str(target)]), \
                     contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
                    if case == 2:
                        with self.assertRaises(SystemExit) as raised:
                            recorder.main()
                        self.assertEqual(raised.exception.code, 1)
                    else:
                        recorder.main()
                self.assertEqual(target.read_bytes(), payload)
                self.assertIn("validation failed" if case == 2 else "analysis finished", errors.getvalue() if case == 2 else output.getvalue())
                if case == 1:
                    self.assertIn("usable=0 rejected_rows=1 unavailable_transmitted=1 loss_percent=100.00%", output.getvalue())
            finally:
                target.unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()
