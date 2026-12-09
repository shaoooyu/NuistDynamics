import contextlib
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import types
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import debug_binary as binary
import record_debug as recorder
import analyze_debug


def frame(kind, seq, payload):
    # Independent reference framing, cross-checked against the C fixtures.
    import zlib
    prefix = b"NDB1" + struct.pack("<BBHI", 1, kind, len(payload), seq) + payload.ljust(84, b"\0")
    return prefix + struct.pack("<I", zlib.crc32(prefix))


def fixture(samples=3, reason=0):
    packets = []
    def add(kind, payload):
        packets.append(frame(kind, len(packets), payload))
    add(binary.BEGIN, struct.pack("<6I", 9001, 170000000, 1, 2, 4, 1))
    metadata = [b"# debug_stream_v1 can_protocol=4 clock_hz=170000000 imu_only=0 divider=1 control_period_ms=2\r\n",
                b"# motor_config reaction_sign=1 iq_ma_per_nm=31250\r\n",
                b"# tuning rate_limit_nm=1.6\r\n",
                (",".join(analyze_debug.StreamAnalysis.columns + ["vq_mv", "vbus_mv"]) + "\r\n").encode()]
    for text in metadata:
        for start in range(0, len(text), 84):
            part = text[start:start + 84]
            kind = binary.META | (binary.FIRST if start == 0 else 0) | (binary.LAST if start + 84 >= len(text) else 0)
            add(kind, part)
    for tick in range(1, samples + 1):
        values = [tick, 100 + tick * 2, 17000000 + tick * 340000, 340000, 100,
                  tick, 0, 0, 0, 0, 79, 0.125, -0.25, 12.5, 0.5, -0.0, 0.25,
                  -32768, 32767, 231, 50000, 65535, 0, -32768, 65535]
        add(binary.SAMPLE, struct.pack("<11I6fhhHHHHhH", *values))
    add(binary.REPLY | binary.FIRST | binary.LAST, b"# R id=9002 result=ok\r\n")
    add(binary.END, struct.pack("<12I", 9001, reason, samples, 0, samples, 340000, 340000, 100, 0, 0, 0, 0))
    return packets


class Port:
    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.commands = []
    def write(self, data):
        self.commands.append(data)
    def read(self, size):
        value = next(self.chunks, b"")
        if isinstance(value, BaseException):
            raise value
        return value


class BinaryTests(unittest.TestCase):
    def decode(self, data, chunk=100):
        csv = io.BytesIO()
        decoder = binary.CaptureDecoder(csv)
        for i in range(0, len(data), chunk):
            decoder.feed(data[i:i + chunk])
        return decoder, csv.getvalue()

    def test_all_chunk_sizes_and_csv_compatibility(self):
        raw = b"# R id=9001 result=ok format=bin\r\n" + b"".join(fixture())
        reference = None
        for chunk in (1, 2, 3, 7, 83, 84, 99, 100, 101, 4096):
            decoder, csv = self.decode(raw, chunk)
            self.assertTrue(decoder.quality()["complete_without_loss"], decoder.quality())
            self.assertEqual(decoder.samples, 3)
            if reference is None:
                reference = csv
            self.assertEqual(csv, reference)
        self.assertIn(b",-65536,65534,231,50000,65535,0,-32768,65535\r\n", reference)
        with contextlib.redirect_stdout(io.StringIO()):
            analyze_debug.analyze_all(reference.decode(), recover=False, allow_partial=False)

    def test_corruption_deletion_insertion_and_whole_frame_loss(self):
        frames = fixture()
        index = next(i for i, f in enumerate(frames) if f[5] == binary.SAMPLE)
        original = frames[index]
        variants = [original[:40] + original[41:], original[:40] + b"extraNDB1" + original[40:], b""]
        for position in (0, 4, 5, 6, 8, 12, 50, 95, 96, 99):
            damaged = bytearray(original)
            damaged[position] ^= 1
            variants.append(bytes(damaged))
        for variant in variants:
            with self.subTest(length=len(variant), prefix=variant[:10]):
                data = b"".join(frames[:index] + [variant] + frames[index + 1:])
                decoder, csv = self.decode(data, 17)
                q = decoder.quality()
                self.assertEqual(decoder.samples, 2)
                self.assertEqual(q["missing_frames"], 1)
                self.assertEqual(q["unavailable_transmitted"], 1)
                self.assertEqual(q["sample_tick_gaps"], 1)
                self.assertFalse(q["complete_without_loss"])
                self.assertTrue(q["normal_end"])

    def test_truncated_crc_end_and_cancel_not_success(self):
        raw = b"".join(fixture())
        for ending in (raw[:-100], raw[:-1], raw[:-1] + bytes([raw[-1] ^ 1])):
            decoder, csv = self.decode(ending, 23)
            self.assertFalse(decoder.quality()["normal_end"])
            self.assertNotIn(b"# end\r\n", csv)
        decoder, csv = self.decode(b"".join(fixture(reason=1)))
        self.assertFalse(decoder.quality()["complete_without_loss"])
        self.assertIn(b"result=cancelled", csv)
        self.assertNotIn(b"# end\r\n", csv)

    def test_lost_metadata_fragment_is_not_spliced(self):
        frames = fixture()
        # Lose first half of stream header. Valid samples still survive.
        del frames[1]
        decoder, csv = self.decode(b"".join(frames), 7)
        self.assertEqual(decoder.samples, 3)
        self.assertFalse(decoder.quality()["metadata_complete"])
        self.assertNotIn(b"# debug_stream", csv)
        self.assertGreater(decoder.quality()["incomplete_messages"], 0)

    def test_duplicate_and_wrap(self):
        frames = fixture()
        index = next(i for i, f in enumerate(frames) if f[5] == binary.SAMPLE)
        decoder, _ = self.decode(b"".join(frames[:index] + [frames[index]] + frames[index:]))
        self.assertEqual(decoder.samples, 3)
        self.assertEqual(decoder.quality()["sequence_errors"], 1)
        wire = binary.WireDecoder()
        wire.expected = 0xffffffff
        events = wire.feed(frame(binary.REPLY | 0xc0, 0xffffffff, b"# R first\r\n") +
                           frame(binary.REPLY | 0xc0, 0, b"# R next\r\n"))
        self.assertEqual(len(events), 2)
        self.assertEqual(wire.stats["missing_frames"], 0)

    def test_magic_and_newlines_inside_sample_are_not_delimiters(self):
        frames = fixture(samples=1)
        index = next(i for i, f in enumerate(frames) if f[5] == binary.SAMPLE)
        payload = bytearray(frames[index][12:96])
        payload[8:12] = b"NDB1"
        payload[12:16] = b"\r\n#R"
        frames[index] = frame(binary.SAMPLE, index, payload)
        decoder, _ = self.decode(b"".join(frames), 1)
        self.assertEqual(decoder.samples, 1)
        self.assertTrue(decoder.quality()["complete_without_loss"])

    def test_c_encoder_fixtures(self):
        if not (ROOT / "build/debug_binary_500.bin").exists():
            self.skipTest("Run the C console test first for cross-language integration")
        for rate in (100, 250, 500):
            decoder, csv = self.decode((ROOT / f"build/debug_binary_{rate}.bin").read_bytes(), 13)
            self.assertEqual(decoder.samples, 48)
            self.assertTrue(decoder.quality()["complete_without_loss"], decoder.quality())
            self.assertIn(b",-1250,-1234,231,12000,0,65535,-1501,48000", csv)
            self.assertIn(b"operation=balance.stop", csv)
            with contextlib.redirect_stdout(io.StringIO()):
                analyze_debug.analyze_all(csv.decode(), recover=False, allow_partial=False)
        decoder, _ = self.decode((ROOT / "build/debug_binary_dropped.bin").read_bytes())
        self.assertEqual(decoder.quality()["mcu_dropped"], 3)
        decoder, _ = self.decode((ROOT / "build/debug_binary_cancel.bin").read_bytes())
        self.assertEqual(decoder.quality()["discarded_queued"], 2)
        self.assertFalse(decoder.quality()["normal_end"])
        decoder, _ = self.decode((ROOT / "build/debug_binary_empty.bin").read_bytes())
        self.assertTrue(decoder.quality()["complete_without_loss"])
        decoder, csv = self.decode((ROOT / "build/debug_binary_replies.bin").read_bytes())
        self.assertEqual(decoder.wire.stats["skipped_bytes"], 0)
        self.assertIn(b"TX_BACKLOG", csv)

    def test_recorder_and_partial_preservation(self):
        for interrupt in (False, True):
            now = 0
            def clock():
                nonlocal now
                now += 0.01
                return now
            frames = fixture()
            chunks = [b"# R id=9001 result=ok format=bin\r\n", frames[0]]
            if interrupt:
                chunks.append(KeyboardInterrupt())
            chunks += frames[1:]
            port, raw, csv, quality = Port(chunks), io.BytesIO(), io.BytesIO(), io.StringIO()
            with contextlib.redirect_stdout(io.StringIO()):
                recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality, clock=clock)
            self.assertEqual(port.commands[0], b"@9001 capture stream 500 bin\n")
            if interrupt:
                self.assertIn(b"@9002 capture stop\n", port.commands)
            self.assertEqual(raw.getvalue(), b"".join(c for c in chunks if isinstance(c, bytes)))
            self.assertTrue(json.loads(quality.getvalue())["complete_without_loss"])
        port, raw, csv, quality = Port([b"".join(fixture()[:-1]), OSError("disconnect")]), io.BytesIO(), io.BytesIO(), io.StringIO()
        with self.assertRaises(OSError):
            recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality, clock=clock)
        self.assertFalse(json.loads(quality.getvalue())["normal_end"])
        self.assertTrue(raw.getvalue())
        self.assertIn(b"@9002 capture stop\n", port.commands)

    def test_binary_stop_retries_lost_command_and_records_host_diagnostics(self):
        packets = fixture(samples=1)
        class LostStopPort(Port):
            def __init__(self):
                super().__init__([])
                self.pending = [b"".join(packets[:-2])]
                self.stops = 0
            def write(self, data):
                super().write(data)
                if b"@9002 capture stop" in data:
                    self.stops += 1
                    if self.stops == 2:
                        self.pending.append(b"".join(packets[-2:]))
            def read(self, size):
                return self.pending.pop(0) if self.pending else b""
        now = 0
        def clock():
            nonlocal now
            now += .1
            return now
        port, raw, csv, quality = LostStopPort(), io.BytesIO(), io.BytesIO(), io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()):
            recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality,
                            seconds=.5, clock=clock)
        report = json.loads(quality.getvalue())
        self.assertEqual(port.stops, 2)
        self.assertIn(b"\n@9002 capture stop\n", port.commands)
        self.assertTrue(report["complete_without_loss"])
        self.assertTrue(report["host"]["stop_acknowledged"])
        self.assertEqual(report["host"]["outcome"], "end_received")
        self.assertEqual(report["host"]["received_bytes"], len(raw.getvalue()))

    def test_stop_ack_without_end_still_times_out(self):
        # An ACK does not replace END or prove sample delivery. Do not keep
        # retrying after the stop is acknowledged, and preserve the failure.
        packets = fixture(samples=1)
        class AckOnlyPort(Port):
            def __init__(self):
                super().__init__([])
                self.pending = [b"".join(packets[:-2])]
            def write(self, data):
                super().write(data)
                if b"@9002 capture stop" in data:
                    self.pending.append(packets[-2])
            def read(self, size):
                return self.pending.pop(0) if self.pending else b""
        now = 0
        def clock():
            nonlocal now
            now += .1
            return now
        port, raw, csv, quality = AckOnlyPort(), io.BytesIO(), io.BytesIO(), io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality,
                            seconds=.5, clock=clock)
        report = json.loads(quality.getvalue())
        self.assertFalse(report["complete_without_loss"])
        self.assertEqual(report["host"]["stop_attempts"], 1)
        self.assertTrue(report["host"]["stop_acknowledged"])
        self.assertIn("TimeoutError", report["host"]["error"])
        self.assertNotIn(b"# end", csv.getvalue())

    def test_missing_tail_and_no_stop_ack_have_bounded_retries(self):
        packets = fixture(samples=1)
        port = Port([b"".join(packets[:-2]) + packets[-2][:16]])
        now = 0
        def clock():
            nonlocal now
            now += .1
            return now
        raw, csv, quality = io.BytesIO(), io.BytesIO(), io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality,
                            seconds=.5, clock=clock)
        report = json.loads(quality.getvalue())
        self.assertFalse(report["host"]["stop_acknowledged"])
        self.assertGreater(report["host"]["stop_attempts"], 1)
        self.assertLessEqual(report["host"]["stop_attempts"], 31)
        self.assertEqual(report["pending_bytes"], 16)
        self.assertFalse(report["normal_end"])

    def test_missing_end_recovers_only_after_done_status(self):
        for tail_size in (0, 1, 16, 99):
            for framed_ack in (False, True):
                with self.subTest(tail_size=tail_size, framed_ack=framed_ack):
                    packets = fixture(samples=3)
                    class RecoveryPort(Port):
                        def __init__(self):
                            super().__init__([])
                            self.pending = [b"".join(packets[:-2])]
                            self.stops = self.queries = 0
                        def write(self, data):
                            super().write(data)
                            if b"@9002 capture stop" in data:
                                self.stops += 1
                                if self.stops == 1:
                                    self.pending.append((packets[-2] if framed_ack else b"") + packets[-1][:tail_size])
                                else:
                                    self.pending.append(b"# R id=9002 result=ok samples=3\r\n")
                            if b"@9003 capture status" in data:
                                self.queries += 1
                                # A draining state must never be mistaken for completion.
                                state, queued = ("draining", 1) if self.queries == 1 else ("done", 0)
                                reply = f"# R id=9003 result=ok state={state} samples=3 capacity=512 queued={queued} dropped=0\r\n".encode()
                                self.pending += [reply[:7], reply[7:14], reply[14:]]
                        def read(self, size):
                            return self.pending.pop(0) if self.pending else b""
                    now = 0
                    def clock():
                        nonlocal now
                        now += .1
                        return now
                    port, raw, csv, quality = RecoveryPort(), io.BytesIO(), io.BytesIO(), io.StringIO()
                    messages = io.StringIO()
                    with contextlib.redirect_stdout(messages):
                        recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality,
                                        seconds=.5, clock=clock)
                    report = json.loads(quality.getvalue())
                    self.assertEqual(report["host"]["outcome"], "stopped_without_end")
                    self.assertEqual(report["host"]["stopped_status"]["state"], "done")
                    self.assertLess(report["host"]["elapsed_s"], 10)
                    self.assertFalse(report["normal_end"])
                    self.assertFalse(report["complete_without_loss"])
                    self.assertIsNone(report["unavailable_transmitted"])
                    self.assertNotIn(b"# end\r\n", csv.getvalue())
                    self.assertIn(b"reason=END_MISSING", csv.getvalue())
                    self.assertIn("Saved partial data", messages.getvalue())
                    with contextlib.redirect_stdout(io.StringIO()):
                        analyze_debug.analyze_all(csv.getvalue().decode())

    def test_recovery_text_is_not_read_inside_valid_frames(self):
        status = b"# R id=9003 result=ok state=done samples=3 capacity=512 queued=0 dropped=0\r\n"
        wire = binary.WireDecoder()
        wire.expect_text_reply(9003)
        packet = frame(binary.SAMPLE, 0, status.ljust(84, b"\0"))
        events = []
        for byte in packet:
            events += wire.feed(bytes([byte]))
        self.assertEqual([kind for kind, _ in events], [binary.SAMPLE])
        self.assertEqual(wire.feed(b"N# R id=9002 result=ok samples=3\r\n"), [])
        events = []
        for byte in status:
            events += wire.feed(bytes([byte]))
        self.assertEqual(events, [(0, status)])
        self.assertTrue(wire.binary)  # No invented END, no implicit mode switch.

    def test_recorded_wireless_failure_recovery(self):
        path = ROOT / "experiments/2026-11-1_balance_baseline/raw/link_500.bin"
        if not path.exists():
            self.skipTest("Local measured wireless recording is unavailable")
        original = path.read_bytes()
        class ReplayPort(Port):
            def __init__(self):
                super().__init__([])
                self.pending = [original]
            def write(self, data):
                super().write(data)
                if b"@9003 capture status" in data:
                    self.pending.append(b"# R id=9003 result=ok state=done samples=15032 capacity=512 queued=0 dropped=0\r\n")
            def read(self, size):
                return self.pending.pop(0) if self.pending else b""
        now = 0
        def clock():
            nonlocal now
            now += .1
            return now
        raw, csv, quality = io.BytesIO(), io.BytesIO(), io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()):
            recorder.record(ReplayPort(), csv, format="bin", raw_file=raw, quality_file=quality,
                            seconds=.5, clock=clock)
            analyze_debug.analyze_all(csv.getvalue().decode())
        report = json.loads(quality.getvalue())
        self.assertEqual(report["received_samples"], 13197)
        self.assertEqual(report["crc_errors"], 82)
        self.assertEqual(report["host"]["outcome"], "stopped_without_end")
        self.assertLess(report["host"]["elapsed_s"], 5)
        self.assertEqual(raw.getvalue()[:len(original)], original)
        self.assertFalse(report["complete_without_loss"])

    def test_cancel_waits_for_binary_end_before_starting(self):
        packets = fixture(reason=1)
        packets[-2] = frame(binary.REPLY | 0xc0, len(packets) - 2, b"# R id=9000 result=ok\r\n")
        now = 0
        def clock():
            nonlocal now
            now += 0.01
            return now
        port = Port(packets[1:])  # Join an existing stream without its BEGIN.
        recorder.cancel_output(port, clock)
        self.assertEqual(port.commands, [b"@9000 output cancel\n"])
        self.assertEqual(next(port.chunks, None), None)

    def test_binary_cli_outputs_and_collision_protection(self):
        payload = b"# R id=9001 result=ok format=bin\r\n" + b"".join(fixture())
        class SerialPort(Port):
            def __init__(self):
                super().__init__([payload])
            def open(self): pass
            def close(self): pass
        with tempfile.TemporaryDirectory(dir=ROOT / "build") as directory:
            target = Path(directory) / "run.csv"
            args = ["record_debug.py", "FAKE", str(target), "--format", "bin"]
            with mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=SerialPort)}), \
                 mock.patch.object(sys, "argv", args), contextlib.redirect_stdout(io.StringIO()):
                recorder.main()
            self.assertEqual(target.with_suffix(".bin").read_bytes(), payload)
            self.assertTrue(json.loads(target.with_suffix(".quality.json").read_text())["complete_without_loss"])
            target.unlink()
            with mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=SerialPort)}), \
                 mock.patch.object(sys, "argv", args), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    recorder.main()
            self.assertFalse(target.exists())  # Existing raw file blocks all new outputs.
            decoded = Path(directory) / "offline.csv"
            result = binary.decode_file(target.with_suffix(".bin"), decoded, decoded.with_suffix(".quality.json"))
            self.assertTrue(result["complete_without_loss"])
            with contextlib.redirect_stdout(io.StringIO()):
                analyze_debug.analyze_all(decoded.read_text(), recover=False, allow_partial=False)

    def test_rejected_start_and_invalid_schema_cleanup(self):
        now = 0
        def clock():
            nonlocal now
            now += 0.1
            return now
        for raw_data, stopped in [
            (b"# R id=9001 result=error code=OUTPUT_BUSY\r\n", False),
            (frame(binary.BEGIN, 0, struct.pack("<6I", 9001, 170000000, 1, 2, 4, 99)), True),
            (frame(binary.BEGIN, 0, struct.pack("<6I", 9999, 170000000, 1, 2, 4, 1)), False),
        ]:
            port, raw, csv, quality = Port([raw_data]), io.BytesIO(), io.BytesIO(), io.StringIO()
            with self.assertRaises(ValueError):
                recorder.record(port, csv, format="bin", raw_file=raw, quality_file=quality, clock=clock)
            self.assertEqual(b"@9002 capture stop\n" in port.commands, stopped)
            self.assertEqual(raw.getvalue(), raw_data)
            self.assertFalse(json.loads(quality.getvalue())["complete_without_loss"])


if __name__ == "__main__":
    unittest.main()
