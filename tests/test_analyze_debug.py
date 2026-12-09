"""Synthetic recorder inputs: validity, fault reporting and damaged captures."""
import contextlib
import csv
import importlib.util
import io
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location(
    "analyze_debug", Path(__file__).resolve().parents[1] / "tools/analyze_debug.py")
debug = importlib.util.module_from_spec(spec)
spec.loader.exec_module(debug)


def capture(version=2, **overrides):
    row = dict(tick=1, ms=100, cycles=17000000, period_cycles=340000,
               work_cycles=1000, imu_seq=1, imu_age_cycles=0, motor_age_ms=0,
               mode=2, faults=0, flags=223, roll_rad=0.01, rate_rad_s=0.1,
               wheel_rpm=10, torque_cmd_nm=0.384, roll_ref_rad=0, rate_ref_rad_s=-0.02)
    if version >= 2:
        row.update(iq_cmd_ma=12000, iq_ma=11000, id_ma=-20, foc_status=231,
                   ilimit_ma=12000, tx_seq=0, ack_seq=65535, motor_state=4,
                   setup_op=2, setup_result=3, init_phase=0, tx_control=100,
                   rx_valid=100, tx_fail=0, can_errors=0)
    if version == 3:
        for key in ("id_ma", "motor_state", "setup_op", "setup_result", "init_phase",
                    "tx_control", "rx_valid", "tx_fail", "can_errors"):
            del row[key]
    row.update(overrides)
    data = io.StringIO()
    writer = csv.DictWriter(data, fieldnames=list(row))
    writer.writeheader()
    writer.writerow(row)
    header = f"# debug_v{version} clock_hz=170000000 samples=1 imu_only=0 divider=1\n"
    if version >= 2:
        header += "# motor_config reaction_sign=1 ilimit_ma=12000\n"
        header += "# tuning rate_limit_nm=0.384\n"
    return header + data.getvalue() + "# end\n"


class DebugAnalysisTests(unittest.TestCase):
    def test_voltage_capture_ranges_and_cached_samples(self):
        for vq, vbus in ((-32768, 0), (-1501, 48000), (32767, 65535)):
            source = capture(version=3, vq_mv=vq, vbus_mv=vbus)
            source = source.replace("# debug_v3 ", "# debug_v3 can_protocol=4 ")
            result = self.analyze(source)
            self.assertIn(f"Vq command (fresh powered feedback): n=1 mean={vq}", result)
            self.assertIn(f"Vbus (fresh powered feedback): n=1 mean={vbus}", result)
        for overrides in ({"foc_status": 0x67}, {"flags": 7, "motor_age_ms": 51}):
            result = self.analyze(capture(version=3, vq_mv=-1501, vbus_mv=48000, **overrides))
            self.assertIn("Vbus (fresh powered feedback): no valid samples", result)
        for overrides in ({"vq_mv": -32769, "vbus_mv": 24000},
                          {"vq_mv": 32768, "vbus_mv": 24000},
                          {"vq_mv": 0, "vbus_mv": -1}, {"vq_mv": 0, "vbus_mv": 65536},
                          {"vq_mv": 1}):
            with self.assertRaises(ValueError):
                self.analyze(capture(version=3, **overrides))
        with self.assertRaises(ValueError):
            self.analyze(capture(version=3).replace("# debug_v3 ", "# debug_v3 can_protocol=4 "))

    def test_voltage_stream_and_cached_samples(self):
        lines = self.stream().splitlines()
        lines[0] = lines[0].replace("clock_hz=", "can_protocol=4 clock_hz=")
        lines[3] += ",vq_mv,vbus_mv"
        for i in range(4, 7):
            lines[i] += ",-32768,65535"
        source = "\n".join(lines)
        result = self.analyze(source)
        self.assertIn("Vq command (fresh powered feedback): n=3 mean=-32768", result)
        self.assertIn("Vbus (fresh powered feedback): n=3 mean=65535", result)
        self.assertIn("Vbus (fresh powered feedback): no valid samples",
                      self.analyze(source.replace(",231,", ",103,")))
        with self.assertRaises(ValueError):
            self.analyze(source.replace(",-32768,65535", ",-32769,65535"))
        with self.assertRaises(ValueError):
            self.analyze(source.replace(",-32768,65535", ",0,65536"))

    def stream(self, ticks=(1, 6, 16), ms=(100, 110, 30110), *, dropped=1, total_ticks=16):
        lines = capture(version=3).splitlines()
        row = list(csv.DictReader(io.StringIO("\n".join(lines[3:-1]))))[0]
        data = io.StringIO()
        writer = csv.DictWriter(data, fieldnames=list(row))
        writer.writeheader()
        for tick, stamp in zip(ticks, ms):
            writer.writerow(dict(row, tick=tick, ms=stamp, cycles=(stamp * 170000) & 0xffffffff))
        return ("# debug_stream_v1 clock_hz=170000000 imu_only=0 divider=5 control_period_ms=2\n" +
                "\n".join(lines[1:3]) + "\n" + data.getvalue() +
                f"# stream_end samples={len(ticks)} dropped={dropped} ticks={total_ticks}\n# end\n")

    def test_stream_gaps_and_long_timebase(self):
        text = self.analyze(self.stream())
        self.assertIn("MCU dropped samples: 1", text)
        self.assertIn("Recorded span: 30.01 s; samples=3", text)
        self.assertIn("TREND ONLY", text)
        self.assertIn("Torque at configured limit: 3/3", text)
        self.assertIn("samples=0", self.analyze(self.stream(ticks=(), ms=(), dropped=0, total_ticks=0)))

    def test_stream_currents_exported_in_ma_from_2ma_storage(self):
        for current in (-65536, -50000, 50000, 65534):
            with self.subTest(current=current):
                source = self.stream().replace(',12000,11000,', f',{current},{current},')
                text = self.analyze(source)
                self.assertIn(f'mean={current}', text)
                self.assertIn('usable=3 rejected_rows=0', text)
        for field in (17, 18):
            for current in (-65538, 65536):
                with self.subTest(field=field, current=current):
                    lines = self.stream().splitlines()
                    row = lines[4].split(',')
                    row[field] = str(current)
                    lines[4] = ','.join(row)
                    with self.assertRaises(ValueError):
                        self.analyze('\n'.join(lines) + '\n')

    def test_stream_transport_loss_and_totals(self):
        for bad in (self.stream().replace("samples=3", "samples=4"),
                    self.stream().replace("dropped=1", "dropped=0"),
                    self.stream(ticks=(1, 6, 15)),
                    self.stream(ticks=(1, 6, 6)),
                    self.stream().replace("# end\n", ""),
                    self.stream().replace("# tuning rate_limit_nm=0.384\n", "")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.analyze(bad)

    def test_stream_partial_is_explicit(self):
        prefix = self.stream().split("# stream_end")[0] + "17,broken"
        with self.assertRaises(ValueError):
            self.analyze(prefix)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all(io.StringIO(prefix), allow_partial=True, recover=False)
        self.assertIn("PARTIAL STREAM", out.getvalue())
        self.assertIn("samples=3", out.getvalue())
        # Complete corrupt rows are still errors, even in recovery mode.
        with self.assertRaises(ValueError), contextlib.redirect_stdout(io.StringIO()):
            debug.analyze_all(prefix + "\n", allow_partial=True, recover=False)

    def test_stream_recovery_excludes_bad_rows_and_counts_loss(self):
        lines = self.stream().splitlines(keepends=True)
        # Row two replaced by a fragment; footer still reports three samples.
        lines[5] = "6,broken,row\n"
        source = "".join(lines)
        with self.assertRaisesRegex(ValueError, "line 6:.*expected 23 fields, got 3"):
            self.analyze(source)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all(source, recover=True)
        self.assertIn("rejected rows=1; unavailable transmitted samples=1", out.getvalue())
        self.assertIn("Recorded span: 30.01 s; samples=2", out.getvalue())
        self.assertIn("Torque at configured limit: 2/2", out.getvalue())

    def test_stream_recovery_does_not_commit_invalid_values(self):
        for mutation in (lambda row: row.__setitem__(0, "60006"),
                         lambda row: row.__setitem__(11, "nan"),
                         lambda row: row.__setitem__(10, "999"),
                         lambda row: row.__setitem__(18, "65536")):
            lines = self.stream().splitlines(keepends=True)
            row = lines[5].strip().split(",")
            mutation(row)
            lines[5] = ",".join(row) + "\n"
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                debug.analyze_all("".join(lines), recover=True)
            self.assertIn("samples=2", out.getvalue())
            self.assertIn("Torque at configured limit: 2/2", out.getvalue())

    def test_stream_recovery_keeps_metadata_strict(self):
        for bad in (self.stream().replace("# tuning rate_limit_nm=0.384\n", ""),):
            with self.assertRaises(ValueError), contextlib.redirect_stdout(io.StringIO()):
                debug.analyze_all(bad, recover=True)
        # Recover complete missing rows too, without fabricating samples.
        lines = self.stream().splitlines(keepends=True)
        del lines[5]
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all("".join(lines), recover=True)
        self.assertIn("rejected rows=0; unavailable transmitted samples=1", out.getvalue())

    def test_default_skips_damage_reports_loss_and_analyzes_good_rows(self):
        lines = self.stream().splitlines(keepends=True)
        lines[5] = "6,damaged\n"
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all("".join(lines))
        self.assertIn("usable=2 rejected_rows=1 unavailable_transmitted=1 loss_percent=33.33%", out.getvalue())
        self.assertIn("Torque at configured limit: 2/2", out.getvalue())

    def test_default_missing_or_bad_footer_keeps_statistics(self):
        for source in (self.stream().split("# stream_end")[0],
                       self.stream().replace("ticks=16", "ticks=1"),
                       self.stream().replace("samples=3", "samples=broken"),
                       self.stream().replace("samples=3", "broken")):
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                debug.analyze_all(source)
            self.assertIn("loss_percent=unknown", out.getvalue())
            self.assertIn("samples=3", out.getvalue())

    def test_stream_incremental_input_and_ms_wrap(self):
        # Input is an iterator, not a read-all string; timestamps cross uint32 wrap.
        source = self.stream(ticks=(1, 6), ms=(0xfffffffb, 5), dropped=0, total_ticks=6)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all(iter(source.splitlines(keepends=True)))
        self.assertIn("Recorded span: 0.01 s", out.getvalue())
        self.assertIn("Capture 2", self.analyze(source + capture(version=3)))

    def test_compact_v3(self):
        text = self.analyze(capture(version=3))
        self.assertIn("mean=11000", text)
        self.assertIn("Torque at configured limit: 1/1", text)
        self.assertIn("FOC reported limits (mA): [12000]", text)
        self.assertNotIn("Measured Id", text)
        self.assertNotIn("tx_fail:", text)
        with self.assertRaises(ValueError):
            self.analyze(capture(version=3).replace("iq_ma,", "removed_iq,"))

    def test_v3_invalid_feedback(self):
        text = self.analyze(capture(version=3, flags=7, iq_ma=32000))
        self.assertIn("Measured Iq (fresh powered feedback): no valid samples", text)
        text = self.analyze(capture(version=3, foc_status=0, mode=4, flags=15, wheel_rpm="nan"))
        self.assertIn("Wheel speed: no valid samples", text)
        self.assertIn("Last submitted Iq (enabled samples, raw FOC axis): no valid samples", text)

    def test_v3_wrap_and_missing_record(self):
        block = capture(version=3)
        lines = block.splitlines()
        data = list(csv.DictReader(io.StringIO("\n".join(lines[3:-1]))))[0]
        data.update(tick=str(0xffffffff), cycles=str(0xfffffff0), imu_seq=str(0xffffffff))
        second = dict(data, tick="0", cycles=str((0xfffffff0 + 340000) & 0xffffffff), imu_seq="0")
        def pair():
            stream = io.StringIO()
            writer = csv.DictWriter(stream, fieldnames=list(data))
            writer.writeheader(); writer.writerows([data, second])
            return "\n".join(lines[:3]).replace("samples=1", "samples=2") + "\n" + stream.getvalue() + "# end\n"
        self.assertIn("Recorded span: 0.002 s", self.analyze(pair()))
        second["tick"] = "1"
        with self.assertRaises(ValueError):
            self.analyze(pair())

    def test_console_messages_between_csv_rows(self):
        text = capture().replace("# end", "# R id=4 result=ok\n# E seq=1 event=fault\n# end")
        self.assertIn("Recorded span:", self.analyze("# H status\n" + text + "# R id=3 result=end\n"))
        with self.assertRaises(ValueError):
            self.analyze(text.replace("# end\n", "# R id=3 result=cancelled\n"))

    def analyze(self, text):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            debug.analyze_all(text, allow_partial=False, recover=False)
        return out.getvalue()

    def test_currents_and_saturation(self):
        text = self.analyze(capture())
        self.assertIn("mean=11000", text)
        self.assertIn("mean=-20", text)
        self.assertIn("Torque at configured limit: 1/1", text)
        self.assertIn("BALANCE faults=NONE", text)

    def test_initialization_speed_unavailable(self):
        text = self.analyze(capture(mode=4, wheel_rpm="nan", foc_status=0, flags=15))
        self.assertIn("Wheel speed: no valid samples", text)
        self.assertIn("Measured Iq (fresh powered feedback): no valid samples", text)
        self.assertIn("PREPARING", text)

    def test_stale_feedback_excluded(self):
        text = self.analyze(capture(flags=7, motor_age_ms=51, iq_ma=32000))
        self.assertIn("Measured Iq (fresh powered feedback): no valid samples", text)
        self.assertNotIn("mean=32000", text)

    def test_faults_and_interleaved_reports(self):
        report = "# status mode=FAULT\n# foc status=0x0004\n# can errors=1\n"
        text = self.analyze(report + capture(mode=3, faults=33) + report + capture())
        self.assertIn("FAULT faults=IMU_TIMEOUT|OVERSPEED", text)
        self.assertIn("Capture 2", text)

    def test_original_format(self):
        self.assertIn("BALANCE", self.analyze(capture(version=1)))

    def test_truncated_or_malformed(self):
        for text in (capture().replace("# end", ""),
                     capture().replace("# tuning rate_limit_nm=0.384\n", ""),
                     capture().replace("samples=1", "samples=2"),
                     capture().replace("tick,ms,", "tick,"),
                     capture().replace("# end", "# status unexpected\n# end")):
            with self.subTest(text=text), self.assertRaises(ValueError):
                self.analyze(text)


if __name__ == "__main__":
    unittest.main()
