"""Synthetic mechanics and corrupted-capture checks, no hardware required."""
import importlib.util
import math
from pathlib import Path
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "analyze_foc_torque.py"
spec = importlib.util.spec_from_file_location("torque", SCRIPT)
torque = importlib.util.module_from_spec(spec)
spec.loader.exec_module(torque)


def fixture(direction=1):
    inertia, kt, friction = 0.006632096, 0.03, 0.02
    rows, omega = [], 0.0
    for ms in range(0, 3300, 2):
        stage = 0 if ms < 300 else 1 if ms < 1300 else 2
        iq = 3 * direction if stage == 1 else 0
        if stage == 1:
            omega += (kt * iq - friction * direction) / inertia * 0.002
        elif stage == 2:
            omega = direction * max(0, abs(omega) - friction / inertia * 0.002)
        rows.append(dict(ms=ms, rx_count=(0xfffffff0 + ms // 2) & 0xffffffff,
                         stage=stage, target_ma=iq * 1000, iq_ma=iq * 1000, id_ma=0,
                         rpm_x10=round(omega / torque.RAD_PER_RPM * 10),
                         sequence=(65500 + ms // 2) & 0xffff, flags=0xE7))
    lines = [f"# foc_cal_v1 samples={len(rows)} profile=1 current_ma={direction*3000} drive_ms=1000 baseline_ms=300 coast_ms=2000 slew_ma_s=0",
             "# result reason=completed stop_ok=1 limit_ma=4000 trip_rpm_x10=3000 time=host_complete_rx_ms",
             ",".join(torque.COLUMNS)]
    lines += [",".join(str(r[k]) for k in torque.COLUMNS) for r in rows]
    lines += [f"# foc_cal_end samples={len(rows)}"]
    return "\n".join(lines), inertia, kt


class TorqueAnalysisTests(unittest.TestCase):
    def test_voltage_format_preserves_fit_and_voltage_units(self):
        import csv
        import io
        text, inertia, kt = fixture()
        meta, rows = torque.read_capture(text)
        out = io.StringIO()
        writer = csv.DictWriter(out, fieldnames=torque.VOLTAGE_COLUMNS)
        writer.writeheader()
        for row in rows:
            del row["id_ma"]
            writer.writerow(dict(row, vq_mv=-1501, vbus_mv=48000))
        lines = text.splitlines()
        source = "\n".join([lines[0].replace("foc_cal_v1", "foc_cal_v2"), lines[1],
                             out.getvalue().strip(), lines[-1]])
        meta, rows = torque.read_capture(source)
        result = torque.analyze(meta, rows, inertia)
        self.assertAlmostEqual(result["kt_median_nm_per_a"], kt, delta=0.00015)
        self.assertTrue(all(w["vq_v"] == -1.501 and w["vbus_v"] == 48 for w in result["windows"]))
        self.assertTrue(all("id_a" not in w for w in result["windows"]))
        for value in (",-32768,65535,", ",32767,0,"):
            torque.read_capture(source.replace(",-1501,48000,", value))
        for value in (",-32769,48000,", ",32768,48000,", ",0,-1,", ",0,65536,"):
            with self.assertRaises(ValueError):
                torque.read_capture(source.replace(",-1501,48000,", value))

    def test_signed_friction_corrected_model(self):
        for direction in (-1, 1):
            text, inertia, kt = fixture(direction)
            meta, rows = torque.read_capture("FOC idle\n" + text + "\nFOC done")
            result = torque.analyze(meta, rows, inertia)
            self.assertTrue(result["matched_pairs"])
            self.assertAlmostEqual(result["kt_median_nm_per_a"], kt, delta=0.00015)
            drive = [w for w in result["windows"] if w["stage"] == 1]
            self.assertTrue(all(w["net_nm_per_a"] < kt for w in drive))
            self.assertAlmostEqual(torque.analyze(meta, rows, 2 * inertia)["kt_median_nm_per_a"], 2 * kt, delta=0.0003)

    def test_rpm_x10_and_current_units(self):
        sample = [dict(ms=ms, rpm_x10=round(ms * 1.649)) for ms in range(0, 1001, 2)]
        alpha, _, _ = torque.slope_fit(sample)
        self.assertAlmostEqual(alpha, 164.9 * 2 * math.pi / 60, places=3)

    def test_partial_and_multiple_captures_rejected(self):
        text, _, _ = fixture()
        for broken in (text.rsplit("\n", 1)[0], text + "\n" + text,
                       text.replace("samples=1650", "samples=1649", 1)):
            with self.assertRaises(ValueError):
                torque.read_capture(broken)

    def test_dropped_reordered_and_wrong_stage_rows(self):
        text, _, _ = fixture()
        lines = text.splitlines()
        # Keep the declared count intact while corrupting continuity/target.
        for changed in (lines[:20] + [lines[19]] + lines[21:],
                        lines[:20] + [lines[21], lines[20]] + lines[22:]):
            with self.assertRaises(ValueError):
                torque.read_capture("\n".join(changed))
        with self.assertRaises(ValueError):
            torque.read_capture(text.replace(",1,3000,3000,0,", ",1,4000,3000,0,", 1))

    def test_failure_invalid_current_and_stationary_data_not_calibration(self):
        text, inertia, _ = fixture()
        meta, rows = torque.read_capture(text)
        for key, value in (("reason", "overspeed"), ("stop_ok", "0")):
            result = torque.analyze(meta | {key: value}, rows, inertia)
            self.assertFalse(result["windows"])
            self.assertIsNone(result["kt_median_nm_per_a"])
        for invalid in ([r | {"flags": 0x67} for r in rows],  # Cached unpowered Iq.
                        [r | {"rpm_x10": 0} for r in rows]):
            result = torque.analyze(meta, invalid, inertia)
            self.assertIsNone(result["kt_median_nm_per_a"])
        for inertia in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                torque.analyze(meta, rows, inertia)

    def test_no_same_speed_coast_does_not_invent_kt(self):
        text, inertia, _ = fixture()
        meta, rows = torque.read_capture(text)
        # A nearly frictionless flywheel does not return to the drive speed
        # range in this finite observation; matching must not extrapolate.
        for row in rows:
            if row["stage"] == 2:
                row["rpm_x10"] = 1500
        result = torque.analyze(meta, rows, inertia)
        self.assertTrue(result["windows"])
        self.assertIsNone(result["kt_median_nm_per_a"])


if __name__ == "__main__":
    unittest.main()
