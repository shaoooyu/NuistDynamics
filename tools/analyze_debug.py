"""Analyze finite or continuous debug CSV captures; standard library only."""
import argparse
import csv
import io
import math
from pathlib import Path
import statistics

CAPTURE_PREFIXES = ("# debug_v1 ", "# debug_v2 ", "# debug_v3 ")
STREAM_PREFIX = "# debug_stream_v1 "
MODES = {0: "STOP", 1: "ARMING", 2: "BALANCE", 3: "FAULT", 4: "PREPARING"}
FAULTS = {1: "IMU_TIMEOUT", 2: "MOTOR_TIMEOUT", 4: "MOTOR_ERROR",
          8: "CONTROL", 16: "FALL", 32: "OVERSPEED", 64: "ARMING_TIMEOUT"}

# Console messages may interleave between complete CSV rows. Finite captures
# stay strict; continuous streams report excluded rows and incomplete totals.
# Some recorder versions emit a bare "# R" footer after stripping the
# trailing space.  Accept both forms so a valid stream is not rejected.
CONSOLE_PREFIXES = ("# R", "# E ", "# S ", "# F ", "# H ")


def fault_names(value):
    names = [name for bit, name in FAULTS.items() if value & bit]
    if value & ~127:
        names.append(f"UNKNOWN(0x{value & ~127:X})")
    return "|".join(names) or "NONE"


def delta(a, b):
    return (a - b) & 0xffffffff


def describe(name, values, unit):
    if not values:
        print(f"{name}: no valid samples")
        return
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f"{name}: non-finite measurements")
    print(f"{name}: n={len(values)} mean={statistics.mean(values):.6g} "
          f"std={statistics.pstdev(values):.6g} min={min(values):.6g} "
          f"max={max(values):.6g} p-p={max(values)-min(values):.6g} {unit}")


def analyze(text):
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines or not lines[0].startswith(CAPTURE_PREFIXES) or lines[-1] != "# end":
        raise ValueError("Expected one complete debug_v1/v2/v3 capture ending in # end")
    meta = dict(token.split("=", 1) for token in lines[0].split()[2:])
    configuration = {}
    data_lines = []
    for line in lines[1:-1]:
        if line.startswith(("# motor_config ", "# tuning ")):
            section = line.split()[1]
            if section in configuration or data_lines:
                raise ValueError("Duplicate or misplaced configuration header")
            configuration[section] = dict(token.split("=", 1) for token in line.split()[2:])
        elif line.startswith("#"):
            raise ValueError("Unexpected comment inside capture")
        else:
            data_lines.append(line)
    v2 = lines[0].startswith("# debug_v2 ")
    v3 = lines[0].startswith("# debug_v3 ")
    modern = v2 or v3
    if modern and set(configuration) != {"motor_config", "tuning"}:
        raise ValueError("Missing configuration headers")
    hz = int(meta["clock_hz"])
    divider = int(meta.get("divider", "1"))
    if divider < 1:
        raise ValueError("Invalid divider")
    if hz <= 0:
        raise ValueError("Invalid clock frequency")
    rows = list(csv.DictReader(io.StringIO("\n".join(data_lines))))
    if len(rows) != int(meta["samples"]) or not rows:
        raise ValueError("Missing samples or empty capture")
    if any(None in row or None in row.values() for row in rows):
        raise ValueError("Malformed CSV row")
    required = {"tick", "ms", "cycles", "period_cycles", "work_cycles", "imu_seq",
                "imu_age_cycles", "motor_age_ms", "mode", "faults", "flags", "roll_rad",
                "rate_rad_s", "wheel_rpm", "torque_cmd_nm", "roll_ref_rad", "rate_ref_rad_s"}
    if modern:
        required |= {"iq_cmd_ma", "iq_ma", "foc_status", "ilimit_ma", "tx_seq", "ack_seq"}
    if v2:
        required |= {"id_ma", "motor_state", "setup_op", "setup_result", "init_phase",
                     "tx_control", "rx_valid", "tx_fail", "can_errors"}
    voltage = meta.get("can_protocol") in ("4", "5") or "vq_mv" in rows[0] or "vbus_mv" in rows[0]
    if voltage:
        required |= {"vq_mv", "vbus_mv"}
    if not required.issubset(rows[0]):
        raise ValueError("Missing capture columns")
    if voltage:
        for row in rows:
            if not -32768 <= int(row["vq_mv"]) <= 32767 or not 0 <= int(row["vbus_mv"]) <= 65535:
                raise ValueError("Voltage outside wire range")
    for a, b in zip(rows, rows[1:]):
        step = delta(int(b["tick"]), int(a["tick"]))
        if step == 0 or step >= 0x80000000 or (meta["imu_only"] == "0" and step != divider):
            raise ValueError("Missing or out-of-order control records")
    print("Capture metadata:", meta)
    for section, values in configuration.items():
        print(f"{section}:", values)
    duration = sum(delta(int(b["cycles"]), int(a["cycles"])) / hz
                   for a, b in zip(rows, rows[1:]))
    print(f"Recorded span: {duration:.6g} s; divider={divider}")
    if divider > 1:
        print("TREND ONLY: unfiltered decimation can alias fast motion/noise. "
              "Row timing covers retained ticks; header extrema cover all ticks.")
    us = 1e6 / hz
    describe("Control period", [int(r["period_cycles"])*us for r in rows
                                if int(r["period_cycles"])], "us")
    describe("Control work", [int(r["work_cycles"])*us for r in rows], "us")
    fresh = [r for r in rows if int(r["flags"]) & 4]
    describe("IMU publication age", [int(r["imu_age_cycles"])*us for r in fresh], "us")
    unique = []
    for r in fresh:
        if not unique or r["imu_seq"] != unique[-1]["imu_seq"]:
            unique.append(r)
    periods = []
    gaps = 0
    for a, b in zip(unique, unique[1:]):
        if delta(int(b["imu_seq"]), int(a["imu_seq"])) != 1:
            gaps += 1
            continue
        ta = delta(int(a["cycles"]), int(a["imu_age_cycles"]))
        tb = delta(int(b["cycles"]), int(b["imu_age_cycles"]))
        periods.append(delta(tb, ta)*us)
    describe("Consecutive IMU publication interval", periods, "us")
    print(f"Nonconsecutive retained IMU sequences: {gaps} "
          "(expected with decimation; not necessarily dropped frames).")
    describe("Roll", [float(r["roll_rad"]) for r in unique], "rad")
    describe("Roll rate", [float(r["rate_rad_s"]) for r in unique], "rad/s")
    motor_fresh = [r for r in rows if int(r["flags"]) & 10 == 10]
    speed_valid = [r for r in motor_fresh if math.isfinite(float(r["wheel_rpm"]))
                   and (not modern or int(r["foc_status"]) & 0x40)]
    describe("Wheel speed", [float(r["wheel_rpm"]) for r in speed_valid], "rpm")
    describe("Torque command (not measured)", [float(r["torque_cmd_nm"]) for r in rows], "Nm")
    previous = None
    for r in rows:
        state = (int(r["mode"]), int(r["faults"]))
        if state != previous:
            print(f"State at ms={r['ms']}: {MODES.get(state[0], 'UNKNOWN')} "
                  f"faults={fault_names(state[1])} (0x{state[1]:X})")
            previous = state
    if modern:
        submitted = ([r for r in rows if int(r["tx_control"]) and int(r["motor_state"]) == 4] if v2
                     else [r for r in rows if int(r["flags"]) & 16])
        powered = [r for r in motor_fresh if int(r["foc_status"]) & 0x80]
        describe("Submitted Iq (raw FOC axis)" if v2 else "Last submitted Iq (enabled samples, raw FOC axis)", [int(r["iq_cmd_ma"]) for r in submitted], "mA")
        describe("Measured Iq (fresh powered feedback)", [int(r["iq_ma"]) for r in powered], "mA")
        if voltage:
            describe("Vq command (fresh powered feedback)", [int(r["vq_mv"]) for r in powered], "mV")
            describe("Vbus (fresh powered feedback)", [int(r["vbus_mv"]) for r in powered], "mV")
        if v2:
            describe("Measured Id (fresh powered feedback)", [int(r["id_ma"]) for r in powered], "mA")
        print("FOC status values:", ", ".join(f"0x{x:04X}" for x in sorted(
            {int(r["foc_status"]) for r in motor_fresh})) or "no fresh feedback")
        print("FOC reported limits (mA):", sorted({int(r["ilimit_ma"]) for r in motor_fresh}))
        for field in (("tx_fail", "can_errors") if v2 else ()):
            values = [int(r[field]) for r in rows]
            print(f"{field}: first={values[0]} last={values[-1]} "
                  f"increase={delta(values[-1], values[0])}")
        limit = float(configuration["tuning"]["rate_limit_nm"])
        active = [r for r in rows if int(r["flags"]) & 128]
        if active and math.isfinite(limit) and limit > 0:
            saturated = sum(abs(float(r["torque_cmd_nm"])) >= limit - 1e-6 for r in active)
            print(f"Torque at configured limit: {saturated}/{len(active)} retained control samples")
        print("Current/ACK feedback is delayed; samples can repeat between FOC updates. "
              "Submitted targets are not proof of execution. No time-aligned current error is inferred.")
    print("Standard deviation represents noise only for a stationary setup; "
          "motion, vibration and drift are otherwise included. No PSD from this short capture.")


class Moments:
    """Bounded-memory statistics for recordings lasting hours."""
    def __init__(self):
        self.n = 0
        self.mean = self.m2 = 0.0
        self.minimum, self.maximum = math.inf, -math.inf

    def add(self, value):
        if not math.isfinite(value):
            raise ValueError("Non-finite measurement marked valid")
        self.n += 1
        change = value - self.mean
        self.mean += change / self.n
        self.m2 += change * (value - self.mean)
        self.minimum = min(self.minimum, value)
        self.maximum = max(self.maximum, value)

    def show(self, name, unit):
        if not self.n:
            print(f"{name}: no valid samples")
        else:
            print(f"{name}: n={self.n} mean={self.mean:.6g} "
                  f"std={math.sqrt(max(0.0, self.m2 / self.n)):.6g} "
                  f"min={self.minimum:.6g} max={self.maximum:.6g} {unit}")


class StreamRowError(ValueError):
    """A sample rejected before it changes any accumulated statistics."""


class StreamAnalysis:
    columns = ("tick,ms,cycles,period_cycles,work_cycles,imu_seq,imu_age_cycles,"
               "motor_age_ms,mode,faults,flags,roll_rad,rate_rad_s,wheel_rpm,"
               "torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,"
               "foc_status,ilimit_ma,tx_seq,ack_seq").split(",")

    def __init__(self, header):
        self.meta = dict(token.split("=", 1) for token in header.split()[2:])
        self.columns = list(type(self).columns)
        self.voltage = self.meta.get("can_protocol") in ("4", "5")
        if self.voltage:
            self.columns += ["vq_mv", "vbus_mv"]
        self.hz, self.divider = int(self.meta["clock_hz"]), int(self.meta["divider"])
        self.period_ms = int(self.meta.get("control_period_ms", "0"))
        if self.hz <= 0 or self.divider <= 0 or self.meta["imu_only"] != "0":
            raise ValueError("Invalid stream configuration")
        self.config = {}
        self.have_columns = False
        self.footer = None
        self.count = self.missing = self.elapsed_ms = 0
        self.previous = self.previous_state = self.imu_seq = None
        self.last_tick = 0
        self.stats = {key: Moments() for key in (
            "period", "work", "imu_age", "roll", "rate", "wheel", "torque", "iq_cmd", "iq", "vq", "vbus")}
        self.active = self.saturated = 0
        self.rejected = 0

    def feed(self, line):
        if self.footer is not None:
            raise ValueError("Unexpected data after stream footer")
        if line.startswith(("# motor_config ", "# tuning ")):
            section = line.split()[1]
            if section in self.config or self.have_columns:
                raise ValueError("Duplicate or misplaced configuration header")
            self.config[section] = dict(token.split("=", 1) for token in line.split()[2:])
            return
        if not self.have_columns:
            if line.split(",") != self.columns or set(self.config) != {"motor_config", "tuning"}:
                raise ValueError("Missing stream columns/configuration")
            if not math.isfinite(float(self.config["tuning"]["rate_limit_nm"])):
                raise ValueError("Invalid torque limit in stream header")
            self.have_columns = True
            return
        if line.startswith("# stream_end "):
            try:
                self.footer = dict(token.split("=", 1) for token in line.split()[2:])
            except ValueError:
                self.footer = {}  # Report unknown totals, while retaining usable samples.
            return
        if line.startswith("#"):
            raise StreamRowError("Unrecognized line inside sample data")
        try:
            values = next(csv.reader([line]))
        except csv.Error as exc:
            raise StreamRowError(f"Malformed CSV sample: {exc}") from exc
        if len(values) != len(self.columns):
            raise StreamRowError(f"Malformed stream row: expected {len(self.columns)} fields, got {len(values)}")
        row = dict(zip(self.columns, values))
        floating = {"roll_rad", "rate_rad_s", "wheel_rpm", "torque_cmd_nm", "roll_ref_rad", "rate_ref_rad_s"}
        try:
            row = {key: float(value) if key in floating else int(value) for key, value in row.items()}
        except ValueError as exc:
            raise StreamRowError(f"Invalid numeric sample: {exc}") from exc
        for key, value in row.items():
            if key not in floating and key not in ("iq_cmd_ma", "iq_ma", "vq_mv") and not 0 <= value <= 0xffffffff:
                raise StreamRowError(f"Invalid unsigned stream value: {key}")
        for key in ("iq_cmd_ma", "iq_ma"):
            # Stream/v3 stores signed int16 in 2 mA units, then exports mA.
            # Applying the raw int16 range to CSV rejects valid >32.767 A data.
            if not -65536 <= row[key] <= 65534:
                raise StreamRowError(f"Current outside int16 2 mA range: {key}")
        if self.voltage and (not -32768 <= row["vq_mv"] <= 32767 or not 0 <= row["vbus_mv"] <= 65535):
            raise StreamRowError("Voltage outside wire range")
        for key in ("foc_status", "ilimit_ma", "tx_seq", "ack_seq"):
            if row[key] > 65535:
                raise StreamRowError(f"Invalid uint16 value: {key}")
        if row["flags"] > 255 or row["mode"] not in MODES:
            raise StreamRowError("Invalid sample flags or control mode")
        # Validate all values used by Moments before committing the row. Recovery
        # must not leave half-updated sequence/mean/variance state behind.
        finite = {"torque_cmd_nm"}
        if row["flags"] & 5 == 5:
            finite.update(("roll_rad", "rate_rad_s"))
        if row["flags"] & 10 == 10 and row["foc_status"] & 0x40:
            finite.add("wheel_rpm")
        if row["flags"] & 128:
            finite.update(("roll_ref_rad", "rate_ref_rad_s"))
        if any(not math.isfinite(row[key]) for key in finite):
            raise StreamRowError("Non-finite measurement marked valid")
        if self.previous:
            step = delta(row["tick"], self.previous["tick"])
            if not 0 < step < 0x80000000 or step % self.divider:
                raise StreamRowError("Out-of-order or misaligned stream record")
            elapsed_ms = delta(row["ms"], self.previous["ms"])
            if elapsed_ms >= 0x80000000:
                raise StreamRowError("Out-of-order millisecond timestamp")
            if self.period_ms > 0 and step * self.period_ms > elapsed_ms + 2 * self.period_ms:
                raise StreamRowError(f"Tick/time mismatch: tick step={step}, elapsed_ms={elapsed_ms}")
            self.missing += step // self.divider - 1
            self.last_tick += step
            # HAL ms avoids the 25.3-second DWT ambiguity across long data gaps.
            self.elapsed_ms += elapsed_ms
        else:
            if row["tick"] < 1 or (row["tick"] - 1) % self.divider:
                raise StreamRowError("Invalid first stream tick")
            self.last_tick = row["tick"]
            self.missing = (row["tick"] - 1) // self.divider
        self.previous = row
        self.count += 1
        us = 1e6 / self.hz
        if row["period_cycles"]:
            self.stats["period"].add(row["period_cycles"] * us)
        self.stats["work"].add(row["work_cycles"] * us)
        flags = row["flags"]
        if flags & 5 == 5:
            self.stats["imu_age"].add(row["imu_age_cycles"] * us)
            if self.imu_seq != row["imu_seq"]:
                self.stats["roll"].add(row["roll_rad"])
                self.stats["rate"].add(row["rate_rad_s"])
                self.imu_seq = row["imu_seq"]
        if flags & 10 == 10:
            if row["foc_status"] & 0x40:
                self.stats["wheel"].add(row["wheel_rpm"])
            if row["foc_status"] & 0x80:
                self.stats["iq"].add(row["iq_ma"])
                if self.voltage:
                    self.stats["vq"].add(row["vq_mv"])
                    self.stats["vbus"].add(row["vbus_mv"])
        if flags & 16:
            self.stats["iq_cmd"].add(row["iq_cmd_ma"])
        self.stats["torque"].add(row["torque_cmd_nm"])
        if flags & 128:
            limit = float(self.config["tuning"]["rate_limit_nm"])
            self.active += 1
            self.saturated += math.isfinite(limit) and limit > 0 and abs(row["torque_cmd_nm"]) >= limit - 1e-6
        state = (row["mode"], row["faults"])
        if state != self.previous_state:
            print(f"State at ms={row['ms']}: {MODES.get(state[0], 'UNKNOWN')} faults={fault_names(state[1])}")
            self.previous_state = state

    def checked_totals(self, recover):
        if self.footer is None:
            raise ValueError("Missing stream footer")
        try:
            samples, dropped, ticks = (int(self.footer[key]) for key in ("samples", "dropped", "ticks"))
        except (ValueError, KeyError) as exc:
            raise ValueError("Invalid stream footer counters") from exc
        lost = samples - self.count
        if min(samples, dropped, ticks, lost) < 0 or (lost and not recover):
            raise ValueError(f"Stream sample count mismatch: board={samples}, usable={self.count}; transport loss or damaged file")
        if (ticks + self.divider - 1) // self.divider != samples + dropped or ticks < self.last_tick:
            raise ValueError("Inconsistent stream totals")
        missing = (self.missing + (ticks - self.last_tick) // self.divider if self.count
                   else (ticks + self.divider - 1) // self.divider)
        if missing != dropped + lost:
            raise ValueError("Stream gap count does not match reported drops")
        return samples, dropped, lost

    def finish(self, partial=False, recover=False):
        if not self.have_columns:
            raise ValueError("Incomplete stream headers")
        if not partial:
            try:
                samples, dropped, lost = self.checked_totals(recover)
            except ValueError as exc:
                if not recover:
                    raise
                print(f"WARNING: {exc}; full loss count is unknown, analyzing surviving samples")
                partial = True
        if not partial:
            print("Stream totals:", self.footer)
            print(f"MCU dropped samples: {dropped}")
            print(f"Data quality: usable={self.count} rejected_rows={self.rejected} "
                  f"unavailable_transmitted={lost} loss_percent={100 * lost / samples if samples else 0:.2f}%")
            if recover and (self.rejected or lost):
                print(f"RECOVERED STREAM: rejected rows={self.rejected}; unavailable transmitted samples={lost}")
                print("Damaged rows were excluded, not repaired. No interpolation or invented samples.")
        else:
            print("PARTIAL STREAM: no verified completion; trailing/transport losses are unknown.")
            print(f"Data quality: usable={self.count} rejected_rows={self.rejected} unavailable_transmitted=unknown loss_percent=unknown")
            print(f"Observed gaps before/between retained rows: {self.missing}")
            if recover:
                print(f"Rejected rows: {self.rejected}; unavailable transmitted sample total cannot be verified")
        print("Stream metadata:", self.meta)
        for section, values in self.config.items():
            print(f"{section}:", values)
        print(f"Recorded span: {self.elapsed_ms / 1000:.6g} s; samples={self.count}")
        if self.divider > 1:
            print("TREND ONLY: unfiltered decimation can alias fast motion/noise.")
        for key, name, unit in (
            ("period", "Retained control period", "us"), ("work", "Retained control work", "us"),
            ("imu_age", "IMU publication age", "us"), ("roll", "Roll", "rad"),
            ("rate", "Roll rate", "rad/s"), ("wheel", "Wheel speed", "rpm"),
            ("torque", "Torque command (not measured)", "Nm"),
            ("iq_cmd", "Last submitted Iq (enabled samples)", "mA"),
            ("iq", "Measured Iq (fresh powered feedback)", "mA")):
            self.stats[key].show(name, unit)
        if self.voltage:
            self.stats["vq"].show("Vq command (fresh powered feedback)", "mV")
            self.stats["vbus"].show("Vbus (fresh powered feedback)", "mV")
        if self.active:
            print(f"Torque at configured limit: {self.saturated}/{self.active} retained control samples")
        print("Current/ACK feedback is delayed; no time-aligned current error is inferred. "
              "Statistics describe received samples, not a uniformly complete signal when gaps exist.")


def analyze_all(text, allow_partial=True, recover=True):
    """Analyze surviving stream samples by default; finite captures stay strict."""
    block = []
    captures = 0
    stream = None
    source = text.splitlines(keepends=True) if isinstance(text, str) else text
    for line_number, raw in enumerate(source, 1):
        line = raw
        line = line.strip()
        if not line:
            continue
        if line == "#" or line.startswith(CONSOLE_PREFIXES):
            continue
        if stream is not None:
            if line == "# end":
                try:
                    stream.finish(recover=recover)
                except (ValueError, KeyError) as exc:
                    raise ValueError(f"line {line_number}: {exc}") from exc
                stream = None
            elif allow_partial and not raw.endswith(("\n", "\r")):
                stream.rejected += 1
                print("Ignoring unterminated final stream line in partial mode.")
            else:
                try:
                    stream.feed(line)
                except StreamRowError as exc:
                    if not recover:
                        raise ValueError(f"line {line_number}: {exc}; omit --strict to analyze surviving samples") from exc
                    stream.rejected += 1
                    if stream.rejected <= 10:
                        print(f"WARNING: skipped line {line_number}: {exc}")
                    elif stream.rejected == 11:
                        print("WARNING: further damaged-row messages suppressed; total reported at end")
                except (ValueError, KeyError) as exc:
                    raise ValueError(f"line {line_number}: {exc}") from exc
            continue
        if line.startswith(STREAM_PREFIX):
            if block:
                raise ValueError("Stream started before previous capture ended")
            captures += 1
            print(f"--- Stream {captures} ---")
            stream = StreamAnalysis(line)
            continue
        if not block and line.startswith(("# R", "# status ", "# foc ", "# can ", "# motor_stop ", "# motor_stop_detail ")):
            continue
        if line.startswith(CAPTURE_PREFIXES):
            if block:
                raise ValueError("New capture before previous # end")
        elif not block:
            raise ValueError("Unexpected text outside capture")
        block.append(line)
        if line == "# end":
            captures += 1
            print(f"--- Capture {captures} ---")
            analyze("\n".join(block))
            block = []
    if stream is not None:
        if not allow_partial:
            raise ValueError("Truncated stream; use --allow-partial only to inspect the valid prefix")
        stream.finish(partial=True, recover=recover)
    if block or captures == 0:
        raise ValueError("Truncated or empty capture")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--strict", action="store_true", help="Fail on damaged/missing stream samples or incomplete recording")
    parser.add_argument("--recover", action="store_true", help="Compatibility option: damaged stream samples are skipped by default")
    parser.add_argument("--allow-partial", action="store_true", help="Compatibility option: partial stream analysis is enabled by default")
    args = parser.parse_args()
    if args.strict and (args.recover or args.allow_partial):
        parser.error("--strict cannot be combined with recovery options")
    try:
        with args.capture.open(encoding="utf-8-sig", errors="strict" if args.strict else "replace") as file:
            analyze_all(file, allow_partial=not args.strict, recover=not args.strict)
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(1, f"Invalid capture: {exc}\n")
