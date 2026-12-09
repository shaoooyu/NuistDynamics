"""NDB1/NDB2 fixed-frame decoder and loss diagnostics (standard library only)."""
import json
import struct
import zlib
from config_contract import ConfigMetadata
from pathlib import Path
from moving_capture import AuxiliaryDecoder, LAYOUTS, MOTION, SLOW, EVENT, AUX_END

MAGIC = b"NDB1"
MAGIC2 = b"NDB2"
MAGIC3 = b"NDB3"
MAGIC_AUX = b"NDX1"
FRAME3_SIZE = 164
FRAME_SIZE = 100
FRAME2_SIZE = 128
PAYLOAD_SIZE = 84
BEGIN, SAMPLE, META, REPLY, END = range(1, 6)
FIRST, LAST = 0x80, 0x40
SAMPLE_STRUCT = struct.Struct("<11I6fhhHHHHhH")
IDENT_STRUCT = struct.Struct("<8I9fhhHHHHhH")
IDENT3_STRUCT = struct.Struct("<3If4I9fhhHHHHhH")
IDENT4_STRUCT = struct.Struct("<3If4I9fhhHHHHhH6fI")
IDENT5_STRUCT = struct.Struct("<3If4I9fhhHHHHhH6fI9f")
IDENT6_STRUCT = struct.Struct("<3If4I9fhhHHHHhH6fI8fI")
IDENT7_STRUCT = IDENT6_STRUCT
IDENT8_STRUCT = struct.Struct("<3If4I9fhhHHHHhH6fI2fI5fI")
# app_observer.h: v1 bits 0..9, hold-v2/v3 adds ANGLE_UPDATED (10),
# UNCERTAIN (11), PREDICTION_TIMEOUT (12), v4 HELD_CORRECTION (13).
# Wire layout stays schema7; older captures retain their original flag meaning.
OBSERVER_KNOWN_FLAGS = 0x3fff
IDENT_COLUMNS = ("tick,ms,imu_seq,imu_age_cycles,motor_age_ms,run_id,ident_tick,"
                 "mode,ident_phase,ident_reason,ident_profile,flags,faults,roll_rad,"
                 "rate_rad_s,wheel_rpm,base_nm,requested_nm,applied_nm,torque_cmd_nm,"
                 "roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,foc_status,ilimit_ma,"
                 "tx_seq,ack_seq,vq_mv,vbus_mv").split(",")
IDENT3_COLUMNS = IDENT_COLUMNS.copy()
IDENT3_COLUMNS[3] = 'rate_filtered_rad_s'
IDENT3_COLUMNS.insert(13, 'filter_valid')
IDENT4_COLUMNS = IDENT3_COLUMNS + ['rate_slow_rad_s', 'nominal_raw_nm', 'dynamic_added_nm',
    'dynamic_shadow_nm', 'dynamic_roll_ref_rad', 'dynamic_rate_ref_rad_s', 'dynamic_flags']
IDENT5_COLUMNS = IDENT4_COLUMNS + ["nominal_limited_nm","nominal_roll_ref_rad","nominal_rate_ref_rad_s","speed_i","angle_i","rate_i","speed_d","angle_d","rate_d"]
IDENT6_COLUMNS = IDENT5_COLUMNS[:41] + ["slow_applied_rad","slow_next_rad","slow_wheel_rad_s","slow_candidate_nm","slow_quiet_ms","slow_flags"]
IDENT7_COLUMNS = IDENT5_COLUMNS[:41] + ["observer_estimate_rad","observer_predicted_rad","observer_bias_rad_s","observer_innovation_rad","observer_correction_rad","observer_flags"]
IDENT8_COLUMNS = IDENT3_COLUMNS + ['lqr_previous_nm','lqr_raw_nm','lqr_limited_nm',
    'lqr_reference_rad','lqr_wheel_rad_s','lqr_legacy_nm','lqr_flags',
    'slow_applied_rad','slow_next_rad','slow_flags',*IDENT7_COLUMNS[41:]]
END_KEYS = ("id", "reason", "samples", "dropped", "ticks", "period_min_cycles",
            "period_max_cycles", "work_max_cycles", "overruns", "uart_errors",
            "tx_aborts", "discarded_queued")


class WireDecoder:
    """Incremental mixed text/framed transport, also usable when joining a stream.

    After the first valid frame, only a validated END returns to text mode.
    A caller may explicitly watch a recovery query's text reply after END loss;
    this emits the reply without inventing END or changing framing mode.
    Resynchronization searches for magic AND validates the entire CRC frame.
    Text is reassembled only from contiguous fragments; no damaged line repair.
    """
    def __init__(self, text_prefixes=(b'#',)):
        self.text_prefixes = text_prefixes
        self.buffer = bytearray()
        self.binary = False
        self.expected = None
        self.fragment = None
        self.text_reply_prefix = None
        self.stats = dict(frames=0, crc_errors=0, invalid_frames=0,
                          skipped_bytes=0, missing_frames=0, sequence_errors=0,
                          incomplete_messages=0)

    def expect_text_reply(self, request_id):
        """Watch one outstanding recovery query, outside valid CRC frames only."""
        self.text_reply_prefix = f"# R id={request_id} ".encode("ascii")

    def _discard_message(self):
        if self.fragment is not None:
            self.stats["incomplete_messages"] += 1
            self.fragment = None

    def feed(self, data):
        self.buffer.extend(data)
        events = []
        while self.buffer:
            if self.buffer.startswith((MAGIC, MAGIC2, MAGIC3, MAGIC_AUX)):
                auxiliary = self.buffer.startswith(MAGIC_AUX)
                newest = self.buffer.startswith(MAGIC3)
                extended = self.buffer.startswith(MAGIC2)
                frame_size = 64 if auxiliary else FRAME3_SIZE if newest else FRAME2_SIZE if extended else FRAME_SIZE
                capacity = frame_size - 16
                if len(self.buffer) < frame_size:
                    break
                frame = self.buffer[:frame_size]
                version, tagged, size, seq = struct.unpack_from("<BBHI", frame, 4)
                kind, flags = tagged & 0x3f, tagged & 0xc0
                if zlib.crc32(frame[:-4]) != struct.unpack_from("<I", frame, frame_size-4)[0]:
                    self.stats["crc_errors"] += 1
                    self.stats["skipped_bytes"] += 1
                    del self.buffer[0]
                    continue
                valid = (version == (3 if newest else 2 if extended else 1) and size <= capacity and
                         ((kind in (META, REPLY) and size > 0) or
                          (flags == 0 and (kind, size) in ((BEGIN, 24), (SAMPLE, capacity), (END, 48)))))
                if auxiliary:
                    valid = version == 1 and flags == 0 and kind in LAYOUTS and size == LAYOUTS[kind].size
                if not valid or any(frame[12 + size:-4]):
                    self.stats["invalid_frames"] += 1
                    self.stats["skipped_bytes"] += frame_size
                    del self.buffer[:frame_size]
                    self._discard_message()
                    continue
                del self.buffer[:frame_size]
                self.binary = True
                self.stats["frames"] += 1
                if self.expected is not None:
                    gap = (seq - self.expected) & 0xffffffff
                    if gap >= 0x80000000:
                        self.stats["sequence_errors"] += 1
                        self._discard_message()
                        continue  # Duplicate or stale frame, do not append samples twice.
                    if gap:
                        self.stats["missing_frames"] += gap
                        self._discard_message()
                elif seq:
                    self.stats["missing_frames"] += seq
                self.expected = (seq + 1) & 0xffffffff
                payload = bytes(frame[12:12 + size])
                if kind in (META, REPLY):
                    if flags & FIRST:
                        self._discard_message()
                        self.fragment = (kind, bytearray())
                    if self.fragment is None or self.fragment[0] != kind:
                        self.stats["incomplete_messages"] += 1
                        self.fragment = None
                        continue
                    self.fragment[1].extend(payload)
                    if len(self.fragment[1]) >= 1024:
                        self._discard_message()
                        continue
                    if flags & LAST:
                        text = bytes(self.fragment[1])
                        self.fragment = None
                        if (text.endswith(b"\r\n") and b"\n" not in text[:-2] and
                                all(32 <= b <= 126 for b in text[:-2])):
                            events.append((kind, text))
                        else:
                            self.stats["invalid_frames"] += 1
                else:
                    self._discard_message()
                    events.append((kind, payload))
                    if kind == END:
                        self.binary = False
                        self.expected = None
                continue
            positions = [p for p in (self.buffer.find(m) for m in (MAGIC, MAGIC2, MAGIC3, MAGIC_AUX)) if p >= 0]
            magic = min(positions, default=-1)
            if self.binary:
                prefix = self.text_reply_prefix
                text = self.buffer.find(prefix) if prefix is not None else -1
                if text >= 0 and (magic < 0 or text < magic):
                    # Preserve fragmented replies, including a preceding broken
                    # frame byte (the real failure ended with b'N# R ...').
                    self.stats["skipped_bytes"] += text
                    del self.buffer[:text]
                    newline = self.buffer.find(b"\n")
                    if newline < 0 and len(self.buffer) < 512:
                        break
                    if 0 <= newline < 512:
                        line = bytes(self.buffer[:newline + 1])
                        if line.endswith(b"\r\n") and all(32 <= b <= 126 for b in line[:-2]):
                            del self.buffer[:newline + 1]
                            self._discard_message()
                            events.append((0, line))
                            continue
                    self.stats["skipped_bytes"] += 1
                    del self.buffer[0]
                    continue
                keep = max(3, len(prefix) - 1) if prefix is not None else 3
                skip = magic if magic >= 0 else max(0, len(self.buffer) - keep)
                if not skip:
                    break
                self.stats["skipped_bytes"] += skip
                del self.buffer[:skip]
                continue
            newline = self.buffer.find(b"\n")
            if magic >= 0 and (newline < 0 or magic < newline):
                self.stats["skipped_bytes"] += magic
                del self.buffer[:magic]
            elif newline >= 0:
                line = bytes(self.buffer[:newline + 1])
                del self.buffer[:newline + 1]
                if line.startswith(self.text_prefixes) and all(b in (9, 10, 13) or 32 <= b <= 126 for b in line):
                    events.append((0, line))
                else:
                    self.stats["skipped_bytes"] += len(line)
            elif len(self.buffer) > 4096:
                self.stats["skipped_bytes"] += len(self.buffer) - 3
                del self.buffer[:-3]
            else:
                break
        return events


class CaptureDecoder:
    """Decode one recording to compatible CSV while retaining wire diagnostics."""
    def __init__(self, csv_file, expected_id=None, *, moving=False, motion_file=None, slow_file=None, event_file=None, bias_file=None, periodic_file=None, momentum_file=None, equilibrium_file=None, fast_file=None):
        self.auxiliary = AuxiliaryDecoder(motion_file, slow_file, event_file, required=moving, bias=bias_file, periodic=periodic_file, momentum=momentum_file, equilibrium=equilibrium_file, fast=fast_file)
        self.wire = WireDecoder()
        self.file = csv_file
        self.expected_id = expected_id
        self.begin = self.end = None
        self.samples = 0
        self.metadata = set()
        self.config = ConfigMetadata()
        self.sample_tick_gaps = 0
        self.max_sample_gap_ticks = 0
        self.last_tick = None
        self.semantic_errors = 0
        self.decode_failed = False
        self.last_sample = None

    def missing_metadata(self):
        required = {b"# motor_config ", b"# tuning ", b"tick,"}
        if self.begin and self.begin["schema"] in (2, 3, 4, 5, 6, 7, 8):
            required.update((b"# identify_stream_v1 ", b"# identify ", b"# identify_wave "))
            if self.begin['schema'] in (3, 4, 5, 6, 7, 8):
                required.add(b'# rate_filter ')
            if self.begin['schema'] in (4,5,6,7,8):
                required.add(b'# dynamic ')
        else:
            required.add(b"# debug_stream_v1 ")
        if self.begin and self.begin['schema']==8: required.add(b'# lqr ')
        missing = required-self.metadata
        if self.auxiliary.required and not self.auxiliary.metadata:
            missing.add(b'# moving_v1 ')
        if (self.auxiliary.required and (self.config.values.get('fast.mode',0) or self.config.values.get('equilibrium.moving_mode',0)) and not self.auxiliary.fast_declared):
            missing.add(b'# moving_v1 fast=<supported algorithm> ')
        if self.auxiliary.fast_algorithm=='momentum_fast_v2' and self.config.values.get('fast.profile') not in (0,1,2):
            missing.add(b'# cfg fast.profile=<0/1/2> ')
        if self.auxiliary.fast_algorithm=='momentum_fast_v3' and self.config.values.get('fast.profile') not in (0,1,2,3):
            missing.add(b'# cfg fast.profile=<0/1/2/3> ')
        if (self.auxiliary.required and self.config.values.get('equilibrium.mode',0) and
                not self.auxiliary.equilibrium_declared):
            missing.add(b'# moving_v1 equilibrium=<supported algorithm> ')
        if not self.config.complete(): missing.add(b"# complete_config ")
        return sorted(missing)

    def metadata_complete(self):
        return not self.missing_metadata()

    def feed(self, data):
        self.decode_failed = True
        events = self.wire.feed(data)
        for kind, payload in events:
            if kind == BEGIN:
                if self.begin is not None or self.end is not None:
                    raise ValueError("Unexpected second binary stream")
                values = struct.unpack("<6I", payload)
                self.begin = dict(zip(("id", "clock_hz", "divider", "control_period_ms", "can_protocol", "schema"), values))
                if (self.begin["schema"] not in (1, 2, 3, 4, 5, 6, 7, 8) or self.begin["can_protocol"] not in (4, 5) or
                        self.begin["divider"] not in (1, 2, 5) or not self.begin["clock_hz"] or
                        self.begin["control_period_ms"] != 2 or
                        (self.begin["schema"] in (2, 3, 4, 5, 6, 7, 8) and self.begin["divider"] != 1)):
                    raise ValueError("Unsupported binary stream schema/configuration")
                if self.begin["schema"] in (5,6,7,8): self.config.required=True
                if self.expected_id is not None and self.begin["id"] != self.expected_id:
                    raise ValueError("Binary stream belongs to a different request")
            elif kind == SAMPLE:
                if self.end is not None:
                    raise ValueError("Sample received after binary END")
                if self.begin is None:
                    # Same-size schemas cannot be distinguished without BEGIN.
                    self.semantic_errors += 1
                    continue
                schema8 = self.begin['schema'] == 8
                schema7 = self.begin['schema'] == 7
                schema6 = self.begin['schema'] == 6
                schema5 = self.begin['schema'] in (5,6,7,8)
                schema4 = self.begin['schema'] in (4,5,6,7,8)
                schema3 = self.begin['schema'] in (3,4,5,6,7,8)
                identify = self.begin["schema"] in (2,3,4,5,6,7,8)
                layout = IDENT8_STRUCT if schema8 else IDENT7_STRUCT if schema7 else IDENT6_STRUCT if schema6 else IDENT5_STRUCT if schema5 else IDENT4_STRUCT if schema4 else IDENT3_STRUCT if schema3 else IDENT_STRUCT if identify else SAMPLE_STRUCT
                if len(payload) != layout.size:
                    raise ValueError('Sample size does not match BEGIN schema')
                fields = list(layout.unpack(payload))
                if self.begin:
                    divider = self.begin["divider"]
                    delta = fields[0] - (self.last_tick if self.last_tick is not None else 1 - divider)
                    if delta <= 0 or delta % divider:
                        self.semantic_errors += 1
                        continue
                    if self.last_tick is not None:
                        self.max_sample_gap_ticks = max(self.max_sample_gap_ticks, delta)
                    self.sample_tick_gaps += delta // divider - 1
                self.last_tick = fields[0]
                if identify:
                    status = fields[7]
                    parts = [status & 7, (status >> 3) & 7, (status >> 6) & 31,
                             (status >> 11) & (31 if schema3 else 15),
                             (status >> (16 if schema3 else 15)) & 255,
                             (status >> (24 if schema3 else 23)) & (127 if schema3 else 255)]
                    if (not schema3 and status >> 31) or parts[0] > 4 or parts[1] > 6 or parts[2] > 13 or parts[3] > (22 if schema3 else 12):
                        self.semantic_errors += 1
                        continue
                    if schema3:
                        parts.append((status >> 31) & 1)
                    fields = fields[:7] + parts + fields[8:]
                    shift = int(schema3)
                    fields[22+shift] *= 2
                    fields[23+shift] *= 2
                    if schema4 and fields[37] & ~127:
                        raise ValueError('Unknown dynamic sample flags')
                    if schema6 and fields[46] & ~511: raise ValueError('Unknown slow sample flags')
                    if (schema7 or schema8) and fields[46] & ~OBSERVER_KNOWN_FLAGS:
                        raise ValueError(f'Unknown observer sample flags: 0x{fields[46]:X}')
                    if schema8 and fields[40] & ~511: raise ValueError('Unknown slow sample flags')
                    self.last_sample = dict(zip(IDENT8_COLUMNS if schema8 else IDENT7_COLUMNS if schema7 else IDENT6_COLUMNS if schema6 else IDENT5_COLUMNS if schema5 else IDENT4_COLUMNS if schema4 else IDENT3_COLUMNS if schema3 else IDENT_COLUMNS, fields))
                    lo, hi = 13+shift, 22+shift
                else:
                    fields[17] *= 2
                    fields[18] *= 2
                    lo, hi = 11, 17
                line = ",".join(format(v, ".9g") if lo <= i < hi or (schema3 and i==3) or (schema4 and 31 <= i < 37) or (schema5 and i>=38 and not ((schema6 or schema7 or schema8) and i==46 or schema8 and i==40)) else str(v)
                                for i, v in enumerate(fields)) + "\r\n"
                self.file.write(line.encode("ascii"))
                self.samples += 1
            elif kind == META:
                self.auxiliary.meta(payload)
                self.config.feed(payload.decode("ascii"))
                for prefix in (b"# debug_stream_v1 ", b"# identify_stream_v1 ",
                               b"# identify ", b"# identify_wave ", b"# rate_filter ", b"# dynamic ", b"# lqr ", b"# motor_config ", b"# tuning ", b"tick,"):
                    if payload.startswith(prefix):
                        if prefix in self.metadata:
                            raise ValueError("Duplicate binary metadata")
                        self.metadata.add(prefix)
                if self.begin and self.begin['schema'] in (3,4,5,6,7,8) and payload.startswith(b'tick,'):
                    expected_columns = IDENT8_COLUMNS if self.begin['schema']==8 else IDENT7_COLUMNS if self.begin['schema']==7 else IDENT6_COLUMNS if self.begin['schema']==6 else IDENT5_COLUMNS if self.begin['schema']==5 else IDENT4_COLUMNS if self.begin['schema']==4 else IDENT3_COLUMNS
                    if payload.decode('ascii').strip().split(',') != expected_columns:
                        raise ValueError(f"Schema {self.begin['schema']} header mismatch")
                self.file.write(payload)
            elif kind in LAYOUTS:
                if self.begin is None or self.end is not None:
                    raise ValueError('Auxiliary frame outside capture')
                self.auxiliary.feed(kind, payload)
            elif kind == END:
                if self.end is not None:
                    raise ValueError("Unexpected second binary END")
                self.end = dict(zip(END_KEYS, struct.unpack("<12I", payload)))
                expected = self.expected_id if self.expected_id is not None else (self.begin or {}).get("id")
                if expected is not None and self.end["id"] != expected:
                    raise ValueError("Binary END belongs to a different request")
                if self.end["reason"] not in (0, 1):
                    raise ValueError("Unknown binary END reason")
                if self.end["reason"] == 0:
                    totals = " ".join(f"{key}={self.end[key]}" for key in END_KEYS[2:-1])
                    self.file.write((f"# stream_end {totals}\r\n# end\r\n"
                                     f"# R id={self.end['id']} result=end\r\n").encode("ascii"))
                else:
                    self.file.write((f"# R id={self.end['id']} result=cancelled samples={self.end['samples']} "
                                     f"discarded_queued={self.end['discarded_queued']}\r\n").encode("ascii"))
            else:
                self.file.write(payload)
        self.decode_failed = False
        return events

    def quality(self):
        normal = self.end is not None and self.end["reason"] == 0
        unavailable = None if self.end is None or self.end["samples"] < self.samples else self.end["samples"] - self.samples
        stats = dict(self.wire.stats)
        stats.update(begin_received=self.begin is not None, end_received=self.end is not None,
                     normal_end=normal, metadata_complete=self.metadata_complete(),
                     received_samples=self.samples, unavailable_transmitted=unavailable,
                     sample_tick_gaps=self.sample_tick_gaps, semantic_errors=self.semantic_errors,
                     max_sample_gap_ms=self.max_sample_gap_ticks * (self.begin or {}).get('control_period_ms', 2),
                     decode_failed=self.decode_failed,
                     mcu_dropped=None if self.end is None else self.end["dropped"],
                     discarded_queued=None if self.end is None else self.end["discarded_queued"],
                     pending_bytes=len(self.wire.buffer), pending_message=self.wire.fragment is not None)
        stats["complete_without_loss"] = bool(normal and self.begin and self.metadata_complete() and
            unavailable == 0 and self.end["dropped"] == 0 and self.end["discarded_queued"] == 0 and
            not self.decode_failed and not self.sample_tick_gaps and not self.semantic_errors and not self.wire.fragment and
            not any(stats[k] for k in ("crc_errors", "invalid_frames", "missing_frames", "sequence_errors", "incomplete_messages", "skipped_bytes", "pending_bytes")))
        if self.auxiliary.required:
            stats['moving'] = self.auxiliary.quality()
            stats['complete_without_loss'] &= stats['moving']['complete_without_loss']
        return stats


def decode_file(source, destination, quality_path, *, moving=False):
    """Create new derived files; preserve originals, including incomplete captures."""
    from contextlib import ExitStack
    side_paths = [Path(destination).with_suffix(s) for s in ('.motion.csv','.slow.csv','.events.csv','.bias.csv','.periodic.csv','.momentum.csv','.equilibrium.csv','.fast.csv')] if moving else []
    for path in (destination, quality_path, *side_paths):
        if Path(path).exists():
            raise FileExistsError(path)
    with ExitStack() as stack:
        raw = stack.enter_context(Path(source).open('rb'))
        csv_file = stack.enter_context(Path(destination).open('xb'))
        extra = dict(zip(('motion_file','slow_file','event_file','bias_file','periodic_file','momentum_file','equilibrium_file','fast_file'),
                         [stack.enter_context(p.open('xb')) for p in side_paths]))
        decoder = CaptureDecoder(csv_file, moving=moving, **extra)
        try:
            while data := raw.read(65536):
                decoder.feed(data)
        finally:
            with Path(quality_path).open("x", encoding="utf-8") as report:
                json.dump(decoder.quality(), report, indent=2)
                report.write("\n")
    return decoder.quality()


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", type=Path, help="CSV path; defaults to input stem.csv")
    parser.add_argument('--moving', action='store_true', help='Also export motion/slow/events CSV sidecars')
    args = parser.parse_args()
    destination = args.output or args.input.with_suffix(".csv")
    try:
        result = decode_file(args.input, destination, destination.with_suffix(".quality.json"), moving=args.moving)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Decode failed: {exc}\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
