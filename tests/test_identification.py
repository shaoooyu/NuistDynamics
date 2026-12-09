import io
from pathlib import Path
import struct
import sys
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import debug_binary as binary


def frame(kind, seq, payload):
    prefix = b"NDB1" + struct.pack("<BBHI", 1, kind, len(payload), seq) + payload.ljust(84, b"\0")
    return prefix + struct.pack("<I", zlib.crc32(prefix))


def identification_fixture(samples=3, ident_phase=2, profile=1):
    packets = []

    def add(kind, payload):
        packets.append(frame(kind, len(packets), payload))

    add(binary.BEGIN, struct.pack("<6I", 9001, 170000000, 1, 2, 4, 2))
    metadata = [
        b"# identify_stream_v1 can_protocol=4 clock_hz=170000000 imu_only=0 divider=1 control_period_ms=2\r\n",
        b"# motor_config reaction_sign=1 iq_ma_per_nm=31250\r\n",
        b"# tuning rate_kp=8 roll_kp=13 speed_kp=0.00005\r\n",
        f"# identify version={3 if profile >= 11 else 2 if profile >= 9 else 1} profile={profile} peak_bound_nm={0.018 if profile >= 11 else 0.03 if profile >= 9 else 0.005} baseline_ticks=5000\r\n".encode(),
        (f"# identify_wave version=2 period_ticks=10000 bins=11,14,60 phase_rad={'0,2.0943951024,4.1887902048' if profile == 11 else '1.5707963268,0,3.1415926536'} scale=1/3 tone_peak_nm=0.006 cycles=6 ramp_ticks=1000 rest_ticks=10000 envelope=smoothstep\r\n".encode() if profile >= 11 else
         b"# identify_wave version=1 period_ticks=10000 bins=4,6,9,11,14,18,24,32,44,60 scale=1/10.01 cycles=4\r\n"),
        b"tick,ms,imu_seq,imu_age_cycles,motor_age_ms,run_id,ident_tick,mode,ident_phase,ident_reason,ident_profile,flags,faults,roll_rad,rate_rad_s,wheel_rpm,base_nm,requested_nm,applied_nm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,foc_status,ilimit_ma,tx_seq,ack_seq,vq_mv,vbus_mv\r\n",
    ]
    for text in metadata:
        for start in range(0, len(text), 84):
            part = text[start:start + 84]
            flags = binary.META
            if start == 0:
                flags |= binary.FIRST
            if start + 84 >= len(text):
                flags |= binary.LAST
            add(flags, part)

    for tick in range(1, samples + 1):
        # mode=4, reason=0, selected profile, flags=0x12, faults=0
        status = 4 | (ident_phase << 3) | (profile << 11) | (0x12 << 15)
        values = [tick, 100 + tick, 10 + tick, 0, 0, 77, tick - 1, status,
                  0.01, -0.02, 12.5, 0.03, 0.0004, 0.0004, 0.0005,
                  0.0004, 0.1, 100, -617, 231, 12000, 42, 42, -1501, 48000]
        add(binary.SAMPLE, struct.pack("<8I9fhhHHHHhH", *values))
    add(binary.END, struct.pack("<12I", 9001, 0, samples, 0, samples, 100, 100, 20, 0, 0, 0, 0))
    return b"".join(packets)


class IdentificationDecoderTests(unittest.TestCase):
    def test_new_profiles_survive_packed_status_and_unknown_is_rejected(self):
        for profile in (9, 10, 11, 12):
            with self.subTest(profile=profile):
                decoder = binary.CaptureDecoder(io.BytesIO(), expected_id=9001)
                decoder.feed(identification_fixture(profile=profile))
                self.assertTrue(decoder.quality()['complete_without_loss'])
                self.assertEqual(decoder.last_sample['ident_profile'], profile)
        decoder = binary.CaptureDecoder(io.BytesIO(), expected_id=9001)
        decoder.feed(identification_fixture(profile=13))
        self.assertEqual(decoder.samples, 0)
        self.assertGreater(decoder.semantic_errors, 0)

    def test_schema2_fragmented_metadata_and_status(self):
        output = io.BytesIO()
        decoder = binary.CaptureDecoder(output, expected_id=9001)
        raw = identification_fixture()
        for width in (1, 7, 83, 101):
            output.seek(0)
            output.truncate()
            decoder = binary.CaptureDecoder(output, expected_id=9001)
            for start in range(0, len(raw), width):
                decoder.feed(raw[start:start + width])
            quality = decoder.quality()
            self.assertTrue(quality["metadata_complete"], quality)
            self.assertTrue(quality["complete_without_loss"], quality)
            self.assertEqual(decoder.samples, 3)
            self.assertEqual(decoder.last_sample["mode"], 4)
            self.assertEqual(decoder.last_sample["ident_phase"], 2)
            self.assertEqual(decoder.last_sample["ident_profile"], 1)
            self.assertEqual(decoder.last_sample["flags"], 0x12)
            self.assertEqual(decoder.last_sample["iq_cmd_ma"], 200)
            self.assertIn(b"requested_nm", output.getvalue())

    def test_schema2_rejects_non_500_hz_divider(self):
        output = io.BytesIO()
        decoder = binary.CaptureDecoder(output, expected_id=9001)
        with self.assertRaises(ValueError):
            decoder.feed(frame(binary.BEGIN, 0, struct.pack("<6I", 9001, 170000000, 2, 2, 4, 2)))

    def test_schema2_rejects_reserved_status_bit(self):
        output = io.BytesIO()
        decoder = binary.CaptureDecoder(output, expected_id=9001)
        raw = identification_fixture(samples=1)
        # Locate the first SAMPLE and set packed_status bit 31, then rebuild CRC.
        index = raw.find(b"NDB1", 100)
        while index >= 0:
            tagged = raw[index + 5]
            if tagged & 0x3f == binary.SAMPLE:
                damaged = bytearray(raw[index:index + 100])
                status = struct.unpack_from("<I", damaged, 12 + 7 * 4)[0] | 0x80000000
                struct.pack_into("<I", damaged, 12 + 7 * 4, status)
                struct.pack_into("<I", damaged, 96, zlib.crc32(damaged[:96]))
                raw = raw[:index] + bytes(damaged) + raw[index + 100:]
                break
            index = raw.find(b"NDB1", index + 4)
        decoder.feed(raw)
        self.assertEqual(decoder.samples, 0)
        self.assertGreater(decoder.semantic_errors, 0)
        self.assertFalse(decoder.quality()["complete_without_loss"])


if __name__ == "__main__":
    unittest.main()
