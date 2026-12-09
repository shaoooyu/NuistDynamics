import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bike import Console
from rear_ground import fetch, brake_travel, save_main_travel


class Port:
    def __init__(self, drop):
        self.data = bytearray()
        self.drop = drop
        self.commands = []

    def write(self, wire):
        request, command = wire.decode().strip().split(' ', 1)
        self.commands.append(command)
        prefix = '# R id=' + request[1:] + ' result='
        lines = [prefix + 'ok']
        if command == 'rear trace status':
            lines += [prefix + 'ok generation=7 readable=1', prefix + 'end']
        elif command == 'rear status':
            lines = [prefix + 'ok stopped=1']
        elif command == 'rear trace fetch':
            crc = zlib.crc32(struct.pack('<11I', 1, 2, 2, 512, 4, 1, 8192, 1, 5000, 0, 0xffffffff))
            lines += ['OK SPEEDTRACE source=rear_can generation=7 samples=2 cpr=8192 zero=1 limit_ma=5000 fault=0 edir=-1 schema=2']
            for idx, target in enumerate((-200, 0)):
                crc = zlib.crc32(struct.pack('<IiHH8h', 40+4*idx, -123, 12, 1, 10, 20, -30, 40, -50, target, -110, 60), crc)
                if idx == 0 or not self.drop:
                    lines.append(f'SPEEDTRACE_ROW {idx},{40+4*idx},12,-123,{target},100,200,-500,-300,400,1,-110,600')
            lines += [f'OK SPEEDTRACE END samples=2 crc32={crc:08x}', prefix + 'end']
        else:
            raise AssertionError(command)
        self.data.extend(('\r\n'.join(lines) + '\r\n').encode())

    def read(self, _):
        out = bytes(self.data[:13])
        del self.data[:13]
        return out


class GroundFetchTests(unittest.TestCase):
    def test_wrapped_encoder_and_missing_endpoint(self):
        for direction in (1, -1):
            rows = [(i, (0xfffffff0 + i*24) % 2**32, (8100+direction*i*192) % 8192, 586)
                    for i in range(32)]
            full = brake_travel(rows,8192,direction,600,24)
            self.assertAlmostEqual(full['shaft_turns_500ms'], 0.48828)
            self.assertAlmostEqual(full['shaft_turns_to_low_speed'], 0.58594)
            partial = brake_travel(rows[:22]+rows[27:],8192,direction,600,24)
            self.assertIsNone(partial['shaft_turns_to_low_speed'])
            self.assertEqual(full['shaft_turns_500ms'], partial['shaft_turns_500ms'])

    def test_main_travel_with_timed_stop(self):
        with tempfile.TemporaryDirectory() as folder:
            manifest = Path(folder)/'run.run.json'
            (manifest.parent/'run.events.csv').write_text(
                'ms,event,a\n100,6,60002\n1100,6,60004\n')
            (manifest.parent/'run.motion.csv').write_text('ms,rear_actual_rpm\n' +
                ''.join(f'{t},-60\n' for t in range(60,1200,50)))
            save_main_travel(manifest)
            result=json.loads((manifest.parent/'run.travel.json').read_text())
            self.assertFalse(result['settled'])
            self.assertEqual(result['shaft_turns_500ms'],-0.5)
            self.assertEqual(result['shaft_turns_to_stop_request'],-1.0)

    def test_distance_error_along_reverse_command(self):
        with tempfile.TemporaryDirectory() as folder:
            manifest = Path(folder)/'reverse.run.json'
            manifest.write_text('{"stop_at_shaft_turns":1.5,"ground_stop_rpm_ms":[-60,5000]}')
            manifest.with_name('reverse.events.csv').write_text(
                'ms,event,a\n100,6,60001\n1100,6,60005\n2100,6,60003\n')
            manifest.with_name('reverse.motion.csv').write_text('ms,rear_actual_rpm\n' +
                ''.join(f'{t},-60\n' for t in range(60,2200,50)))
            save_main_travel(manifest)
            result = json.loads(manifest.with_name('reverse.travel.json').read_text())
            self.assertEqual((result['brake_trigger'], result['endpoint_error_turns']), ('distance', .5))

    def test_fragmented_export_and_partial_retry(self):
        with tempfile.TemporaryDirectory() as folder:
            manifest = Path(folder) / 'test.run.json'
            manifest.write_text('{"rear_trace_generation":7}')
            for drop, name in [(True, 'test.rear'), (False, 'test.rear-2')]:
                port = Port(drop)
                fetch(Console(port), manifest)
                result = json.loads((manifest.parent / (name+'.json')).read_text())
                self.assertEqual(result['crc_verified'], not drop)
                self.assertEqual(result['brake_index'], None if drop else 1)
                self.assertEqual(result['received_rows'], 1 if drop else 2)
                self.assertEqual(port.commands, ['rear trace status', 'rear status', 'rear trace fetch'])
            manifest.write_text('{"rear_trace_generation":9}')
            port = Port(False)
            with self.assertRaises(ValueError):
                fetch(Console(port), manifest)
            self.assertEqual(port.commands, ['rear trace status'])
