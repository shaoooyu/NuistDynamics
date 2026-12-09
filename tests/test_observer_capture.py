"""Production schema7 encoder/decoder contract, flags and live recorder."""
import io
import csv
import json
from pathlib import Path
import re
import struct
import sys
import unittest
import zlib

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import debug_binary as binary
from record_identification import record
from test_record_identification import DynamicPort, DelayedActionQueue


def frame(kind, seq, payload):
    prefix=struct.pack('<4sBBHI',b'NDB3',3,kind,len(payload),seq)+payload
    prefix=prefix.ljust(160,b'\0')
    return prefix+struct.pack('<I',zlib.crc32(prefix))


def flags_stream(flags):
    fields=list(binary.IDENT7_STRUCT.unpack(bytes(binary.IDENT7_STRUCT.size)))
    fields[0:3]=[1,2,1]
    fields[7]=2|(1<<3)|(1<<11)
    fields[-1]=flags
    return (frame(binary.BEGIN,0,struct.pack('<6I',9001,170000000,1,2,4,7))+
            frame(binary.SAMPLE,1,binary.IDENT7_STRUCT.pack(*fields)))


class ObserverCaptureTests(unittest.TestCase):
    def test_known_flags_match_firmware_header(self):
        # Fails when new C bits are added without updating the host contract.
        source=(ROOT/'User/app_observer.h').read_text()
        declared=[int(x) for x in re.findall(r'APP_OBSERVER_\w+\s*=\s*(\d+)U',source)]
        self.assertGreaterEqual(len(declared),13)
        mask=0
        for bit in declared: mask|=bit
        self.assertEqual(binary.OBSERVER_KNOWN_FLAGS,mask)

    def test_old_and_new_flags_survive_arbitrary_chunking(self):
        for flags in (0,517,519,1023,1024,1537,1539,2048,4096,6145,8191,8192,8193,16383):
            for chunk in (1,7,164,4096):
                with self.subTest(flags=flags,chunk=chunk):
                    stream=flags_stream(flags); decoder=binary.CaptureDecoder(io.BytesIO())
                    for i in range(0,len(stream),chunk): decoder.feed(stream[i:i+chunk])
                    self.assertEqual(decoder.samples,1)
                    self.assertEqual(decoder.last_sample['observer_flags'],flags)
                    self.assertFalse(decoder.decode_failed)

    def test_unknown_bits_still_rejected(self):
        for flags in (16384,16385,0x80000000):
            with self.subTest(flags=flags):
                decoder=binary.CaptureDecoder(io.BytesIO())
                with self.assertRaisesRegex(ValueError,'Unknown observer sample flags'):
                    decoder.feed(flags_stream(flags))
                self.assertTrue(decoder.decode_failed)

    def fixture(self,mode):
        path=ROOT/'build'/f'refactor_observer_{mode}.bin'
        self.assertTrue(path.exists(),'Run tests/run_refactor_tests.py to build production C fixtures')
        return path.read_bytes()

    def test_actual_c_schema7_and_fault_diagnostics(self):
        for mode in (1,2):
            for chunk in (1,137,8192):
                with self.subTest(mode=mode,chunk=chunk):
                    raw=self.fixture(mode); sink=io.BytesIO(); decoder=binary.CaptureDecoder(sink)
                    for i in range(0,len(raw),chunk):
                        decoder.feed(raw[i:i+chunk])
                    all_flags=0
                    for row in csv.DictReader(s for s in sink.getvalue().decode().splitlines() if not s.startswith('#')):
                        all_flags|=int(row['observer_flags'])
                    self.assertTrue(decoder.quality()['complete_without_loss'])
                    self.assertEqual(decoder.begin['schema'],7)
                    self.assertEqual(decoder.config.header['observer'],'gyro_hold_v4')
                    self.assertTrue(all_flags&1024)
                    self.assertTrue(all_flags&2048)
                    self.assertEqual(decoder.last_sample['faults'],0 if mode==1 else 8)

    def test_live_baseline_recorder_accepts_c_observer_stream(self):
        for mode in (1,2):
            raw=self.fixture(mode)
            # Separate initial stopped sample from active observer samples so
            # this reproduces 'Recording ready' followed by the first v2 flag.
            start=raw.find(b'NDB3')
            while raw[start+5]&63!=binary.SAMPLE: start+=164
            boundary=start+164
            actions=DelayedActionQueue('s')
            port=DynamicPort(b'# R id=9000 result=ok\r\n'+raw[:boundary],raw[boundary:],actions)
            raw_out,csv_out,quality=io.BytesIO(),io.BytesIO(),io.StringIO()
            now=0.
            def clock():
                nonlocal now
                now+=.01
                return now
            messages=[]
            record(port,raw_out,csv_out,quality,profile=1,baseline=True,
                   actions=actions,clock=clock,seconds=30,announce=messages.append)
            report=json.loads(quality.getvalue())
            self.assertTrue(report['complete_without_loss'])
            self.assertEqual(report['received_samples'],80)
            self.assertNotIn(b'@9003 ident start\n',port.commands)
            self.assertTrue(any('Recording ready' in s for s in messages))


if __name__=='__main__': unittest.main()
