import csv
import io
import json
from pathlib import Path
import queue
import random
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder, WireDecoder, decode_file
from moving_capture import MOTION, SLOW, EVENT, AUX_END, BIAS, AuxiliaryDecoder, LAYOUTS
from moving_overview import render
from record_identification import record
import bike


def decode(data):
    files=[io.BytesIO() for _ in range(4)]
    d=CaptureDecoder(files[0],expected_id=9001,moving=True,
                     motion_file=files[1],slow_file=files[2],event_file=files[3])
    rng=random.Random(431)
    while data:
        n=rng.randint(1,207);d.feed(data[:n]);data=data[n:]
    rows=[list(csv.DictReader(io.StringIO(f.getvalue().decode()))) for f in files[1:]]
    return d,files,rows


class MovingCaptureTests(unittest.TestCase):
    def test_bias_extension_real_firmware_and_old_metadata(self):
        sink=io.BytesIO(); main=io.BytesIO()
        d=CaptureDecoder(main,moving=True,bias_file=sink)
        raw=self.fixture()
        for i in range(0,len(raw),131): d.feed(raw[i:i+131])
        q=d.quality()['moving']
        self.assertEqual(d.config.header['version'], '17')
        self.assertEqual(len(d.config.values), 66)
        self.assertFalse(d.auxiliary.periodic_declared)
        self.assertNotIn('periodic.mode', d.config.values)
        self.assertTrue(q['bias_declared']);self.assertEqual(q['received_bias'],20)
        self.assertEqual(q['bias_algorithm'],'two_turn_control_v3')
        rr=list(csv.DictReader(io.StringIO(sink.getvalue().decode())))
        self.assertEqual([int(r['tick']) for r in rr],list(range(1,1001,50)))
        self.assertTrue(all(not int(r['flags'])&4 for r in rr)) # rear not enabled in fixture
        self.assertEqual(q['unavailable_transmitted'],0)
        # Old protocol remains accepted without adding keys to saved quality.
        old=AuxiliaryDecoder()
        old.meta(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable\r\n')
        self.assertNotIn('bias_declared',old.quality())
        with self.assertRaisesRegex(ValueError,'without metadata'):
            old.feed(BIAS,LAYOUTS[BIAS].pack(1,0,float('nan'),0,0,0,0,0,0,3,0))
        legacy=AuxiliaryDecoder()
        legacy.meta(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable bias=two_turn_shadow_v1 bias_hz=10 bias_bucket_ms=40 bias_turns=2 bias_min_rpm=15 bias_max_rpm=60 bias_settle_ms=1000\r\n')
        legacy.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,4,2,-.00002,0,0,7,0))
        self.assertNotIn('bias_algorithm',legacy.quality())

    def test_bias_control_state_semantics(self):
        d=AuxiliaryDecoder();d.metadata=True;d.bias_declared=d.bias_control=True
        for flags in (7|262144, 7|8, 7|8|131072|1024):
            with self.assertRaisesRegex(ValueError,'Invalid moving bias'):
                d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,4,2,-.00002,0,0,flags,0))
        d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,4,2,-.00002,0,0,7|8|131072|262144,0))

    def test_bias_v3_hold_and_fault_semantics(self):
        d=AuxiliaryDecoder();d.metadata=True;d.bias_declared=d.bias_control=True;d.bias_version=3
        base=7|131072|262144
        # Holding the integral must retain the valid estimate in the decoder.
        d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,6,2,0,0,0,base|4194304|1024,0))
        for flags,window in [(base|4194304|8,6),(base|1048576,6),(base,10.1),(base|8388608,6)]:
            with self.assertRaisesRegex(ValueError,'Invalid moving bias'):
                d.feed(BIAS,LAYOUTS[BIAS].pack(2,2,10,9,window,2,0,0,0,flags,0))
        d.feed(BIAS,LAYOUTS[BIAS].pack(2,2,float('nan'),9,0,0,0,0,0,3|16|1048576|2097152|1024,0))
        # v2 remains strict about new v3 flags.
        old=AuxiliaryDecoder();old.metadata=True;old.bias_declared=old.bias_control=True;old.bias_version=2
        with self.assertRaisesRegex(ValueError,'Invalid moving bias'):
            old.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,6,2,0,0,0,base|4194304,0))

    def test_bias_v2_metadata_still_accepted(self):
        old=AuxiliaryDecoder()
        old.meta(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable bias=two_turn_control_v2 bias_hz=10 bias_bucket_ms=40 bias_turns=2 bias_min_rpm=15 bias_max_rpm=60 bias_settle_ms=1000 bias_rate_gate_dps=2 bias_angle_gate_deg=0.75 bias_tracking_fraction=0.15 bias_tracking_floor_rpm=2 bias_stop_rpm=2 bias_stop_ms=1000\r\n')
        self.assertEqual(old.quality()['bias_algorithm'],'two_turn_control_v2')
        old.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,6,2,0,0,0,7|8|131072|262144,0))

    def test_bias_semantics_and_crc_loss(self):
        d=AuxiliaryDecoder();d.metadata=True;d.bias_declared=True
        with self.assertRaisesRegex(ValueError,'Invalid moving bias'):
            d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,float('nan'),0,4,2,0,0,0,7,0))
        with self.assertRaisesRegex(ValueError,'Invalid moving bias'):
            d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,0,4,1,0,0,0,7,0))
        d.feed(BIAS,LAYOUTS[BIAS].pack(1,0,10,9,4,2,-.00002,0,0,7,0))
        raw=bytearray(self.fixture());p=raw.index(b'NDX1')
        while raw[p+5]!=BIAS: p=raw.index(b'NDX1',p+64)
        raw[p+20]^=1
        decoded,_,_=decode(bytes(raw))
        self.assertEqual(decoded.quality()['moving']['received_bias'],19)
        self.assertEqual(decoded.quality()['moving']['unavailable_transmitted'],1)
        self.assertEqual(decoded.samples,1000)

    def fixture(self,name='normal'):
        return (ROOT/'build'/f'moving_{name}.bin').read_bytes()

    def test_real_c_cadence_values_and_events(self):
        d,_,(motion,slow,events)=decode(self.fixture())
        self.assertEqual(d.samples,1000)
        self.assertEqual(len(motion),40);self.assertEqual(len(slow),20)
        self.assertEqual([int(r['tick']) for r in motion],list(range(1,1001,25)))
        self.assertEqual([int(r['tick']) for r in slow],list(range(1,1001,50)))
        self.assertEqual(float(motion[10]['rear_target_rpm']),20)
        self.assertEqual(float(motion[30]['rear_target_rpm']),0)
        self.assertEqual(float(motion[0]['rear_actual_rpm']),19.5)
        self.assertFalse(int(motion[16]['flags'])&64) # stale but explicitly aged
        self.assertEqual(int(motion[16]['rear_age_ms']),100)
        self.assertEqual(motion[20]['rear_actual_rpm'],'nan') # invalid speed
        self.assertTrue(all(r['steer_actual_rad']=='nan' for r in motion))
        self.assertTrue(any(r['event']=='6' and r['a']=='1' for r in events))
        self.assertEqual(d.quality()['moving']['unavailable_transmitted'],0)
        self.assertTrue(d.quality()['complete_without_loss'])

    def test_crc_loss_recovers_main_and_reports_aux_loss(self):
        raw=bytearray(self.fixture());position=raw.index(b'NDX1');raw[position+20]^=1
        d,_,_=decode(bytes(raw))
        self.assertEqual(d.samples,1000)
        self.assertEqual(d.quality()['crc_errors'],1)
        self.assertEqual(d.quality()['moving']['unavailable_transmitted'],1)
        self.assertFalse(d.quality()['complete_without_loss'])

    def test_overflow_cancel_and_no_fake_success(self):
        d,_,_=decode(self.fixture('overflow'))
        self.assertGreater(d.quality()['moving']['end']['dropped'],0)
        self.assertGreater(d.quality()['mcu_dropped'],0)
        self.assertFalse(d.quality()['complete_without_loss'])
        d,_,_=decode(self.fixture('cancel'))
        self.assertEqual(d.end['reason'],1)
        self.assertGreater(d.quality()['moving']['end']['events_suppressed'],0)
        self.assertFalse(d.quality()['complete_without_loss'])

    def test_missing_aux_end_detected(self):
        raw=self.fixture();p=raw.rfind(b'NDX1');self.assertEqual(raw[p+5],AUX_END)
        d,_,_=decode(raw[:p]+raw[p+64:])
        self.assertTrue(d.quality()['normal_end'])
        self.assertIsNone(d.quality()['moving']['end'])
        self.assertFalse(d.quality()['complete_without_loss'])

    def test_semantics_reject_false_validity(self):
        d=AuxiliaryDecoder();d.metadata=True
        with self.assertRaisesRegex(ValueError,'validity'):
            d.feed(MOTION,LAYOUTS[MOTION].pack(1,0,20,float('nan'),0,6,float('nan'),float('nan'),0))

    def test_replay_and_plot_preserve_originals(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'replay.csv'
            result=decode_file(ROOT/'build/moving_normal.bin',path,path.with_suffix('.quality.json'),moving=True)
            self.assertTrue(result['complete_without_loss'])
            graph=render(path);ET.parse(graph)
            self.assertEqual(graph.parent.name,'analysis')
            self.assertIn('actual feedback unavailable',graph.read_text())
            with self.assertRaises(FileExistsError): render(path)
            with self.assertRaises(FileExistsError):
                decode_file(ROOT/'build/moving_normal.bin',path,path.with_suffix('.quality.json'),moving=True)

    def test_recording_negotiates_and_never_moves_vehicle(self):
        raw=self.fixture();actions=queue.Queue()
        class Port:
            def __init__(self):self.commands=[];self.chunks=[]
            def write(self,data):
                self.commands.append(data)
                if data==b'@9000 ident configure 1\n': self.chunks.append(b'# R id=9000 result=ok\r\n')
                if data==b'@9001 ident record moving\n':self.chunks.append(raw)
            def read(self,n):return self.chunks.pop(0) if self.chunks else b''
        p=Port();quality=io.StringIO();files=[io.BytesIO() for _ in range(5)]
        record(p,files[0],files[1],quality,profile=1,actions=actions,baseline=True,
               moving=True,motion_file=files[2],slow_file=files[3],event_file=files[4],announce=lambda *_:None)
        self.assertTrue(json.loads(quality.getvalue())['complete_without_loss'])
        self.assertEqual(p.commands,[b'@9000 ident configure 1\n',b'@9001 ident record moving\n'])
        args=bike.parser().parse_args(['record','--moving','--seconds','240'])
        self.assertTrue(args.moving)

if __name__=='__main__':unittest.main()
