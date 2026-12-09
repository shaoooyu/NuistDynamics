"""Real C dynamic telemetry, recovery, controller audit and recorder gates."""
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder, WireDecoder, BEGIN, SAMPLE, META, REPLY, FIRST, LAST
from analyze_dynamic_feedback import analyze, audit_arrays
from analyze_phase_blocks import load_audited
from record_identification import record
from test_record_identification import DynamicPort, DelayedActionQueue


def packet(kind, sequence, payload):
    raw=struct.pack('<4sBBHI',b'NDB2',2,kind,len(payload),sequence)+payload
    raw=raw.ljust(124,b'\0')
    return raw+struct.pack('<I',zlib.crc32(raw))


def rewrite(raw, transform):
    result=[]; sequence=0
    for kind,payload in WireDecoder().feed(raw):
        payload=transform(kind,payload)
        if payload is None: continue
        if kind==0:
            result.append(payload); continue
        if kind in (META,REPLY):
            for start in range(0,len(payload),84):
                flags=(FIRST if start==0 else 0)|(LAST if start+84>=len(payload) else 0)
                result.append(packet(kind|flags,sequence,payload[start:start+84])); sequence+=1
        else:
            result.append(packet(kind,sequence,payload)); sequence+=1
    return b''.join(result)


class DynamicCaptureTests(unittest.TestCase):
    def fixture(self,mode='on',profile=17):
        suffix='_p21' if profile==21 else ''
        path=ROOT/'tests'/'fixtures'/f'dynamic_{mode}{suffix}.bin'
        self.assertTrue(path.exists(),'Run C test_console_control first')
        return path.read_bytes()

    def host(self,raw,dynamic='on',baseline=False,expected_error=None,profile=17):
        first_sample=raw.find(b'NDB2')
        while raw[first_sample+5]&63!=SAMPLE: first_sample+=128
        first,rest=raw[:first_sample+128],raw[first_sample+128:]
        prefix=(''.join(f'# R id={i} result=ok\r\n' for i in range(8990,8994))+
                '# R id=9000 result=ok\r\n').encode()
        actions=DelayedActionQueue('s'); port=DynamicPort(prefix+first,rest,actions)
        raw_out,csv_out,quality=io.BytesIO(),io.BytesIO(),io.StringIO()
        now=0.
        def clock():
            nonlocal now
            now+=.01; return now
        messages=[]
        def run():
            record(port,raw_out,csv_out,quality,profile=profile,actions=actions,seconds=30,
                   clock=clock,announce=messages.append,dynamic=dynamic,baseline=baseline)
        if expected_error:
            with self.assertRaisesRegex(ValueError,expected_error): run()
            self.assertNotIn(b'@9003 ident start\n',port.commands)
        else: run()
        return port,json.loads(quality.getvalue()),messages

    def test_real_c_both_modes_and_arbitrary_chunks(self):
        for mode in ('on','shadow'):
            raw=self.fixture(mode)
            for size in (1,7,257,len(raw)):
                with self.subTest(mode=mode,size=size):
                    sink=io.BytesIO(); decoder=CaptureDecoder(sink)
                    for start in range(0,len(raw),size): decoder.feed(raw[start:start+size])
                    self.assertEqual(decoder.begin['schema'],4)
                    self.assertTrue(decoder.quality()['complete_without_loss'])
                    self.assertEqual(decoder.samples,400)
                    s=decoder.last_sample
                    self.assertAlmostEqual(s['base_nm'],s['dynamic_shadow_nm'] if mode=='on' else s['nominal_raw_nm'],7)

    def test_actual_c_controller_and_corrupt_recurrence(self):
        for mode in ('on','shadow'):
            raw=self.fixture(mode)
            with tempfile.TemporaryDirectory() as tmp:
                path=Path(tmp)/'trial.csv'; sink=io.BytesIO(); CaptureDecoder(sink).feed(raw)
                path.write_bytes(sink.getvalue()); path.with_suffix('.bin').write_bytes(raw)
                result=analyze(path)
                self.assertGreater(result['adjacent_samples'],390)
                self.assertLess(max(result['error_max'].values()),1e-6)
                lines,d,_,_=load_audited(path)
                d['rate_slow_rad_s'][50]+=.01
                with self.assertRaisesRegex(ValueError,'slow_recurrence'): audit_arrays(lines,d)

    def test_crc_loss_and_resynchronization(self):
        raw=self.fixture(); begin=raw.find(b'NDB2')
        samples=[i for i in range(begin,len(raw),128) if raw[i+5]&63==SAMPLE]
        selected=samples[100]
        damaged=bytearray(raw); damaged[selected+37]^=1
        for stream in (bytes(damaged),raw[:selected]+raw[selected+128:]):
            decoder=CaptureDecoder(io.BytesIO()); decoder.feed(stream)
            self.assertEqual(decoder.samples,399)
            self.assertEqual(decoder.quality()['missing_frames'],1)
            self.assertEqual(decoder.last_sample['tick'],400)
            self.assertFalse(decoder.quality()['complete_without_loss'])

    def test_recorder_orders_configuration_and_baseline_never_injects(self):
        for mode in ('on','shadow'):
            port,quality,messages=self.host(self.fixture(mode),dynamic=mode,baseline=True)
            self.assertEqual(port.commands[:6],[b'@8990 param begin\n',
                f'@8991 param set dynamic.mode {mode}\n'.encode(),b'@8992 param set filter.rate.mode on\n',
                b'@8993 param apply\n',b'@9000 ident configure 17\n',b'@9001 ident record\n'])
            self.assertTrue(quality['complete_without_loss'])
            self.assertNotIn(b'@9003 ident start\n',port.commands)
            self.assertTrue(any('Recording ready: baseline only' in m for m in messages))
        port,_,_=self.host(self.fixture(),baseline=False)
        self.assertIn(b'@9003 ident start\n',port.commands)

    def test_recorder_rejects_target_mode_schema_and_missing_metadata(self):
        raw=self.fixture()
        for change,pattern in (
            (lambda k,p:p.replace(b'k=100 ',b'k=101 ') if p.startswith(b'# dynamic ') else p,'Unsupported dynamic k'),
            (lambda k,p:p.replace(b'mode=2 ',b'mode=1 ') if p.startswith(b'# dynamic ') else p,'metadata does not match'),
            (lambda k,p:p.replace(b'sample_schema=4',b'sample_schema=3'),'ACK/BEGIN'),
            (lambda k,p:None if p.startswith(b'# dynamic ') else p,'Capture startup incomplete'),
            (lambda k,p:p.replace(b'mode=2 ',b'mode=1 ') if p.startswith(b'# rate_filter ') else p,'metadata does not match'),
        ):
            with self.subTest(pattern=pattern): self.host(rewrite(raw,change),expected_error=pattern)

    def test_decoder_rejects_wrong_schema_payload_size(self):
        raw=rewrite(self.fixture(),lambda k,p:struct.pack('<6I',9001,170000000,1,2,4,3) if k==BEGIN else p)
        with self.assertRaisesRegex(ValueError,'header mismatch|size does not match'):
            CaptureDecoder(io.BytesIO()).feed(raw)

    def test_profile21_dynamic_schema_and_recorder(self):
        for mode in ('on','shadow'):
            raw=self.fixture(mode,profile=21)
            port,quality,_=self.host(raw,dynamic=mode,profile=21)
            self.assertEqual(port.commands[4],b'@9000 ident configure 21\n')
            self.assertIn(b'@9003 ident start\n',port.commands)
            self.assertTrue(quality['complete_without_loss'])
            with tempfile.TemporaryDirectory() as tmp:
                path=Path(tmp)/'profile21.csv';sink=io.BytesIO();decoder=CaptureDecoder(sink);decoder.feed(raw)
                self.assertEqual(decoder.last_sample['ident_profile'],21)
                path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
                self.assertLess(max(analyze(path)['error_max'].values()),1e-6)


if __name__=='__main__': unittest.main()
