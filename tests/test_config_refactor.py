import io
import sys
import struct
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from debug_binary import CaptureDecoder, WireDecoder, META
from config_contract import ConfigMetadata, configure_port
from analyze_dynamic_feedback import audit_arrays
from dynamic_feedback import validate_metadata

class RefactorTests(unittest.TestCase):
    def decode(self,name,step=1):
        raw=Path('build/'+name).read_bytes(); out=io.BytesIO(); d=CaptureDecoder(out)
        for i in range(0,len(raw),step): d.feed(raw[i:i+step])
        return d,out.getvalue().decode()
    def test_schema5_all_modes_fragmented(self):
        for name in ('refactor_variable_0.bin','refactor_variable_1.bin','refactor_variable_2.bin','refactor_default_2.bin'):
            d,text=self.decode(name,13)
            self.assertTrue(d.quality()['complete_without_loss']);self.assertEqual(d.begin['schema'],5)
            self.assertNotIn('profile',d.config.header)
            self.assertEqual(d.config.values['dynamic.cutoff_hz'],1.5 if 'default' in name else 2.5)
            self.assertEqual(d.config.values['dynamic.rate_low'],10.5 if 'default' in name else 12.5)
            self.assertGreater(d.config.values['pid.rate.ki'],0)
            self.assertIn('nominal_rate_ref_rad_s',d.last_sample)
            if d.config.values['dynamic.mode']:
                lines=text.splitlines();cols=next(x for x in lines if x.startswith('tick,')).split(',')
                rows='\n'.join(x for x in lines if x and x[0].isdigit())
                a=dict(zip(cols,np.loadtxt(io.StringIO(rows),delimiter=',',ndmin=2).T))
                report=audit_arrays(lines,a)
                self.assertLess(max(report['error_max'].values()),1e-6)
    def test_ordinary_frozen_config_csv_bin(self):
        d,text=self.decode('refactor_ordinary.bin',1)
        self.assertTrue(d.quality()['complete_without_loss']);self.assertEqual(d.config.values['dynamic.cutoff_hz'],2.5)
        self.assertIn('id=88 result=error code=BUSY_STOP_ACK_REQUIRED',text)
        c=ConfigMetadata()
        for line in Path('build/refactor_ordinary.csv').read_text().splitlines(): c.feed(line)
        self.assertTrue(c.complete());self.assertEqual(c.values['dynamic.cutoff_hz'],2.5)
        self.assertEqual(c.header['id'],d.config.header['id'])
    def test_queued_dma_capture_drains_before_end(self):
        d,text=self.decode('refactor_queued.bin',7)
        self.assertTrue(d.quality()['complete_without_loss'])
        self.assertEqual(d.samples,3)
        self.assertEqual(d.end['discarded_queued'],0)
        self.assertEqual(d.end['reason'],0)
    def test_schema5_baseline_recorder(self):
        import queue,json
        from record_identification import record
        raw=Path('build/refactor_variable_2.bin').read_bytes()
        # Ident configure response precedes the real C recorder stream.
        class Port:
            def __init__(self):self.sent=[];self.data=b'# R id=9000 result=ok\r\n'+raw
            def write(self,b):self.sent.append(b)
            def read(self,n):part=self.data[:137];self.data=self.data[137:];return part
        port=Port();sink=io.BytesIO();csv=io.BytesIO();quality=io.StringIO()
        now=0
        def clock():
            nonlocal now
            now+=.001
            return now
        record(port,sink,csv,quality,profile=21,actions=queue.Queue(),baseline=True,clock=clock,announce=lambda x:None)
        self.assertFalse(any(b'ident start' in x or b'balance start' in x for x in port.sent))
        self.assertTrue(json.loads(quality.getvalue())['complete_without_loss'])
    def test_missing_config_field_never_complete(self):
        d,text=self.decode('refactor_variable_2.bin',177)
        c=ConfigMetadata()
        for line in text.splitlines():
            if not line.startswith('# cfg dynamic.k='): c.feed(line)
        self.assertFalse(c.complete())
    def test_digest_and_numeric_corruption(self):
        _,text=self.decode('refactor_variable_2.bin',177)
        for replacement in ('# cfg dynamic.k=101 bits=42c80000','# cfg dynamic.k=nan bits=42c80000'):
            c=ConfigMetadata()
            with self.assertRaises(ValueError):
                for line in text.splitlines():c.feed(replacement if line.startswith('# cfg dynamic.k=') else line)
        c=ConfigMetadata()
        with self.assertRaisesRegex(ValueError,'digest'):
            for line in text.splitlines():c.feed(line.replace('id='+dummydigest(text),'id=00000000'))
    def test_variable_contract_rejects_derived_mismatch(self):
        _,text=self.decode('refactor_variable_2.bin',177)
        line=next(x for x in text.splitlines() if x.startswith('# dynamic '))
        self.assertEqual(validate_metadata(line)['cutoff_hz'],2.5)
        with self.assertRaises(ValueError):validate_metadata(line.replace('rate_add=4.5','rate_add=2.5'))
    def test_mode_readback_and_no_implicit_start(self):
        _,text=self.decode('refactor_variable_2.bin',177)
        config='\r\n'.join(x for x in text.splitlines() if x.startswith(('# config ','# cfg ')))+'\r\n'
        class Port:
            def __init__(self):self.sent=[];self.pending=b''
            def write(self,b):
                self.sent.append(b);request=b.split()[0][1:].decode()
                self.pending=(config+f'# R id={request} result=end\r\n').encode() if b'param show' in b else f'# R id={request} result=ok\r\n'.encode()
            def read(self,n):b=self.pending[:71];self.pending=self.pending[71:];return b
        p=Port();configure_port(p);self.assertEqual([x.split(b' ',1)[1].strip() for x in p.sent], [b'param show'])
        self.assertFalse(any(b'balance start' in x for x in p.sent))
        p=Port();configure_port(p,dynamic='on',rate_filter='on')
        self.assertEqual([x.split(b' ',1)[1].strip() for x in p.sent],
            [b'param begin',b'param set dynamic.mode on',
             b'param set filter.rate.mode on',b'param apply',b'param show'])
        with self.assertRaisesRegex(ValueError,'readback mismatch'):configure_port(Port(),dynamic='off')
    def test_historical_template_label_is_optional(self):
        _,text=self.decode('refactor_variable_2.bin',177)
        for label in ('DYN_D0','DYN_A','DYN_C','DYN_B','CUSTOM'):
            config=ConfigMetadata()
            for line in text.splitlines():
                config.feed(line+' profile='+label if line.startswith('# config ') else line)
            self.assertTrue(config.complete())
            self.assertEqual(config.values['dynamic.rate_low'],12.5)

    def test_new_frames_crc_loss_and_metadata_fragment(self):
        raw=bytearray(Path('build/refactor_variable_2.bin').read_bytes());start=raw.index(b'NDB3')
        raw[start+164*100+30]^=1
        d=CaptureDecoder(io.BytesIO());d.feed(raw)
        self.assertGreater(d.quality()['crc_errors'],0);self.assertFalse(d.quality()['complete_without_loss'])

def dummydigest(text):
    line=next(x for x in text.splitlines() if x.startswith('# config '))
    return dict(t.split('=',1) for t in line.split() if '=' in t)['id']
