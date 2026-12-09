import csv
import io
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder
from moving_capture import AuxiliaryDecoder,EQUILIBRIUM,LAYOUTS
from config_contract import ConfigMetadata,FIELDS_V11
from bike import assignments

META=(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 '
      b'rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
      b'equilibrium=momentum_equilibrium_v1 equilibrium_hz=10 eq_jg=0.052483054085 eq_jwg=0.000143251770164')

class EquilibriumCaptureTests(unittest.TestCase):
    def test_firmware_roundtrip_and_loss(self):
        for mode in (1,2):
            raw=(ROOT/f'build/equilibrium_capture_{mode}.bin').read_bytes()
            main=io.BytesIO();side=io.BytesIO();d=CaptureDecoder(main,moving=True,equilibrium_file=side)
            for start in range(0,len(raw),37):d.feed(raw[start:start+37])
            self.assertTrue(d.quality()['complete_without_loss'])
            self.assertEqual(d.config.header['version'],'17')
            self.assertEqual(d.config.values['equilibrium.mode'],mode)
            self.assertEqual(d.config.values['lqr.wheel_scale'],1.5 if mode==2 else 1)
            self.assertEqual(d.config.values['lqr.response_scale'],1.5 if mode==2 else 1)
            self.assertEqual(d.quality()['moving']['equilibrium_algorithm'],'momentum_equilibrium_v3')
            # Audit production encoder output against the declared scaled gain.
            from analyze_lqr import audit
            with tempfile.TemporaryDirectory() as td:
                p=Path(td)/'scaled.csv';p.write_bytes(main.getvalue())
                self.assertTrue(audit(p)['passed'])
            self.assertEqual(d.quality()['moving']['received_equilibrium'],22)
            rows=list(csv.DictReader(io.StringIO(side.getvalue().decode())))
            self.assertEqual([int(r['tick']) for r in rows],list(range(1,1101,50)))
            valid=[r for r in rows if int(r['flags'])&1]
            self.assertTrue(valid)
            self.assertTrue(any(int(r['flags'])&16 for r in valid))
            self.assertTrue(all(int(r['flags'])&(2 if mode==1 else 4) for r in valid))
            self.assertTrue(all(abs(float(r['candidate_rad']))<=math.radians(.5) for r in valid))
            # Align sidecar with actual main-frame reference on exactly the same tick.
            lines=[l for l in main.getvalue().decode().splitlines() if not l.startswith('#')]
            mainrows={int(r['tick']):r for r in csv.DictReader(lines)}
            for r in valid:self.assertAlmostEqual(float(r['applied_rad']),float(mainrows[int(r['tick'])]['slow_applied_rad']),places=9)
            damaged=bytearray(raw);pos=raw.index(b'NDX1')
            while raw[pos+5]!=EQUILIBRIUM:pos=raw.index(b'NDX1',pos+64)
            damaged[pos+20]^=1;d=CaptureDecoder(io.BytesIO(),moving=True);d.feed(damaged)
            self.assertFalse(d.quality()['complete_without_loss'])
            self.assertEqual(d.quality()['moving']['received_equilibrium'],21)
            self.assertEqual(d.quality()['moving']['unavailable_transmitted'],1)

    def test_reject_corruption_and_missing_contract(self):
        good=[1,2,0.,0.,0.,0.,0.,0.,0.,0.,1|2|8|16]
        for flags in [1|2|4,1|2|16,1|2|8|16|32,16384,2]:
            d=AuxiliaryDecoder();d.meta(META);v=good.copy();v[-1]=flags
            with self.assertRaises(ValueError):d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*v))
        d=AuxiliaryDecoder();d.metadata=True
        with self.assertRaises(ValueError):d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*good))
        d=AuxiliaryDecoder();d.meta(META);v=good.copy();v[2]=math.nan
        with self.assertRaises(ValueError):d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*v))

    def test_cli_explicit_dependencies(self):
        self.assertEqual(assignments(['eq=shadow']),{'equilibrium.mode':1})
        self.assertEqual(assignments(['equilibrium=on','momentum=shadow']),{'equilibrium.mode':2,'momentum.mode':1})
        for cmd in (['eq=on','lqr=shadow'],['eq=shadow','slow=off'],['eq=on','momentum=on']):
            with self.assertRaises(ValueError):assignments(cmd)

    def test_v2_motion_and_residual_gate_are_independent(self):
        meta=META.replace(b'momentum_equilibrium_v1',b'momentum_equilibrium_v3')
        good=[1,2,0.,0.,0.,0.,.01,.01,0.,0.,1|4|8|16|64|16384]
        d=AuxiliaryDecoder();d.meta(meta)
        d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*good))
        self.assertEqual(d.quality()['equilibrium_algorithm'],'momentum_equilibrium_v3')
        old=AuxiliaryDecoder();old.meta(META)
        with self.assertRaises(ValueError):old.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*good))
        for block in (32,256,2048):
            d=AuxiliaryDecoder();d.meta(meta);bad=good.copy();bad[-1]|=block
            with self.assertRaises(ValueError):d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*bad))

    def test_live_recorder_sidecar(self):
        import queue,json
        from record_identification import record
        raw=(ROOT/'build/equilibrium_capture_2.bin').read_bytes()
        class Port:
            def __init__(self):self.data=b'# R id=9000 result=ok\r\n'+raw;self.sent=[]
            def write(self,b):self.sent.append(b)
            def read(self,n):b=self.data[:173];self.data=self.data[173:];return b
        now=0
        def clock():
            nonlocal now
            now+=.001;return now
        p=Port();side=io.BytesIO();quality=io.StringIO()
        record(p,io.BytesIO(),io.BytesIO(),quality,profile=1,actions=queue.Queue(),baseline=True,
               moving=True,equilibrium_file=side,clock=clock,announce=lambda _:None)
        self.assertEqual(len(list(csv.DictReader(io.StringIO(side.getvalue().decode())))),22)
        self.assertTrue(json.loads(quality.getvalue())['complete_without_loss'])
        self.assertFalse(any(b'balance start' in cmd or b'ident start' in cmd for cmd in p.sent))

    def test_legacy_v11_readback(self):
        # Real pre-upgrade capture, if available, must use the 54-field digest.
        p=ROOT/'experiments/2026-11-27_lqr_trial'
        candidates=list(p.glob('*LQR172_on_p22*.config.json'))
        if not candidates:self.skipTest('Historical local capture unavailable')
        import json
        c=ConfigMetadata()
        for line in json.loads(candidates[0].read_text(encoding='utf8'))['metadata']:c.feed(line)
        self.assertTrue(c.complete());self.assertEqual(c.fields,FIELDS_V11)

if __name__=='__main__':unittest.main()
