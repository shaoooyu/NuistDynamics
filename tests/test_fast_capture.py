import csv
import io
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from debug_binary import CaptureDecoder,decode_file
from moving_capture import AuxiliaryDecoder,FAST,EQUILIBRIUM,LAYOUTS
from bike import assignments
from analyze_lqr import audit

class FastCaptureTests(unittest.TestCase):
    def test_production_roundtrip_and_actual_increment(self):
        for fixture in (1,2,3,4):
            profile=2 if fixture==4 else fixture
            mode=1 if profile==1 else 2
            raw=(ROOT/f'build/fast_capture_{fixture}.bin').read_bytes()
            main=io.BytesIO();side=io.BytesIO()
            d=CaptureDecoder(main,moving=True,fast_file=side)
            for i in range(0,len(raw),43):d.feed(raw[i:i+43])
            self.assertTrue(d.quality()['complete_without_loss'])
            self.assertEqual(d.quality()['moving']['received_fast'],22)
            self.assertEqual(d.config.values['fast.mode'],mode)
            self.assertEqual(d.config.values['equilibrium.moving_mode'],2)
            self.assertEqual(d.config.values['fast.profile'],profile)
            self.assertEqual(d.quality()['moving']['fast_algorithm'],'momentum_fast_v3')
            rows={int(r['tick']):r for r in csv.DictReader(l for l in main.getvalue().decode().splitlines() if not l.startswith('#'))}
            sides=list(csv.DictReader(io.StringIO(side.getvalue().decode())))
            self.assertEqual(len(sides),22)
            scale=d.config.values['lqr.response_scale']
            memory=1-scale*(1-.9624025050933873)
            feedback_profile=d.config.values['lqr.feedback_profile']
            if fixture==4:self.assertEqual(feedback_profile,3)
            angle=5.295765615409147 if feedback_profile else 4.814332377644679
            rate=1.3208554824955686 if feedback_profile else 1.1485699847787554
            wheel_scale=d.config.values['lqr.wheel_scale']
            wheel=.00014253052374603898
            if feedback_profile==2:
                memory=1-scale*(1-.9628702410149612)
                angle=5.224317089550924;rate=1.5048087124904521;wheel=.00030365417299043436
            if feedback_profile==3:
                memory=1-scale*(1-.9654175046545351)
                angle=4.8363523031844124;rate=1.4795050718450469;wheel=.0003342611605364439
            checked=0
            for f in sides:
                flags=int(f['flags'])
                if not flags:continue
                self.assertTrue(flags & (2 if mode==1 else 4))
                r=rows[int(f['tick'])]
                base=memory*float(r['lqr_previous_nm'])+scale*(angle*(float(r['observer_estimate_rad'])-float(r['lqr_reference_rad']))+rate*float(r['rate_filtered_rad_s'])+wheel*wheel_scale*float(r['lqr_wheel_rad_s']))
                inferred=(float(r['lqr_raw_nm'])-base)/(1-memory)
                self.assertAlmostEqual(inferred,float(f['applied_nm']),delta=3e-6)
                gain=.85 if mode==2 else .65
                target=float(f['blend'])*max(-.6,min(.6,gain*float(f['uncompensated_nm'])))
                self.assertAlmostEqual(target,float(f['candidate_nm']),delta=2e-6)
                if mode==1:self.assertEqual(float(f['applied_nm']),0)
                checked+=1
            self.assertGreater(checked,15)
            with tempfile.TemporaryDirectory() as td:
                p=Path(td)/'record.csv';p.write_bytes(main.getvalue())
                a=audit(p);self.assertTrue(a['passed'])
                self.assertEqual(a['raw_formula_verified'],mode==1)
                source=Path(td)/'record.bin';source.write_bytes(raw)
                decoded=Path(td)/'decoded.csv'
                q=decode_file(source,decoded,Path(td)/'quality.json',moving=True)
                self.assertTrue(q['complete_without_loss'])
                self.assertEqual(decoded.with_suffix('.fast.csv').read_bytes(),side.getvalue())
            damaged=bytearray(raw);pos=raw.index(b'NDX1')
            while raw[pos+5]!=FAST:pos=raw.index(b'NDX1',pos+64)
            damaged[pos+20]^=1
            bad=CaptureDecoder(io.BytesIO(),moving=True);bad.feed(damaged)
            self.assertFalse(bad.quality()['complete_without_loss'])
            self.assertEqual(bad.quality()['moving']['received_fast'],21)

    def test_cli_and_telemetry_validation(self):
        self.assertEqual(assignments(['fast.profile=2']),{'fast.profile':2})
        self.assertEqual(assignments(['fast.profile=3']),{'fast.profile':3})
        for value in ('4','-1','.5','nan'):
            with self.assertRaises(ValueError):assignments(['fast.profile='+value])
        self.assertEqual(assignments(['fast=shadow','equilibrium.moving_mode=on']),{'fast.mode':1,'equilibrium.moving_mode':2})
        meta=(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
              b'fast=momentum_fast_v1 fast_hz=10 fast_fc=1.6 fast_gain=0.65 fast_limit_nm=0.6 '
              b'equilibrium=momentum_equilibrium_v3 equilibrium_hz=10 eq_jg=0.052483054085 eq_jwg=0.000143251770164')
        good=[1,2,0.,0.,.1,0.,.2,0.,0.,1.,1|2]
        for index,value in ((5,.1),(4,.7),(9,1.5),(10,1|2|4),(2,math.nan)):
            d=AuxiliaryDecoder();d.meta(meta);v=good.copy();v[index]=value
            with self.assertRaises(ValueError):d.feed(FAST,LAYOUTS[FAST].pack(*v))
        # Source-selected updates are valid only with explicit new ownership bit.
        eq=[1,2,0.,0.,0.,0.,0.,0.,0.,0.,1|4|8|16|2048|131072]
        d=AuxiliaryDecoder();d.meta(meta);d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*eq))
        eq[-1]&=~131072;d=AuxiliaryDecoder();d.meta(meta)
        with self.assertRaises(ValueError):d.feed(EQUILIBRIUM,LAYOUTS[EQUILIBRIUM].pack(*eq))

    def test_profile_metadata_requires_config_field(self):
        d=CaptureDecoder(io.BytesIO(),moving=True)
        prefix=b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
        d.auxiliary.meta(prefix+b'fast=momentum_fast_v2 fast_hz=10 fast_profile=config fast_limit_nm=0.6')
        self.assertIn(b'# cfg fast.profile=<0/1/2> ',d.missing_metadata())
        d.config.values['fast.profile']=2
        self.assertNotIn(b'# cfg fast.profile=<0/1/2> ',d.missing_metadata())

    def test_lead_contract_requires_explicit_parameters(self):
        prefix=(b'# moving_v1 main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 '
                b'rear_axis=foc_shaft steering=host_command actual_steering=unavailable '
                b'fast=momentum_fast_v3 fast_hz=10 fast_profile=config fast_limit_nm=0.6 ')
        for suffix in (b'', b'fast_lead_profile=3 fast_lead_gain=1 fast_lead_hz=4'):
            with self.assertRaises(ValueError):AuxiliaryDecoder().meta(prefix+suffix)
        d=CaptureDecoder(io.BytesIO(),moving=True)
        d.auxiliary.meta(prefix+b'fast_lead_profile=3 fast_lead_gain=0.5 fast_lead_hz=4')
        self.assertIn(b'# cfg fast.profile=<0/1/2/3> ',d.missing_metadata())
        d.config.values['fast.profile']=3
        self.assertNotIn(b'# cfg fast.profile=<0/1/2/3> ',d.missing_metadata())

if __name__=='__main__':unittest.main()
