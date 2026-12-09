"""C waveform/metadata -> packed capture -> decoder -> actual-time estimator."""
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import debug_binary as binary
import analyze_phase_blocks as analysis
import record_identification as recorder
from identification_blocks import block_schedule
from test_identification import frame
from test_record_identification import DynamicPort, DelayedActionQueue


def c_headers(profile):
    path=ROOT/'build'/f'phase_metadata_{profile}.bin'
    if not path.exists(): raise RuntimeError('Run C console test first')
    sink=io.BytesIO(); decoder=binary.CaptureDecoder(sink);decoder.feed(path.read_bytes())
    if not decoder.quality()['complete_without_loss'] or decoder.last_sample['ident_profile']!=profile:
        raise AssertionError('Current-schema C capture did not decode completely')
    # Retain real firmware waveform metadata; synthetic samples below use the
    # historical schema 3 layout explicitly, not the current schema 5 header.
    return [line for line in sink.getvalue().decode().splitlines() if line.startswith((
        '# identify', '# config ', '# cfg ', '# motor_config ', '# tuning ', '# rate_filter '))]+[','.join(binary.IDENT3_COLUMNS)]


def fixture(lines, full=True, corrupt=False, aborted=False, high_gain=1.):
    profile=int(next(x for x in lines if x.startswith('# identify ')).split('profile=')[1].split()[0])
    # Explicit test schedule, independent of the host schedule parser.
    starts=[20,102,184,266] if profile==21 else [20,102]
    peaks=[.006,.018,.018,.006] if profile==21 else [.018,.018] if profile==22 else [.006,.006]
    frequency=.7 if profile==22 else .55
    signs=[1,1,-1,-1] if profile==21 else [1,-1]
    finish=348 if profile==21 else 184
    packets=[];seq=0
    def add(kind,payload,drop=False):
        nonlocal seq
        if not drop:packets.append(frame(kind,seq,payload))
        seq+=1
    add(binary.BEGIN,struct.pack('<6I',9001,170000000,1,2,4,3))
    for line in lines:
        data=(line+'\r\n').encode()
        for i in range(0,len(data),84):
            add(binary.META|(binary.FIRST if i==0 else 0)|(binary.LAST if i+84>=len(data) else 0),data[i:i+84])
    if full:
        # Real C generator, not a Python duplicate; independent known output
        # phase and nuisance trend verify normalization across the 82 s offset.
        us=np.fromfile(ROOT/'build'/('amplitude_blocks_21.f32' if profile==21 else f'phase_blocks_{profile}.f32'),dtype='<f4')
        if len(us)!=finish*500+1:raise RuntimeError('Run C waveform test first')
    else:us=np.zeros(3)
    first=None
    for k,u in enumerate(us):
        t=k*.002
        phase=(2 if t<10 else 3 if any(s<=t<s+62 for s in starts) else 4 if t<finish else 5) if full else 1
        if aborted and k==len(us)-1:phase=6
        status=2|(phase<<3)|(profile<<11)|(159<<16)
        raw=.00002*t+.0007*np.sin(2*np.pi*.65*t)
        for start,peak,sign in zip(starts,peaks,signs):
            if start<=t<start+62:
                local=t-start
                x=min(max(local/2,0),1,max((62-local)/2,0))
                gain=.4*(high_gain if peak==.018 else 1.)
                raw+=gain*peak/1.00001*np.sin(2*np.pi*frequency*local+.3)*x*x*(3-2*x)*sign
        requested=u+(.0001 if corrupt and k==25000 else 0)
        values=[k+1,100+2*k,k+1,raw,0,9003 if full else 0,k if full else 0,status,
                .001+.05*u,raw,-200+1000*u,.1*u,requested,u,1.1*u,0,0,
                int(15000*u),int(15000*u),231,50000,k%65536,k%65536,500,22000]
        add(binary.SAMPLE,binary.IDENT3_STRUCT.pack(*values),full and k in {100,20002,30003,61004,71005})
        if k==0:first=b''.join(packets);packets=[]
    add(binary.END,struct.pack('<12I',9001,0,len(us),0,len(us),340000,340000,10000,0,0,0,0))
    return first,b''.join(packets)


class PhaseBlockTests(unittest.TestCase):
    def test_c_metadata_decode_and_schedule(self):
        for p in (17,18,19,20,22):
            lines=c_headers(p)
            s=block_schedule(next(x for x in lines if x.startswith('# identify ')),
                             next(x for x in lines if x.startswith('# identify_wave ')),p)
            self.assertEqual(s['period_starts_s'],[40,60,122,142])
            self.assertEqual(s['order'],'BA' if p in (19,20) else 'AB')
            self.assertEqual(s['frequency_hz'],.55 if p in (17,19) else .7)
            self.assertEqual(s['peak_nm_by_period'],[.018 if p==22 else .006]*4)

    def test_profile22_metadata_checks(self):
        lines=c_headers(22)
        ident=next(x for x in lines if x.startswith('# identify '))
        wave=next(x for x in lines if x.startswith('# identify_wave '))
        for altered in (wave.replace('tone_peak_nm=0.018','tone_peak_nm=0.006'),
                        wave.replace('order=AB','order=BA'),wave.replace('bins=14','bins=11')):
            with self.assertRaises(ValueError):block_schedule(ident,altered,22)
        with self.assertRaises(ValueError):block_schedule(ident.replace('version=6','version=5'),wave,22)

    def test_profile22_known_response_with_drift_and_loss(self):
        raw=b''.join(fixture(c_headers(22)))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'synthetic_070.csv'
            sink=io.BytesIO();binary.CaptureDecoder(sink).feed(raw)
            path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
            result=analysis.analyze(path,ROOT/'build'/'phase_blocks_validation')
            q=result['fourier']['rate_rad_s']
            self.assertAlmostEqual(q['gain_abs'],.4*180/np.pi,places=3)
            self.assertAlmostEqual(q['phase_deg'],.3*180/np.pi,places=3)
            self.assertLess(q['phase_group_difference_relative'],1e-4)
            self.assertGreater(q['repeat_consistency'],.99999)
            self.assertEqual(result['quality']['unavailable_transmitted'],5)
            self.assertEqual([x['samples'] for x in result['periods']],[9999]*4)
            for p in result['periods']:
                self.assertAlmostEqual(p['motion']['off_target_low_q_rms_deg_s'],.0007*180/np.pi/np.sqrt(2),places=5)

    def test_amplitude_schedule_and_version_checks(self):
        lines=c_headers(21)
        ident=next(x for x in lines if x.startswith('# identify '))
        wave=next(x for x in lines if x.startswith('# identify_wave '))
        schedule=block_schedule(ident,wave,21)
        self.assertEqual(schedule['period_starts_s'],[40,60,122,142,204,224,286,306])
        self.assertEqual(schedule['peak_nm_by_period'],[.006,.006,.018,.018,.018,.018,.006,.006])
        self.assertEqual(schedule['phase_by_period'],list('AAAABBBB'))
        self.assertEqual(schedule['end_s'],348)
        for altered in (wave.replace('0.006,0.018,0.018,0.006','0.006,0.012,0.012,0.006'),
                        wave.replace('order=AABB','order=ABAB'),wave.replace('total_ticks=174000','total_ticks=92000')):
            with self.assertRaises(ValueError):block_schedule(ident,altered,21)
        with self.assertRaises(ValueError):block_schedule(ident.replace('version=6','version=5'),wave,21)
        old=c_headers(17)
        block_schedule(next(x for x in old if x.startswith('# identify ')).replace('version=6','version=5'),
                       next(x for x in old if x.startswith('# identify_wave ')),17)

    def test_amplitude_responses_separated_with_drift_and_loss(self):
        # Deliberate gain dependence: averaging both amplitudes must not hide it.
        raw=b''.join(fixture(c_headers(21),high_gain=1.25))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'synthetic_amplitude.csv'
            sink=io.BytesIO();decoder=binary.CaptureDecoder(sink);decoder.feed(raw)
            path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
            result=analysis.analyze(path,ROOT/'build'/'phase_blocks_validation')
            q=result['fourier']['rate_rad_s']
            for amp,gain in (('0.006',.4),('0.018',.5)):
                p=q['by_amplitude'][amp]
                self.assertAlmostEqual(p['gain_abs'],gain*180/np.pi,places=3)
                self.assertAlmostEqual(p['phase_deg'],.3*180/np.pi,places=3)
                self.assertLess(p['phase_group_difference_relative'],1e-4)
                self.assertGreater(p['repeat_consistency'],.99999)
                self.assertEqual(len(p['period_h_real']),4)
            self.assertAlmostEqual(q['high_over_low']['gain_ratio'],1.25,places=4)
            self.assertAlmostEqual(q['high_over_low']['complex_difference_relative'],.25,places=4)
            self.assertEqual(result['quality']['unavailable_transmitted'],5)
            self.assertEqual(len(result['blocks']),9)
            self.assertEqual(len(result['periods']),8)
            for p in result['periods']:
                self.assertAlmostEqual(p['motion']['off_target_low_q_rms_deg_s'],.0007*180/np.pi/np.sqrt(2),places=5)
            self.assertGreater(result['motion_by_amplitude']['0.018']['low_q_rms_deg_s'],
                               result['motion_by_amplitude']['0.006']['low_q_rms_deg_s'])

    def test_known_response_with_drift_phase_reversal_and_lost_samples(self):
        raw=b''.join(fixture(c_headers(17)))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'synthetic.csv'
            sink=io.BytesIO();decoder=binary.CaptureDecoder(sink);decoder.feed(raw)
            path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
            result=analysis.analyze(path,ROOT/'build'/'phase_blocks_validation')
            q=result['fourier']['rate_rad_s']
            self.assertAlmostEqual(q['gain_abs'],.4*180/np.pi,places=3)
            self.assertAlmostEqual(q['phase_deg'],.3*180/np.pi,places=3)
            self.assertLess(q['phase_group_difference_relative'],1e-4)
            self.assertGreater(q['repeat_consistency'],.99999)
            self.assertEqual(result['quality']['unavailable_transmitted'],5)
            self.assertEqual([x['samples'] for x in result['periods']],[9999]*4)
            # CSV headers are scientific inputs too; tampering must fail audit.
            path.write_text(path.read_text().replace('order=AB','order=BA'))
            with self.assertRaisesRegex(ValueError,'differ from BIN'):analysis.analyze(path)

    def test_corrupt_wave_and_abort_are_not_fit(self):
        for kw in ({'corrupt':True},{'aborted':True}):
            with self.subTest(**kw),tempfile.TemporaryDirectory() as tmp:
                raw=b''.join(fixture(c_headers(17),**kw))
                sink=io.BytesIO();decoder=binary.CaptureDecoder(sink);decoder.feed(raw)
                path=Path(tmp)/'bad.csv';path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
                with self.assertRaises(ValueError):analysis.analyze(path)

    def test_amplitude_corrupt_wave_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw=b''.join(fixture(c_headers(21),corrupt=True))
            sink=io.BytesIO();binary.CaptureDecoder(sink).feed(raw)
            path=Path(tmp)/'bad_amplitude.csv';path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
            with self.assertRaisesRegex(ValueError,'Waveform'):analysis.analyze(path)

    def test_recorder_rejects_wrong_schedule_before_start(self):
        for profile,corrupt in ((17,False),(17,True),(21,False),(21,True),(22,False),(22,True)):
            lines=c_headers(profile)
            if corrupt:lines=[x.replace('starts_ticks=10000,51000','starts_ticks=10000,50000') for x in lines]
            first,rest=fixture(lines,full=False)
            actions=DelayedActionQueue('s');port=DynamicPort(
                b'# R id=9000 result=ok\r\n# R id=9001 result=ok sample_schema=3\r\n'+first,rest,actions)
            now=0
            def clock():
                nonlocal now
                now+=.01;return now
            quality=io.StringIO()
            def run():recorder.record(port,io.BytesIO(),io.BytesIO(),quality,profile=profile,
                                     actions=actions,seconds=30,clock=clock,announce=lambda s:None)
            if corrupt:
                with self.assertRaisesRegex(ValueError,'waveform metadata'):run()
                self.assertNotIn(b'@9003 ident start\n',port.commands)
                self.assertIn(b'@9004 ident abort\n',port.commands)
            else:
                run();self.assertIn(b'@9003 ident start\n',port.commands)
                self.assertTrue(json.loads(quality.getvalue())['normal_end'])


if __name__=='__main__':unittest.main()
