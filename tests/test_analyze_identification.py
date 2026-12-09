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
import analyze_identification as analysis
import debug_binary as binary
from test_identification import frame


def metadata(profile=11):
    rows = [
        '# identify_stream_v1 can_protocol=4 clock_hz=170000000 imu_only=0 divider=1 control_period_ms=2',
        '# motor_config reaction_sign=1 iq_ma_per_nm=31250',
        '# tuning speed_kp=0.00005 speed_ki=0 speed_kd=0 roll_kp=11.56 roll_ki=0 roll_kd=0 rate_kp=9 rate_ki=0 rate_kd=0',
        f'# identify version=3 profile={profile} peak_bound_nm=0.018 baseline_ticks=5000',
        '# identify_wave version=2 period_ticks=10000 bins=11,14,60 phase_rad='+
        ('0,2.0943951024,4.1887902048' if profile==11 else '1.5707963268,0,3.1415926536')+
        ' scale=1/3 tone_peak_nm=0.006 cycles=6 ramp_ticks=1000 rest_ticks=10000 envelope=smoothstep',
        ','.join(binary.IDENT_COLUMNS)]
    if profile>=13:
        target=32 if profile in (13,15) else 44
        amp='.009' if profile>=15 else '.006'
        rows[3]=f'# identify version=4 profile={profile} peak_bound_nm={.015 if profile>=15 else .012} baseline_ticks=5000'
        rows[4]=f'# identify_wave version=3 period_ticks=10000 bins=11,{target} phase_rad=0,0 scale=weighted tone_peaks_nm=.006,{amp} cycles=6 ramp_ticks=1000 rest_ticks=10000 envelope=smoothstep'
        rows[5]=','.join(binary.IDENT3_COLUMNS)
        rows.append('# rate_filter version=1 mode=0 cutoff_hz=8 sample_ms=2 method=bilinear b=0.04789820313 a=0.90420359374 protection=raw')
    return rows


class IdentificationAnalysisTests(unittest.TestCase):
    def test_metadata_controls_frequency_and_five_periods(self):
        for profile in (11,12):
            s=analysis.multisine_schedule(metadata(profile),profile)
            self.assertEqual(s['frequencies_hz'],[.55,.7,3])
            self.assertEqual(s['period_starts_s'],[30,50,70,90,110])
            self.assertEqual(s['end_s'],152)
        corrupt=[x.replace('cycles=6','cycles=4') for x in metadata()]
        with self.assertRaises(ValueError):analysis.multisine_schedule(corrupt,11)
        corrupt=[x.replace('bins=11,14,60','bins=11,24,60') for x in metadata()]
        with self.assertRaises(ValueError):analysis.multisine_schedule(corrupt,11)

    def test_actual_c_encoder_new_profiles(self):
        for profile in (11,12,13,14,15,16):
            path=ROOT/'build'/f'identification_profile_{profile}.bin'
            if not path.exists():self.skipTest('Run C console test to produce identification fixtures')
            sink=io.BytesIO();decoder=binary.CaptureDecoder(sink)
            decoder.feed(path.read_bytes())
            self.assertTrue(decoder.quality()['complete_without_loss'])
            self.assertEqual(decoder.last_sample['ident_profile'],profile)
            self.assertEqual(decoder.begin['schema'],3)
            self.assertIn('rate_filtered_rad_s',decoder.last_sample)
            self.assertIn('filter_valid',decoder.last_sample)
            schedule=analysis.multisine_schedule(sink.getvalue().decode().splitlines(),profile)
            self.assertEqual(schedule['analyzed_periods'],5)

    def test_complete_three_tone_capture_with_missing_frames(self):
        for profile in (11,13,16):
            with self.subTest(profile=profile):self.check_capture(profile)

    def check_capture(self,profile):
        # Independent synthetic signal, known proportional response. Exercise
        # metadata, packed status, CRC replay, missing times and all five periods.
        sequence=0;packets=[]
        def add(kind,payload,drop=False):
            nonlocal sequence
            if not drop:packets.append(frame(kind,sequence,payload))
            sequence+=1
        dual=profile>=13
        add(binary.BEGIN,struct.pack('<6I',9001,170000000,1,2,4,3 if dual else 2))
        for line in metadata(profile):
            value=(line+'\r\n').encode()
            for offset in range(0,len(value),84):
                part=value[offset:offset+84]
                kind=binary.META|(binary.FIRST if offset==0 else 0)|(binary.LAST if offset+84>=len(value) else 0)
                add(kind,part)
        ticks=np.arange(76001)
        t=(ticks-5000)*.002
        frequencies=[.55,1.6 if profile in (13,15) else 2.2] if dual else [.55,.7,3]
        amplitudes=[.006,.009 if profile>=15 else .006] if dual else [.006]*3
        phases=[0,0] if dual else [0,2*np.pi/3,4*np.pi/3]
        injection=(np.sin(2*np.pi*t[:,None]*np.array(frequencies)+phases)*amplitudes).sum(axis=1)
        envelope=np.minimum(np.clip((ticks-5000)/1000,0,1),np.clip((66000-ticks)/1000,0,1))
        injection*=envelope*envelope*(3-2*envelope)
        losses={100,15020,25030,35050,45070,55090}
        for k,u in enumerate(injection):
            phase=2 if k<5000 else 3 if k<66000 else 4 if k<76000 else 5
            status=2|(phase<<3)|(profile<<11)|(223<<(16 if dual else 15))
            fields=[k+1,100+2*k,k+1,.4*u if dual else 100,0,9003,k,status,
                    .001+.05*u,.4*u,-300+1000*u,.1*u,u,u,1.1*u,0,0,
                    int(15000*u),int(15000*u),231,50000,k%65536,k%65536,500,22000]
            add(binary.SAMPLE,(binary.IDENT3_STRUCT if dual else binary.IDENT_STRUCT).pack(*fields),k in losses)
        add(binary.END,struct.pack('<12I',9001,0,76001,0,76001,340000,340000,10000,0,0,0,0))
        raw=b''.join(packets)
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);path=out/'synthetic_011.csv'
            sink=io.BytesIO();decoder=binary.CaptureDecoder(sink);decoder.feed(raw)
            path.write_bytes(sink.getvalue());path.with_suffix('.bin').write_bytes(raw)
            previous=analysis.OUT;analysis.OUT=out
            try:r=analysis.analyze(path)
            finally:analysis.OUT=previous
            self.assertEqual(r['quality']['unavailable_transmitted'],len(losses))
            self.assertEqual(r['schedule']['analyzed_periods'],5)
            self.assertEqual(len(r['fourier']['rate_rad_s']),len(frequencies))
            for point,amp in zip(r['fourier']['rate_rad_s'],amplitudes):
                self.assertEqual(len(point['period_output_peak']),5)
                self.assertAlmostEqual(point['input_peak_nm'],amp,places=7)
                self.assertAlmostEqual(point['gain_abs'],.4*180/np.pi,places=5)
                self.assertGreater(point['repeat_consistency'],.999999)
                self.assertAlmostEqual(point['coherent_output_peak'],point['rms_period_output_peak'],places=7)

if __name__=='__main__':unittest.main()
