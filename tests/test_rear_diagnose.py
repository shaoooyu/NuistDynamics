import io
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from rear_diagnose import collect
from record_identification import RearDiagnosticTrigger
from moving_capture import MOTION, EVENT, BIAS, LAYOUTS


class RearDiagnosticsTests(unittest.TestCase):
    def test_read_only_tool_waits_for_all_diag_lines_and_preserves_fault(self):
        class Port:
            def __init__(self): self.commands=[]; self.chunks=[]
            def write(self, wire):
                self.commands.append(wire)
                request=wire.decode().split()[0][1:]
                parts=['fault=1'] if b'status' in wire else [
                    'stop_valid=1 stop=OTHER peer_status=0x0208',
                    'foc_fault=2', 'first_rpm_cmd_x10=200']
                self.chunks=[f'# R id={request} result=ok rear=1 {s}\r\n'.encode() for s in parts]
            def read(self, _): return self.chunks.pop(0) if self.chunks else b''
        p=Port(); output=io.StringIO()
        lines=collect(p,output,announce=lambda _:None)
        self.assertEqual(p.commands,[b'@17001 rear status\n',b'@17002 rear diag\n'])
        self.assertEqual(len(lines),3)
        saved=[json.loads(x) for x in output.getvalue().splitlines()]
        self.assertEqual(sum(x['event']=='line' for x in saved),4)

    def test_timeout_preserves_partial_evidence_without_retry(self):
        class Port:
            def __init__(self): self.commands=[]
            def write(self, wire): self.commands.append(wire)
            def read(self, _): return b''
        now=0
        def clock():
            nonlocal now
            now+=1
            return now
        p=Port(); output=io.StringIO()
        with self.assertRaises(TimeoutError): collect(p,output,clock=clock)
        self.assertEqual(len(p.commands),1)
        self.assertIn('rear status',output.getvalue())

    def test_output_off_trigger_is_single_shot_not_startup_or_target_change(self):
        trigger=RearDiagnosticTrigger()
        def event(tick,flags):
            return trigger.observe(EVENT,LAYOUTS[EVENT].pack(tick,100+tick,1,0,flags,0),3)
        self.assertIsNone(event(1,71))
        self.assertIsNone(event(2,79))
        self.assertIsNone(event(3,79))
        result=event(4,71)
        self.assertEqual(result,dict(reason='rear_output_disabled',tick=4,ms=104))
        self.assertIsNone(event(5,79));self.assertIsNone(event(6,71))

    def test_fault_before_enable_and_motion_fallback(self):
        trigger=RearDiagnosticTrigger()
        payload=LAYOUTS[BIAS].pack(1,100,0,0,0,0,0,0,0,1048576,0)
        self.assertIsNone(trigger.observe(BIAS,payload,2))
        self.assertEqual(trigger.observe(BIAS,payload,3)['reason'],'rear_fault_flag')
        trigger=RearDiagnosticTrigger()
        for tick,flags in ((1,79),(26,71)):
            result=trigger.observe(MOTION,LAYOUTS[MOTION].pack(tick,100+tick,20,0,0,flags,0,0,0),3)
        self.assertEqual(result['reason'],'rear_output_disabled')


if __name__=='__main__': unittest.main()
