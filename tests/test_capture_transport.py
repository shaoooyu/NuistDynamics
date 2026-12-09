import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from check_capture_transport import check

class TransportCheckTests(unittest.TestCase):
    def test_real_c_pipeline_record(self):
        r=check('build/refactor_queued.bin')
        self.assertTrue(r['pass'])
        self.assertEqual(r['received'],3)
        self.assertEqual(r['mcu_dropped'],0)
        self.assertEqual(r['transport_loss_pct'],0)

    def test_incomplete_record_not_pass(self):
        import tempfile
        data=Path('build/refactor_queued.bin').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'cut.bin';p.write_bytes(data[:-164])
            r=check(p)
            self.assertFalse(r['pass'])
            self.assertFalse(r['normal_end'])

if __name__=='__main__':unittest.main()
