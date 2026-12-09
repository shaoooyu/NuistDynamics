import sys
from pathlib import Path
import unittest
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from replay_observer import clipping_gate, event_summary


class ReplayGateTests(unittest.TestCase):
    def test_lqr_schema_without_dynamic(self):
        d = np.zeros(4, dtype=[('lqr_flags', 'u4'), ('base_nm', 'f8'), ('applied_nm', 'f8')])
        d['lqr_flags'] = [0, 8, 16, 0]
        d['base_nm'][3] = 1.5
        d['applied_nm'][3] = .2
        cfg = SimpleNamespace(values={'lqr.mode':2, 'dynamic.mode':2, 'limit.torque_nm':1.6})
        self.assertEqual(clipping_gate(d, cfg).tolist(), [False, True, False, True])

    def test_dynamic_shadow_not_used(self):
        d = np.zeros(2, dtype=[('lqr_flags','u4'), ('dynamic_flags','u4'), ('base_nm','f8'), ('applied_nm','f8')])
        d['dynamic_flags'] = [16, 0]
        d['lqr_flags'] = [0, 8]
        cfg = SimpleNamespace(values={'lqr.mode':2, 'dynamic.mode':2, 'limit.torque_nm':1.6})
        self.assertEqual(clipping_gate(d, cfg).tolist(), [False, True])
        cfg.values['lqr.mode'] = 1
        self.assertEqual(clipping_gate(d, cfg).tolist(), [True, False])

    def test_no_jumps_is_missing_evidence(self):
        self.assertTrue(all(x is None for x in event_summary([]).values()))

    def test_missing_active_evidence_rejected(self):
        d = np.zeros(1, dtype=[('base_nm','f8'), ('applied_nm','f8')])
        with self.assertRaisesRegex(ValueError, 'clipping evidence'):
            clipping_gate(d, SimpleNamespace(values={'limit.torque_nm':1.6}))


if __name__ == '__main__': unittest.main()
