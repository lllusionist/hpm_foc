# -*- coding: utf-8 -*-
import math
import unittest

from focscope.buffers import DataStore
from focscope.channels import NCH, index_of


class TestDataStore(unittest.TestCase):
    def test_append_count_total(self):
        s = DataStore(fs=1000.0, max_span=100.0)
        s.append(tuple(range(NCH)))
        s.append(tuple(range(NCH)))
        self.assertEqual(s.count(), 2)
        self.assertEqual(s.total, 2)
        self.assertEqual(s.base, 0)

    def test_latest_and_sample_at(self):
        s = DataStore(fs=1000.0, max_span=100.0)
        for k in range(5):
            s.append((float(k),) + (0.0,) * (NCH - 1))
        self.assertEqual(s.latest(0), 4.0)
        self.assertEqual(s.sample_at(0, 2), 2.0)
        self.assertIsNone(s.sample_at(0, 99))

    def test_trim_advances_base(self):
        s = DataStore(fs=1000.0, max_span=0.1)   # keep = 100
        for k in range(1000):
            s.append((float(k),) + (0.0,) * (NCH - 1))
        self.assertGreater(s.base, 0)
        self.assertLessEqual(s.count(), 250)

    def test_trim_uses_cache_span(self):
        s = DataStore(fs=1000.0, max_span=1.0, cache_span=0.05)   # keep = 50
        for k in range(500):
            s.append((float(k),) + (0.0,) * (NCH - 1))
        self.assertGreater(s.base, 0)
        self.assertLess(s.count(), 200)

    def test_raw_slice(self):
        s = DataStore(fs=1000.0, max_span=100.0)
        for k in range(10):
            s.append((float(k),) + (0.0,) * (NCH - 1))
        k0, vals = s.raw(0, 2, 6)
        self.assertEqual(k0, 2)
        self.assertEqual(vals, [2.0, 3.0, 4.0, 5.0])

    def test_envelope_minmax(self):
        s = DataStore(fs=1000.0, max_span=100.0)
        for k in range(1000):
            s.append((math.sin(2 * math.pi * k / 100.0),) + (0.0,) * (NCH - 1))
        cols = s.envelope(0, 0, 1000, 50)
        self.assertEqual(len(cols), 50)
        lo = min(c[1] for c in cols)
        hi = max(c[3] for c in cols)
        self.assertLess(lo, -0.95)
        self.assertGreater(hi, 0.95)

    def test_k_range_empty(self):
        s = DataStore(fs=1000.0, max_span=10.0)
        k0, k1 = s.k_range(0.0, 1.0)
        self.assertEqual(k0, k1)

    def test_if_angle_only_uses_current_loop_angle_during_forced_rotation(self):
        s = DataStore()
        control = index_of("control_phase")
        observer = index_of("nfo_phase")
        state = index_of("sl_state")
        for stage in (0, 1, 2, 3, 4, 5, 6, math.nan):
            frame = [0.0] * NCH
            frame[control], frame[observer], frame[state] = 1.25, 2.5, stage
            s.append(frame)
            self.assertEqual(frame[control], 1.25)
            self.assertEqual(s.latest(observer), 2.5)
            self.assertEqual(s.latest(control), 1.25 if stage in (2, 3) else None)

        s.append(frame[:control])
        self.assertIsNone(s.latest(control))
        self.assertEqual(s.stats(control), (1.25, 1.25, 1.25))

    def test_position_samples_keep_time_and_statistics_through_gaps(self):
        s = DataStore()
        target = index_of("pos_target")
        legacy = (0.0,) * target
        s.append(legacy)
        s.append(legacy + (0.5, 0.25, 0.25))
        s.append(legacy + (math.nan, 0.25, math.nan))
        s.append(legacy + (1.5, 0.75, 0.75))
        s.append(legacy)

        self.assertIsNone(s.sample_at(target, 0))
        self.assertEqual(s.sample_at(target, 1), 0.5)
        self.assertIsNone(s.sample_at(target, 2))
        self.assertIsNone(s.latest(target))
        self.assertEqual(s.stats(target), (0.5, 1.5, 1.0))
        self.assertEqual(s.envelope(target, 0, 2, 1), [(1, 0.5, 1, 0.5)])
        self.assertTrue(math.isnan(s.envelope(target, 2, 3, 1)[0][1]))
        s.clear()
        s.append(legacy)
        self.assertEqual(s.raw(target, 0, 1), (0, []))

    def test_nfo_phase_wraps_to_zero_two_pi_for_display_alignment(self):
        s = DataStore()
        observer = index_of("nfo_phase")
        frame = [0.0] * NCH
        frame[observer] = -math.pi * 0.5
        s.append(frame)
        self.assertAlmostEqual(s.latest(observer), 1.5 * math.pi, places=5)
        frame[observer] = 0.75
        s.append(frame)
        self.assertAlmostEqual(s.latest(observer), 0.75, places=5)


if __name__ == "__main__":
    unittest.main()
