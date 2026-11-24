import unittest

from focscope.test_workflow import evaluate_nfo_preflight


class TestNfoWorkflowPreflight(unittest.TestCase):
    def setUp(self):
        self.config = {
            "CAL": 1.0,
            "PP": 14.0,
            "R": 0.039,
            "L": 2.64e-6,
            "LAM": 0.000686,
            "VLIM": 40.0,
        }
        self.status = {"errors": 0, "armed": 0, "on": 0}

    def test_valid_calibrated_idle_drive_passes(self):
        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertEqual(errors, [])
        self.assertAlmostEqual(minimum_speed, 12.0 / 14.0)

    def test_uncalibrated_or_armed_drive_is_rejected(self):
        self.config["CAL"] = 0.0
        self.status["armed"] = 1

        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertIsNone(minimum_speed)
        self.assertIn("电机未完成有效校准", errors)
        self.assertIn("设备仍处于使能状态，请先失能", errors)

    def test_low_speed_limit_below_nfo_threshold_is_rejected(self):
        self.config["VLIM"] = 0.5

        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertIsNone(minimum_speed)
        self.assertIn("速度上限低于 NFO 10 Hz 电气有效门限", errors)


if __name__ == "__main__":
    unittest.main()
