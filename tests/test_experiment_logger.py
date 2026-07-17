import csv
import tempfile
import unittest
from pathlib import Path

from control.experiment_logger import ControlLogRecord, ExperimentLogger


class ExperimentLoggerTests(unittest.TestCase):
    def test_writes_asynchronously_and_keeps_bounded_history(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "control.csv"
            logger = ExperimentLogger((100,), output, history_size=2)
            logger.start()
            for index in range(3):
                logger.submit(
                    ControlLogRecord(
                        reference_time_ns=index,
                        submission_time_ns=index + 1,
                        motor_id=100,
                        target_position_rad=float(index),
                        target_velocity_rad_s=1.0,
                        feedback_angle_rad=None,
                        feedback_speed_rad_s=None,
                        feedback_age_s=None,
                    )
                )
            logger.close()

            with output.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))

        self.assertEqual(len(rows), 3)
        self.assertEqual(len(logger.history[100]), 2)
        self.assertEqual(logger.history[100][0].target_position_rad, 1.0)


if __name__ == "__main__":
    unittest.main()
