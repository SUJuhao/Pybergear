import tempfile
import threading
import unittest
from pathlib import Path

import pandas as pd

from control.scheduler import CraneControlScheduler


class ManualClock:
    def __init__(self, now_ns=0):
        self.now_ns = now_ns

    def clock(self):
        return self.now_ns

    def sleep(self, seconds):
        self.now_ns += max(int(seconds * 1e9), 100_000)


class FakeBus:
    def get_state(self, motor_id):
        return None

    def get_state_age_seconds(self, motor_id):
        return None


class FakeController:
    def __init__(self, clock, work_ns=0):
        self.bus = FakeBus()
        self.clock = clock
        self.work_ns = work_ns
        self.batches = []

    def queue_control_batch(self, commands, reference_time_ns=None):
        self.batches.append((reference_time_ns, commands))
        self.clock.now_ns += self.work_ns
        return True


def write_trajectory(path: Path, duration=0.03):
    pd.DataFrame(
        {
            "time": [0.0, duration / 2, duration],
            "motor_pos_1": [0.0, 1.0, 2.0],
            "motor_pos_2": [0.0, 3.0, 4.0],
            "motor_pos_3": [0.0, 5.0, 6.0],
            "motor_vel_1": [1.0, 1.0, 1.0],
            "motor_vel_2": [2.0, 2.0, 2.0],
            "motor_vel_3": [3.0, 3.0, 3.0],
        }
    ).to_csv(path, index=False)


MOTOR_CONFIGS = {
    100: {"mode": "motion", "kp": 1.8, "kd": 0.5},
    101: {"mode": "speed"},
    102: {"mode": "speed"},
}


class CraneControlSchedulerTests(unittest.TestCase):
    def test_first_command_snapshot_is_derived_without_transmission(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.csv"
            write_trajectory(path)
            clock = ManualClock()
            controller = FakeController(clock)
            scheduler = CraneControlScheduler(
                controller,
                path,
                frequency_hz=10,
                stop_event=threading.Event(),
                motor_configs=MOTOR_CONFIGS,
                clock_ns=clock.clock,
                sleep_fn=clock.sleep,
            )

            commands = scheduler.commands_for_trajectory_index(0)

        self.assertEqual(tuple(commands), (100, 101, 102))
        self.assertEqual(commands[100].target_position_rad, 0.0)
        self.assertEqual(commands[101].target_velocity_rad_s, 2.0)
        self.assertEqual(controller.batches, [])

    def test_each_cycle_submits_one_synchronised_three_motor_batch(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.csv"
            write_trajectory(path)
            clock = ManualClock()
            controller = FakeController(clock)
            scheduler = CraneControlScheduler(
                controller,
                path,
                frequency_hz=100,
                stop_event=threading.Event(),
                motor_configs=MOTOR_CONFIGS,
                clock_ns=clock.clock,
                sleep_fn=clock.sleep,
            )
            scheduler.run()

        self.assertGreaterEqual(len(controller.batches), 3)
        for _, commands in controller.batches:
            self.assertEqual(tuple(commands), (100, 101, 102))
        self.assertEqual(scheduler.submitted_cycles, len(controller.batches))

    def test_late_scheduler_skips_deadlines_without_catchup_burst(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.csv"
            write_trajectory(path, duration=0.08)
            clock = ManualClock()
            controller = FakeController(clock, work_ns=25_000_000)
            scheduler = CraneControlScheduler(
                controller,
                path,
                frequency_hz=100,
                stop_event=threading.Event(),
                motor_configs=MOTOR_CONFIGS,
                clock_ns=clock.clock,
                sleep_fn=clock.sleep,
            )
            scheduler.run()

        deadlines = [reference for reference, _ in controller.batches]
        self.assertGreater(scheduler.skipped_cycles, 0)
        self.assertTrue(
            all(b - a >= scheduler.period_ns for a, b in zip(deadlines, deadlines[1:]))
        )
        self.assertLess(len(controller.batches), 9)


if __name__ == "__main__":
    unittest.main()
