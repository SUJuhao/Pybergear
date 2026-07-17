import unittest

from control.safety import MotorSafetyWatchdog


class FakeBus:
    def __init__(self, ages):
        self.ages = ages

    def get_state_age_seconds(self, motor_id):
        return self.ages.get(motor_id)


class FakeController:
    def __init__(self, ages):
        self.bus = FakeBus(ages)
        self.estops = 0

    def emergency_stop_all(self):
        self.estops += 1


class WatchdogTests(unittest.TestCase):
    def test_stale_feedback_triggers_emergency_stop(self):
        controller = FakeController({100: 0.01, 101: 0.3, 102: 0.01})
        watchdog = MotorSafetyWatchdog(
            controller, (100, 101, 102), maximum_feedback_age_s=0.2
        )
        self.assertTrue(watchdog.check_once())
        self.assertEqual(controller.estops, 1)
        self.assertEqual(watchdog.triggered_motor_id, 101)

    def test_missing_feedback_triggers_after_startup_grace(self):
        now = [0.0]
        controller = FakeController({})
        watchdog = MotorSafetyWatchdog(
            controller,
            (100,),
            startup_grace_s=1.0,
            clock=lambda: now[0],
        )
        self.assertFalse(watchdog.check_once())
        now[0] = 1.1
        self.assertTrue(watchdog.check_once())
        self.assertEqual(controller.estops, 1)


if __name__ == "__main__":
    unittest.main()
