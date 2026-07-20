import unittest

from communication.models import MotorState
from manual_control_demo.hardware import HardwareState, ManualHardwareBridge


class FakeController:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.discovered = (101,)
        self.configured = []
        self.enabled = []
        self.limits = []
        self.single_targets = []
        self.batches = []
        self.disabled = []
        self.disable_success = True
        self.emergency_calls = 0
        self.closed = False

    def enter_at_mode(self):
        pass

    def discover_motors(self):
        return self.discovered

    def start_bus_workers(self):
        pass

    def configure_speed_mode(self, motor_id):
        self.configured.append(motor_id)
        return True

    def enable_motor(self, motor_id):
        self.enabled.append(motor_id)
        return True

    def set_current_limit(self, motor_id, value):
        self.limits.append((motor_id, value))
        return True

    def queue_speed_target(self, motor_id, value):
        self.single_targets.append((motor_id, value))
        return True

    def queue_control_batch(self, commands):
        self.batches.append(commands)
        return True

    def get_state(self, motor_id):
        return MotorState(motor_id, 2.0, -0.5, 0.1, 28.0, 1, 1)

    def get_state_age_seconds(self, motor_id):
        return 0.01

    def disable_motor(self, motor_id):
        self.disabled.append(motor_id)
        return self.disable_success

    def emergency_stop_all(self):
        self.emergency_calls += 1

    def wait_until_emergency_sent(self, timeout_s):
        return True

    def close(self):
        self.closed = True


class ManualHardwareBridgeTests(unittest.TestCase):
    def setUp(self):
        self.controller = None

        def factory(**kwargs):
            self.controller = FakeController(**kwargs)
            self.controller.discovered = self.discovered
            return self.controller

        self.discovered = (101,)
        self.factory = factory
        self.bridge = ManualHardwareBridge(
            port="COM5",
            baud_rate=921600,
            axis_motor_ids={"slewing": 100, "trolleying": 101, "hoisting": 102},
            gear_ratios={"slewing": 0.1333, "trolleying": -0.01615, "hoisting": 0.0035},
            current_limit_a=3.0,
            controller_factory=factory,
        )

    def tearDown(self):
        self.bridge.close()

    def test_connect_discovers_without_enabling_and_exposes_only_present_axes(self):
        self.assertEqual(self.bridge.connect(), (101,))
        self.assertIs(self.bridge.state, HardwareState.CONNECTED)
        self.assertEqual(self.bridge.available_axes(), frozenset({"trolleying"}))
        self.assertEqual(self.controller.enabled, [])
        self.assertFalse(self.bridge.publish_joint_speeds({"trolleying": 0.01}))

    def test_arm_applies_limit_and_joint_speed_conversion(self):
        self.bridge.connect()
        self.bridge.arm()
        self.assertIs(self.bridge.state, HardwareState.ARMED)
        self.assertEqual(self.controller.configured, [101])
        self.assertEqual(self.controller.enabled, [101])
        self.assertEqual(self.controller.limits, [(101, 3.0)])

        self.assertTrue(
            self.bridge.publish_joint_speeds(
                {"slewing": 1.0, "trolleying": 0.008075, "hoisting": 1.0}
            )
        )
        command = self.controller.batches[-1][101]
        self.assertAlmostEqual(command.target_velocity_rad_s, -0.5)

    def test_emergency_stop_latches_fault_and_close_disables(self):
        self.bridge.connect()
        self.bridge.arm()
        self.bridge.emergency_stop("test")
        self.assertIs(self.bridge.state, HardwareState.FAULT)
        self.assertEqual(self.controller.emergency_calls, 1)
        self.bridge.close()
        self.assertTrue(self.controller.closed)

    def test_programmatic_speed_is_clamped_to_motor_protocol_limit(self):
        self.bridge.connect()
        self.bridge.arm()
        self.assertTrue(self.bridge.publish_joint_speeds({"trolleying": 1.0}))
        command = self.controller.batches[-1][101]
        self.assertEqual(command.target_velocity_rad_s, -30.0)

    def test_hoist_current_limit_can_be_overridden_without_raising_other_axes(self):
        self.bridge.close()
        self.discovered = (102,)
        self.bridge = ManualHardwareBridge(
            port="COM5",
            baud_rate=921600,
            axis_motor_ids={"slewing": 100, "trolleying": 101, "hoisting": 102},
            gear_ratios={"slewing": 0.1333, "trolleying": -0.01615, "hoisting": 0.0035},
            current_limit_a=3.0,
            axis_current_limits_a={"hoisting": 9.0},
            controller_factory=self.factory,
        )
        self.bridge.connect()
        self.bridge.arm()
        self.assertEqual(self.controller.limits, [(102, 9.0)])
        self.assertEqual(self.bridge.current_limit_for_axis("slewing"), 3.0)

    def test_failed_soft_stop_disable_falls_back_to_emergency_queue(self):
        self.bridge.connect()
        self.bridge.arm()
        self.controller.disable_success = False
        self.assertFalse(self.bridge.disarm())
        self.assertIs(self.bridge.state, HardwareState.FAULT)
        self.assertEqual(self.controller.emergency_calls, 1)


if __name__ == "__main__":
    unittest.main()
