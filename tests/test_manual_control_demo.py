import unittest

from manual_control_demo.models import ControlState, create_default_model


class ManualControlDemoModelTests(unittest.TestCase):
    def test_each_axis_uses_specified_motor_id_and_physical_unit(self):
        model = create_default_model()
        self.assertEqual(model.axes["slewing"].config.motor_id, 1)
        self.assertEqual(model.axes["slewing"].config.unit, "rad/s")
        self.assertEqual(model.axes["trolleying"].config.motor_id, 2)
        self.assertEqual(model.axes["trolleying"].config.unit, "m/s")
        self.assertEqual(model.axes["hoisting"].config.motor_id, 3)
        self.assertEqual(model.axes["hoisting"].config.unit, "m/s")

    def test_gear_mapping_uses_slow_magnitude_and_double_fast_speed(self):
        config = create_default_model().axes["slewing"].config
        self.assertAlmostEqual(config.speed_for_gear(-2), -0.40)
        self.assertAlmostEqual(config.speed_for_gear(-1), -0.20)
        self.assertAlmostEqual(config.speed_for_gear(0), 0.0)
        self.assertAlmostEqual(config.speed_for_gear(1), 0.20)
        self.assertAlmostEqual(config.speed_for_gear(2), 0.40)

    def test_gear_inputs_are_ignored_while_disarmed(self):
        model = create_default_model()
        self.assertFalse(model.set_gear("slewing", 2))
        self.assertEqual(model.axes["slewing"].gear, 0)

    def test_speed_settings_apply_only_while_disarmed(self):
        model = create_default_model()
        model.apply_speed_settings(
            {"slewing": 0.25, "trolleying": 0.14, "hoisting": 0.09}
        )
        self.assertAlmostEqual(model.axes["slewing"].config.default_speed, 0.25)

        model.arm()
        with self.assertRaises(RuntimeError):
            model.apply_speed_settings(
                {"slewing": 0.30, "trolleying": 0.16, "hoisting": 0.10}
            )

    def test_invalid_speed_setting_is_rejected_atomically(self):
        model = create_default_model()
        original = model.axes["slewing"].config.default_speed
        with self.assertRaises(ValueError):
            model.apply_speed_settings(
                {"slewing": 0.90, "trolleying": 0.14, "hoisting": 0.09}
            )
        self.assertEqual(model.axes["slewing"].config.default_speed, original)

    def test_ramp_changes_reference_without_jumping_to_target(self):
        model = create_default_model()
        model.arm()
        model.set_gear("slewing", 2)
        model.update(0.01)
        axis = model.axes["slewing"]
        self.assertGreater(axis.reference_speed, 0.0)
        self.assertLess(axis.reference_speed, axis.target_speed)

    def test_soft_stop_reaches_disarmed_state(self):
        model = create_default_model()
        model.arm()
        model.set_gear("trolleying", 2)
        for _ in range(50):
            model.update(0.01)
        model.request_soft_stop()
        for _ in range(500):
            model.update(0.01)
            if model.state is ControlState.DISARMED:
                break
        self.assertIs(model.state, ControlState.DISARMED)
        self.assertEqual(model.axes["trolleying"].gear, 0)


if __name__ == "__main__":
    unittest.main()
