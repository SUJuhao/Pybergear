import copy
import unittest

from Demo import (
    collect_frame_dump,
    motor_configs_by_id,
    resolve_project_path,
    validate_hardware_execution,
)
from config_loader import load_config


class RuntimeConfigurationTests(unittest.TestCase):
    def test_runtime_configuration_matches_three_motor_order(self):
        config = load_config()
        motors = motor_configs_by_id(config)
        self.assertEqual(tuple(motors), (100, 101, 102))
        self.assertEqual(motors[100]["mode"], "motion")
        self.assertEqual(motors[101]["mode"], "speed")
        self.assertEqual(motors[102]["mode"], "speed")
        self.assertEqual(config["control"]["frequency_hz"], 10)

    def test_trajectory_path_is_project_relative_and_exists(self):
        config = load_config()
        path = resolve_project_path(config["trajectory"]["file"])
        self.assertTrue(path.is_file())

    def test_project_path_rejects_parent_escape(self):
        with self.assertRaises(ValueError):
            resolve_project_path("../outside.csv")

    def test_default_config_requires_explicit_hardware_acknowledgements(self):
        config = load_config()
        with self.assertRaisesRegex(ValueError, "Hardware execution blocked") as caught:
            validate_hardware_execution(
                config,
                allow_multi_motor=False,
                allow_can_id_remap=False,
                allow_zero_position=False,
                acknowledge_current_limits=False,
            )
        message = str(caught.exception)
        self.assertIn("configured motor count is 3", message)
        self.assertIn("CAN-ID remap", message)
        self.assertIn("current limits", message)

    def test_single_motion_motor_config_passes_first_gate_validation(self):
        config = copy.deepcopy(load_config())
        config["control"]["motor_order"] = [100]
        config["motors"] = {"rotation": config["motors"]["rotation"]}
        config["startup"]["can_id_remap"] = {}
        config["startup"]["set_zero_position"] = False
        validate_hardware_execution(
            config,
            allow_multi_motor=False,
            allow_can_id_remap=False,
            allow_zero_position=False,
            acknowledge_current_limits=False,
        )

    def test_frame_dump_contains_complete_discovery_and_first_cycle_without_io(self):
        config = load_config()
        frames = collect_frame_dump(config)
        self.assertEqual(frames[0][0], "adapter_enter_at_mode")
        discoveries = [entry for entry in frames if entry[0] == "discover"]
        self.assertEqual(len(discoveries), 128)
        # DLC=1 identify frames are 2-byte header + 4-byte ID + DLC + one
        # payload byte + CRLF. A 17-byte frame here is the silent DLC=8 bug.
        self.assertTrue(all(len(frame) == 10 for _, _, frame in discoveries))
        first_cycle = [entry for entry in frames if entry[0].startswith("first_cycle_")]
        self.assertEqual([motor_id for _, motor_id, _ in first_cycle], [100, 101, 102])


if __name__ == "__main__":
    unittest.main()
