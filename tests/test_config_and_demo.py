import unittest

from Demo import motor_configs_by_id, resolve_project_path
from config_loader import load_config


class RuntimeConfigurationTests(unittest.TestCase):
    def test_runtime_configuration_matches_three_motor_order(self):
        config = load_config()
        motors = motor_configs_by_id(config)
        self.assertEqual(tuple(motors), (100, 101, 102))
        self.assertEqual(motors[100]["mode"], "motion")
        self.assertEqual(motors[101]["mode"], "speed")
        self.assertEqual(motors[102]["mode"], "speed")
        self.assertEqual(config["control"]["frequency_hz"], 100)

    def test_trajectory_path_is_project_relative_and_exists(self):
        config = load_config()
        path = resolve_project_path(config["trajectory"]["file"])
        self.assertTrue(path.is_file())

    def test_project_path_rejects_parent_escape(self):
        with self.assertRaises(ValueError):
            resolve_project_path("../outside.csv")


if __name__ == "__main__":
    unittest.main()
