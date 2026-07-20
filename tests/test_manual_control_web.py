import unittest

from fastapi.testclient import TestClient

from communication.models import MotorState
from manual_control_demo.hardware import HardwareState
from manual_control_demo.web_runtime import ManualWebRuntime
from manual_control_demo.web_server import create_app


class FakeWebHardware:
    def __init__(self):
        self.port = "COM5"
        self.state = HardwareState.DISCONNECTED
        self.last_error = ""
        self.axis_motor_ids = {"slewing": 100, "trolleying": 101, "hoisting": 102}
        self.gear_ratios = {"slewing": 0.1333, "trolleying": -0.01615, "hoisting": 0.0035}
        self.published = []
        self.arm_calls = 0
        self.close_calls = 0

    @property
    def is_connected(self):
        return self.state in {HardwareState.CONNECTED, HardwareState.ARMED}

    @property
    def is_armed(self):
        return self.state is HardwareState.ARMED

    def available_axes(self):
        return frozenset(self.axis_motor_ids) if self.is_connected else frozenset()

    def current_limit_for_axis(self, axis):
        return 9.0 if axis == "hoisting" else 3.0

    def connect(self):
        self.state = HardwareState.CONNECTED
        return (100, 101, 102)

    def arm(self):
        if self.state is not HardwareState.CONNECTED:
            raise RuntimeError("Hardware must be connected")
        self.arm_calls += 1
        self.state = HardwareState.ARMED

    def publish_joint_speeds(self, references):
        self.published.append(dict(references))
        return self.is_armed

    def feedback(self):
        return {
            axis: MotorState(motor_id, 1.0, 0.5, 0.1, 28.0, 1, 1)
            for axis, motor_id in self.axis_motor_ids.items()
        }

    def feedback_age_seconds(self, axis):
        return 0.01

    def disarm(self):
        self.state = HardwareState.CONNECTED
        return True

    def emergency_stop(self, reason="Emergency stop"):
        self.state = HardwareState.FAULT
        self.last_error = reason

    def close(self):
        self.close_calls += 1
        self.state = HardwareState.DISCONNECTED


class ManualWebRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.hardware = FakeWebHardware()
        self.runtime = ManualWebRuntime(self.hardware)

    def tearDown(self):
        self.runtime.close()

    def test_snapshot_starts_disconnected_with_axis_limits(self):
        snapshot = self.runtime.snapshot()
        self.assertFalse(snapshot["hardware"]["connected"])
        self.assertEqual(snapshot["axes"]["hoisting"]["current_limit_a"], 9.0)
        self.assertFalse(snapshot["axes"]["hoisting"]["available"])

    def test_connect_does_not_arm_or_publish(self):
        self.runtime.connect()
        self.assertIs(self.hardware.state, HardwareState.CONNECTED)
        self.assertEqual(self.hardware.arm_calls, 0)
        self.assertEqual(self.hardware.published, [])

    def test_armed_runtime_publishes_ramped_references(self):
        self.runtime.connect()
        self.runtime.arm()
        self.runtime.set_gear("hoisting", 1)
        self.runtime._tick(1.0, 0.01)
        self.assertTrue(self.hardware.published)
        self.assertGreater(self.hardware.published[-1]["hoisting"], 0.0)


class ManualWebApiTests(unittest.TestCase):
    def setUp(self):
        self.hardware = FakeWebHardware()
        self.runtime = ManualWebRuntime(self.hardware)
        self.client_context = TestClient(create_app(self.runtime))
        self.client = self.client_context.__enter__()

    def tearDown(self):
        self.client_context.__exit__(None, None, None)

    def test_portal_and_state_api_are_available_without_hardware_output(self):
        page = self.client.get("/")
        self.assertEqual(page.status_code, 200)
        self.assertIn("TOWER CRANE MOTOR CONTROL", page.text)
        state = self.client.get("/api/state").json()
        self.assertEqual(state["hardware"]["state"], "DISCONNECTED")
        self.assertEqual(self.hardware.published, [])

    def test_connect_and_arm_are_separate_api_gates(self):
        connected = self.client.post("/api/connect")
        self.assertEqual(connected.status_code, 200)
        self.assertEqual(self.hardware.arm_calls, 0)
        armed = self.client.post("/api/arm")
        self.assertEqual(armed.status_code, 200)
        self.assertEqual(self.hardware.arm_calls, 1)

    def test_websocket_emits_digital_twin_state(self):
        with self.client.websocket_connect("/ws") as websocket:
            message = websocket.receive_json()
        self.assertEqual(message["type"], "state")
        self.assertIn("axes", message["data"])


if __name__ == "__main__":
    unittest.main()
