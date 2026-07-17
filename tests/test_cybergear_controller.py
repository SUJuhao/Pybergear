import math
import unittest

from Cybergear import Cybergear
from communication.models import MotorCommand


def make_feedback_frame(motor_id: int, payload: bytes) -> bytes:
    can_id = bytes((0x10,)) + (motor_id * 8).to_bytes(2, "big") + b"\x00"
    return b"AT" + can_id + b"\x08" + payload + b"\r\n"


class RecordingBus:
    def __init__(self):
        self.batch = None
        self.single = None

    def submit_control_batch(self, items):
        self.batch = items
        return True

    def submit_control(self, **kwargs):
        self.single = kwargs
        return True


class CybergearControllerTests(unittest.TestCase):
    def test_verified_motion_encoder_is_returned_as_bytes(self):
        controller = Cybergear()
        frame = controller.build_motion_target_frame(100, 1.0, 2.0, 1.8, 0.5)
        self.assertIsInstance(frame, bytes)
        self.assertTrue(frame.startswith(b"AT"))
        self.assertTrue(frame.endswith(b"\r\n"))
        self.assertEqual(frame[6], 8)

    def test_feedback_decode_returns_immutable_latest_state_value(self):
        controller = Cybergear()
        payload = (
            (32768).to_bytes(2, "big")
            + (32768).to_bytes(2, "big")
            + (32768).to_bytes(2, "big")
            + (250).to_bytes(2, "big")
        )
        state = controller.decode_feedback_frame(make_feedback_frame(100, payload), 7)
        self.assertIsNotNone(state)
        self.assertEqual(state.motor_id, 100)
        self.assertEqual(state.sequence, 7)
        self.assertAlmostEqual(state.temperature_c, 25.0)
        self.assertLess(abs(state.angle_rad), 0.001)
        self.assertLess(abs(state.speed_rad_s), 0.001)
        self.assertLess(abs(state.torque_nm), 0.001)

    def test_mixed_batch_uses_one_submission_timestamp(self):
        controller = Cybergear()
        bus = RecordingBus()
        controller.bus = bus
        accepted = controller.queue_control_batch(
            {
                100: MotorCommand("motion", 1.0, 2.0, 1.8, 0.5),
                101: MotorCommand("speed", 3.0, 4.0),
                102: MotorCommand("speed", 5.0, 6.0),
            },
            reference_time_ns=123,
        )
        self.assertTrue(accepted)
        self.assertEqual(set(bus.batch), {100, 101, 102})
        self.assertEqual(
            len({item.submission_time_ns for item in bus.batch.values()}), 1
        )
        self.assertEqual(
            {item.reference_time_ns for item in bus.batch.values()}, {123}
        )
        self.assertEqual(bus.batch[100].command_type, "motion_target")
        self.assertEqual(bus.batch[101].command_type, "speed_target")


if __name__ == "__main__":
    unittest.main()
