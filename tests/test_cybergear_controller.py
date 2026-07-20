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


class RecordingServiceBus:
    def __init__(self):
        self.calls = []

    def submit_service(self, **kwargs):
        self.calls.append((kwargs["motor_id"], kwargs["command_type"], kwargs["frame"]))
        return True


class CybergearControllerTests(unittest.TestCase):
    def assert_frame_hex(self, frame, expected_hex):
        self.assertEqual(frame, bytes.fromhex(expected_hex))

    def test_yourcee_adapter_envelope_and_motion_frame_match_golden_vector(self):
        controller = Cybergear()
        frame = controller.build_motion_target_frame(100, 1.0, 2.0, 1.8, 0.5)
        self.assertIsInstance(frame, bytes)
        self.assert_frame_hex(
            frame,
            "41 54 0b ff fb 24 08 8a 3c 88 88 00 eb 19 99 0d 0a",
        )

    def test_service_frames_match_cybergear_protocol_vectors(self):
        controller = Cybergear()
        cases = {
            "identify": (
                controller.build_identify_frame(100),
                "41 54 00 07 eb 24 01 00 0d 0a",
            ),
            "enable": (
                controller.build_enable_frame(100),
                "41 54 18 07 eb 24 08 00 00 00 00 00 00 00 00 0d 0a",
            ),
            "disable": (
                controller.build_disable_frame(100),
                "41 54 20 07 eb 24 08 00 00 00 00 00 00 00 00 0d 0a",
            ),
            "set_zero": (
                controller.build_zero_position_frame(100),
                "41 54 30 07 eb 24 08 01 00 00 00 00 00 00 00 0d 0a",
            ),
            "set_can_id": (
                controller.build_set_can_id_frame(1, 100),
                "41 54 3b 27 e8 0c 08 00 00 00 00 00 00 00 00 0d 0a",
            ),
            "parameter_read": (
                controller.build_parameter_read_frame(100, 0x1970),
                "41 54 88 07 eb 24 08 19 70 00 00 00 00 00 00 0d 0a",
            ),
        }
        for name, (actual, expected) in cases.items():
            with self.subTest(name=name):
                self.assert_frame_hex(actual, expected)

    def test_identify_uses_hardware_verified_dlc_one_payload(self):
        controller = Cybergear()
        frame = controller.build_identify_frame(101)
        self.assert_frame_hex(frame, "41 54 00 07 eb 2c 01 00 0d 0a")
        self.assertEqual(frame[6], 1)
        self.assertEqual(frame[7:8], b"\x00")

    def test_runtime_parameter_frames_match_golden_vectors(self):
        controller = Cybergear()
        cases = {
            "speed_mode": (
                controller._payload_to_frame(
                    controller._generate_speed_mode_payload_hex(101, 0x0570)
                ),
                "41 54 90 07 eb 2c 08 05 70 00 00 02 00 00 00 0d 0a",
            ),
            "speed_target": (
                controller.build_speed_target_frame(101, 1.25),
                "41 54 90 07 eb 2c 08 0a 70 00 00 00 00 a0 3f 0d 0a",
            ),
            "position_target": (
                controller.build_position_target_frame(102, -0.5),
                "41 54 90 07 eb 34 08 16 70 00 00 00 00 00 bf 0d 0a",
            ),
        }
        for name, (actual, expected) in cases.items():
            with self.subTest(name=name):
                self.assert_frame_hex(actual, expected)

    def test_adapter_identifier_uses_extended_data_frame_flag(self):
        controller = Cybergear()
        frame = controller.build_speed_target_frame(101, 0.0)
        packed_identifier = int.from_bytes(frame[2:6], "big")
        can_identifier = packed_identifier >> 3
        self.assertEqual(packed_identifier & 0b111, 0b100)
        self.assertEqual((can_identifier >> 24) & 0x1F, 0x12)
        self.assertEqual((can_identifier >> 8) & 0xFFFF, 0x00FD)
        self.assertEqual(can_identifier & 0xFF, 101)

    def test_encoder_rejects_dlc_mismatch_and_out_of_range_identifier(self):
        controller = Cybergear()
        with self.assertRaisesRegex(ValueError, "DLC/data mismatch"):
            controller._payload_to_frame("00 00 00 04 08 00")
        with self.assertRaisesRegex(ValueError, "motor_can_id must fit in 8 bits"):
            controller.build_enable_frame(256)

    def test_startup_preserves_per_motor_speed_mode_order(self):
        controller = Cybergear(motor_order=(100, 101, 102))
        bus = RecordingServiceBus()
        controller.bus = bus
        config = {
            "motors": {
                "rotation": {"can_id": 100, "mode": "motion"},
                "trolley": {
                    "can_id": 101,
                    "mode": "speed",
                    "current_limit_a": 4.0,
                },
                "lifting": {
                    "can_id": 102,
                    "mode": "speed",
                    "current_limit_a": 5.0,
                },
            }
        }

        controller.configure_and_enable_motors(config)

        self.assertEqual(
            [(motor_id, command_type) for motor_id, command_type, _ in bus.calls],
            [
                (100, "configure_motion"),
                (100, "enable"),
                (101, "configure_speed"),
                (101, "enable"),
                (101, "set_current_limit"),
                (102, "configure_speed"),
                (102, "enable"),
                (102, "set_current_limit"),
            ],
        )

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
