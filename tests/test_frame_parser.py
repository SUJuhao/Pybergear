import unittest

from communication.frame_parser import ATFrameParser


def make_valid_frame(
    payload: bytes = b"\x01\x02\x03\x04\x05\x06\x07\x08",
    can_id: bytes = b"\x10\x03\x20\x00",
) -> bytes:
    return b"AT" + can_id + bytes((len(payload),)) + payload + b"\r\n"


class ATFrameParserTests(unittest.TestCase):
    def parse(self, data: bytes) -> tuple[list[bytes], ATFrameParser]:
        received: list[bytes] = []
        parser = ATFrameParser(received.append)
        parser.feed(data)
        return received, parser

    def test_one_complete_frame(self):
        frame = make_valid_frame()
        received, parser = self.parse(frame)
        self.assertEqual(received, [frame])
        self.assertEqual(parser.frames_parsed, 1)

    def test_two_frames_in_one_read(self):
        first = make_valid_frame(b"first")
        second = make_valid_frame(b"second")
        received, _ = self.parse(first + second)
        self.assertEqual(received, [first, second])

    def test_frame_split_after_every_possible_byte(self):
        frame = make_valid_frame()
        for split_at in range(1, len(frame)):
            with self.subTest(split_at=split_at):
                received: list[bytes] = []
                parser = ATFrameParser(received.append)
                parser.feed(frame[:split_at])
                self.assertEqual(received, [])
                parser.feed(frame[split_at:])
                self.assertEqual(received, [frame])

    def test_garbage_before_header(self):
        frame = make_valid_frame()
        received, parser = self.parse(b"garbage" + frame)
        self.assertEqual(received, [frame])
        self.assertEqual(parser.invalid_bytes, len(b"garbage"))

    def test_payload_may_contain_trailer_bytes(self):
        frame = make_valid_frame(b"\x01\r\n\x02\x03\x04\x05\x06")
        received, _ = self.parse(frame)
        self.assertEqual(received, [frame])

    def test_incomplete_frame_retained_until_remaining_bytes_arrive(self):
        frame = make_valid_frame()
        received: list[bytes] = []
        parser = ATFrameParser(received.append)
        parser.feed(frame[:-3])
        self.assertEqual(received, [])
        parser.feed(frame[-3:])
        self.assertEqual(received, [frame])

    def test_invalid_dlc_is_rejected_and_parser_recovers(self):
        invalid = b"AT" + b"\x00\x00\x00\x00" + b"\x09"
        valid = make_valid_frame()
        received, parser = self.parse(invalid + valid)
        self.assertEqual(received, [valid])
        self.assertGreater(parser.invalid_bytes, 0)

    def test_adjacent_motor_frames_remain_separate(self):
        motor_100 = make_valid_frame(can_id=b"\x10\x03\x20\x00")
        motor_101 = make_valid_frame(can_id=b"\x10\x03\x28\x00")
        received, _ = self.parse(motor_100 + motor_101)
        self.assertEqual(received, [motor_100, motor_101])


if __name__ == "__main__":
    unittest.main()
