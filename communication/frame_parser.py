from __future__ import annotations

from collections.abc import Callable


class ATFrameParser:
    """Incrementally parse binary ``AT`` CAN frames from arbitrary USB reads."""

    HEADER = b"AT"
    TRAILER = b"\r\n"
    MINIMUM_FRAME_LENGTH = 9
    MAXIMUM_DLC = 8

    def __init__(self, on_frame: Callable[[bytes], None]) -> None:
        self._buffer = bytearray()
        self._on_frame = on_frame
        self.invalid_bytes = 0
        self.frames_parsed = 0

    def feed(self, data: bytes) -> None:
        if not data:
            return

        self._buffer.extend(data)
        self._parse_available_frames()

    def _parse_available_frames(self) -> None:
        while True:
            header_index = self._buffer.find(self.HEADER)

            if header_index < 0:
                # A trailing 'A' may be the first half of a split header.
                keep = 1 if self._buffer.endswith(b"A") else 0
                removed = len(self._buffer) - keep
                if removed > 0:
                    del self._buffer[:removed]
                    self.invalid_bytes += removed
                return

            if header_index > 0:
                del self._buffer[:header_index]
                self.invalid_bytes += header_index

            if len(self._buffer) < 7:
                return

            dlc = self._buffer[6]
            if dlc > self.MAXIMUM_DLC:
                del self._buffer[0]
                self.invalid_bytes += 1
                continue

            frame_length = 2 + 4 + 1 + dlc + 2
            if len(self._buffer) < frame_length:
                return

            candidate = bytes(self._buffer[:frame_length])
            if candidate[-2:] != self.TRAILER:
                del self._buffer[0]
                self.invalid_bytes += 1
                continue

            del self._buffer[:frame_length]
            self.frames_parsed += 1
            self._on_frame(candidate)
