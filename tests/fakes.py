from __future__ import annotations

import threading


class FakeSerial:
    def __init__(self) -> None:
        self.is_open = True
        self._rx = bytearray()
        self._lock = threading.Lock()
        self.writes: list[bytes] = []
        self.write_threads: list[str] = []
        self.read_threads: list[str] = []

    @property
    def in_waiting(self) -> int:
        with self._lock:
            return len(self._rx)

    def write(self, data: bytes) -> int:
        self.writes.append(bytes(data))
        self.write_threads.append(threading.current_thread().name)
        return len(data)

    def read(self, size: int = 1) -> bytes:
        self.read_threads.append(threading.current_thread().name)
        with self._lock:
            result = bytes(self._rx[:size])
            del self._rx[:size]
            return result

    def inject_rx(self, data: bytes) -> None:
        with self._lock:
            self._rx.extend(data)
