from __future__ import annotations

import csv
import threading
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
from queue import Empty, Queue


@dataclass(frozen=True)
class ControlLogRecord:
    reference_time_ns: int
    submission_time_ns: int
    motor_id: int
    target_position_rad: float
    target_velocity_rad_s: float
    feedback_angle_rad: float | None
    feedback_speed_rad_s: float | None
    feedback_age_s: float | None


class ExperimentLogger:
    """Drain control records outside the scheduler and retain bounded history."""

    _STOP = object()

    def __init__(
        self,
        motor_ids: tuple[int, ...],
        output_path: str | Path | None = None,
        history_size: int = 10_000,
        flush_batch_size: int = 256,
    ) -> None:
        self.output_path = Path(output_path) if output_path is not None else None
        self.flush_batch_size = flush_batch_size
        self.history = {
            motor_id: deque(maxlen=history_size) for motor_id in motor_ids
        }
        self._queue: Queue[ControlLogRecord | object] = Queue()
        self._thread = threading.Thread(
            target=self._run,
            name="Experiment-Logger",
            daemon=True,
        )
        self._started = False

    def start(self) -> None:
        if self._started:
            raise RuntimeError("Experiment logger has already been started")
        self._started = True
        self._thread.start()

    def submit(self, record: ControlLogRecord) -> None:
        self._queue.put_nowait(record)

    def close(self, timeout_s: float = 2.0) -> None:
        if not self._started:
            return
        self._queue.put_nowait(self._STOP)
        self._thread.join(timeout=timeout_s)

    def _run(self) -> None:
        writer = None
        csv_file = None
        try:
            if self.output_path is not None:
                self.output_path.parent.mkdir(parents=True, exist_ok=True)
                csv_file = self.output_path.open("w", newline="", encoding="utf-8")
                writer = csv.DictWriter(
                    csv_file,
                    fieldnames=list(ControlLogRecord.__dataclass_fields__),
                )
                writer.writeheader()

            stopping = False
            while not stopping:
                batch: list[ControlLogRecord] = []
                try:
                    item = self._queue.get(timeout=0.1)
                except Empty:
                    continue

                if item is self._STOP:
                    stopping = True
                else:
                    batch.append(item)

                while len(batch) < self.flush_batch_size:
                    try:
                        item = self._queue.get_nowait()
                    except Empty:
                        break
                    if item is self._STOP:
                        stopping = True
                        break
                    batch.append(item)

                for record in batch:
                    self.history.setdefault(record.motor_id, deque(maxlen=10_000)).append(
                        record
                    )
                    if writer is not None:
                        writer.writerow(asdict(record))
                if csv_file is not None and batch:
                    csv_file.flush()
        finally:
            if csv_file is not None:
                csv_file.close()
