from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable


class MotorSafetyWatchdog:
    def __init__(
        self,
        controller,
        motor_ids,
        maximum_feedback_age_s: float = 0.2,
        check_interval_s: float = 0.02,
        startup_grace_s: float = 1.0,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if maximum_feedback_age_s <= 0:
            raise ValueError("maximum_feedback_age_s must be positive")
        self.controller = controller
        self.motor_ids = tuple(motor_ids)
        self.maximum_feedback_age_s = maximum_feedback_age_s
        self.check_interval_s = check_interval_s
        self.startup_grace_s = startup_grace_s
        self.stop_event = threading.Event()
        self._clock = clock
        self._started_at = clock()
        self.triggered_motor_id: int | None = None

    def run(self) -> None:
        while not self.stop_event.is_set():
            if self.check_once():
                return
            self.stop_event.wait(self.check_interval_s)

    def check_once(self) -> bool:
        in_startup_grace = self._clock() - self._started_at < self.startup_grace_s
        for motor_id in self.motor_ids:
            age = self.controller.bus.get_state_age_seconds(motor_id)
            if age is None:
                if in_startup_grace:
                    continue
                logging.critical("No feedback received for motor=%d", motor_id)
            elif age <= self.maximum_feedback_age_s:
                continue
            else:
                logging.critical(
                    "Feedback timeout: motor=%d age=%.3f s", motor_id, age
                )

            self.triggered_motor_id = motor_id
            self.controller.emergency_stop_all()
            return True
        return False

    def stop(self) -> None:
        self.stop_event.set()
