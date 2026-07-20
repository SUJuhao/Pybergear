from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from time import monotonic_ns

import numpy as np
import pandas as pd

from communication.models import MotorCommand
from control.experiment_logger import ControlLogRecord, ExperimentLogger


class CraneControlScheduler:
    """Publish one atomic crane command snapshot per control deadline."""

    def __init__(
        self,
        controller,
        trajectory_path: str | Path,
        frequency_hz: float,
        stop_event: threading.Event,
        motor_configs: Mapping[int, Mapping[str, object]],
        experiment_logger: ExperimentLogger | None = None,
        direction: float = 1.0,
        clock_ns: Callable[[], int] = monotonic_ns,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> None:
        if frequency_hz <= 0:
            raise ValueError("frequency_hz must be positive")
        if not motor_configs:
            raise ValueError("motor_configs must not be empty")

        self.controller = controller
        self.frequency_hz = frequency_hz
        self.period_ns = int(1e9 / frequency_hz)
        self.stop_event = stop_event
        self.motor_configs = dict(motor_configs)
        self.motor_ids = tuple(self.motor_configs)
        self.experiment_logger = experiment_logger
        self.direction = direction
        self._clock_ns = clock_ns
        self._sleep = sleep_fn

        frame = pd.read_csv(Path(trajectory_path))
        if frame.empty:
            raise ValueError("Trajectory must contain at least one row")
        if "time" not in frame:
            raise ValueError("Trajectory is missing the time column")

        self.times = frame["time"].to_numpy(dtype=np.float64)
        if np.any(np.diff(self.times) <= 0):
            raise ValueError("Trajectory time values must be strictly increasing")

        self.positions: dict[int, np.ndarray] = {}
        self.velocities: dict[int, np.ndarray] = {}
        for trajectory_index, motor_id in enumerate(self.motor_ids, start=1):
            position_column = f"motor_pos_{trajectory_index}"
            velocity_column = f"motor_vel_{trajectory_index}"
            missing = [
                column
                for column in (position_column, velocity_column)
                if column not in frame
            ]
            if missing:
                raise ValueError(f"Trajectory is missing columns: {', '.join(missing)}")
            self.positions[motor_id] = frame[position_column].to_numpy(
                dtype=np.float64
            )
            self.velocities[motor_id] = frame[velocity_column].to_numpy(
                dtype=np.float64
            )

        self.skipped_cycles = 0
        self.submitted_cycles = 0
        self.rejected_cycles = 0
        self.maximum_consecutive_missing_feedback_cycles = 0
        self._missing_feedback_cycles = {motor_id: 0 for motor_id in self.motor_ids}
        self.feedback_age_samples: dict[int, list[float]] = {
            motor_id: [] for motor_id in self.motor_ids
        }

    def commands_for_trajectory_index(self, trajectory_index: int) -> dict[int, MotorCommand]:
        """Derive one command snapshot without reading feedback or transmitting."""
        if not 0 <= trajectory_index < len(self.times):
            raise IndexError("trajectory_index is outside the loaded trajectory")
        commands: dict[int, MotorCommand] = {}
        for motor_id in self.motor_ids:
            config = self.motor_configs[motor_id]
            commands[motor_id] = MotorCommand(
                mode=str(config["mode"]),
                target_position_rad=float(
                    self.positions[motor_id][trajectory_index] * self.direction
                ),
                target_velocity_rad_s=float(
                    self.velocities[motor_id][trajectory_index] * self.direction
                ),
                kp=float(config.get("kp", 0.0)),
                kd=float(config.get("kd", 0.0)),
            )
        return commands

    def run(self) -> None:
        start_ns = self._clock_ns()
        next_deadline_ns = start_ns
        first_trajectory_time = float(self.times[0])
        trajectory_duration = float(self.times[-1] - self.times[0])

        while not self.stop_event.is_set():
            now_ns = self._clock_ns()
            if now_ns < next_deadline_ns:
                remaining_ns = next_deadline_ns - now_ns
                if remaining_ns > 1_000_000:
                    self._sleep((remaining_ns - 500_000) / 1e9)
                else:
                    self._sleep(0)
                continue

            elapsed_s = (now_ns - start_ns) / 1e9
            if elapsed_s > trajectory_duration:
                break

            sample_time = first_trajectory_time + elapsed_s
            trajectory_index = int(
                min(np.searchsorted(self.times, sample_time, side="left"), len(self.times) - 1)
            )

            commands = self.commands_for_trajectory_index(trajectory_index)
            cached_states = {}
            feedback_ages = {}
            for motor_id in self.motor_ids:
                state = self.controller.bus.get_state(motor_id)
                cached_states[motor_id] = state
                age = self.controller.bus.get_state_age_seconds(motor_id)
                feedback_ages[motor_id] = age
                if age is None:
                    self._missing_feedback_cycles[motor_id] += 1
                    self.maximum_consecutive_missing_feedback_cycles = max(
                        self.maximum_consecutive_missing_feedback_cycles,
                        self._missing_feedback_cycles[motor_id],
                    )
                else:
                    self._missing_feedback_cycles[motor_id] = 0
                    self.feedback_age_samples[motor_id].append(age)

            accepted = self.controller.queue_control_batch(
                commands,
                reference_time_ns=next_deadline_ns,
            )
            submission_ns = self._clock_ns()
            if accepted:
                self.submitted_cycles += 1
            else:
                self.rejected_cycles += 1

            if self.experiment_logger is not None:
                for motor_id, command in commands.items():
                    state = cached_states[motor_id]
                    self.experiment_logger.submit(
                        ControlLogRecord(
                            reference_time_ns=next_deadline_ns,
                            submission_time_ns=submission_ns,
                            motor_id=motor_id,
                            target_position_rad=command.target_position_rad,
                            target_velocity_rad_s=command.target_velocity_rad_s,
                            feedback_angle_rad=(
                                state.angle_rad if state is not None else None
                            ),
                            feedback_speed_rad_s=(
                                state.speed_rad_s if state is not None else None
                            ),
                            feedback_age_s=feedback_ages[motor_id],
                        )
                    )

            next_deadline_ns += self.period_ns
            now_after_submission = self._clock_ns()
            if now_after_submission >= next_deadline_ns + self.period_ns:
                periods_late = (
                    now_after_submission - next_deadline_ns
                ) // self.period_ns
                skipped = int(periods_late + 1)
                self.skipped_cycles += skipped
                next_deadline_ns += skipped * self.period_ns

        logging.info(
            "Control finished: submitted=%d rejected=%d skipped=%d",
            self.submitted_cycles,
            self.rejected_cycles,
            self.skipped_cycles,
        )
