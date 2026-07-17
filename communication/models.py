from __future__ import annotations

from dataclasses import dataclass
from threading import Event
from time import monotonic_ns


@dataclass(frozen=True)
class MotorState:
    motor_id: int
    angle_rad: float
    speed_rad_s: float
    torque_nm: float
    temperature_c: float
    received_ns: int
    sequence: int


@dataclass(frozen=True)
class MotorCommand:
    mode: str
    target_position_rad: float
    target_velocity_rad_s: float
    kp: float = 0.0
    kd: float = 0.0


@dataclass
class TxItem:
    frame: bytes
    motor_id: int | None
    command_type: str
    created_ns: int
    queue_kind: str = "control"
    reference_time_ns: int | None = None
    submission_time_ns: int | None = None
    sent_event: Event | None = None
    sent_successfully: bool | None = None

    @classmethod
    def create(
        cls,
        frame: bytes,
        motor_id: int | None,
        command_type: str,
        sent_event: Event | None = None,
        reference_time_ns: int | None = None,
        submission_time_ns: int | None = None,
        queue_kind: str = "control",
    ) -> "TxItem":
        created_ns = monotonic_ns()
        return cls(
            frame=frame,
            motor_id=motor_id,
            command_type=command_type,
            created_ns=created_ns,
            queue_kind=queue_kind,
            reference_time_ns=reference_time_ns,
            submission_time_ns=submission_time_ns or created_ns,
            sent_event=sent_event,
        )


@dataclass(frozen=True)
class TimingRecord:
    motor_id: int
    command_type: str
    reference_time_ns: int | None
    submission_time_ns: int
    transmission_time_ns: int
    feedback_time_ns: int | None = None
