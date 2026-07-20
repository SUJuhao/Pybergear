from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class ControlState(str, Enum):
    DISARMED = "DISARMED"
    ARMED = "ARMED"
    SOFT_STOPPING = "SOFT STOPPING"


@dataclass
class AxisSpeedConfig:
    motor_id: int
    dof_name: str
    unit: str
    default_speed: float
    minimum_default_speed: float
    maximum_default_speed: float
    fast_ratio: float = 2.0

    def validate_default_speed(self, value: float) -> None:
        if not self.minimum_default_speed <= value <= self.maximum_default_speed:
            raise ValueError(
                f"{self.dof_name} speed must be between "
                f"{self.minimum_default_speed:.3f} and "
                f"{self.maximum_default_speed:.3f} {self.unit}."
            )

    def speed_for_gear(self, gear: int) -> float:
        if gear not in {-2, -1, 0, 1, 2}:
            raise ValueError(f"Invalid gear: {gear}")
        if abs(gear) == 2:
            return math.copysign(self.fast_ratio * self.default_speed, gear)
        return gear * self.default_speed


@dataclass
class AxisRuntime:
    config: AxisSpeedConfig
    minimum_position: float
    maximum_position: float
    position: float
    maximum_acceleration: float
    maximum_deceleration: float
    gear: int = 0
    target_speed: float = 0.0
    reference_speed: float = 0.0
    measured_speed: float = 0.0

    def update(
        self,
        dt: float,
        state: ControlState,
        *,
        simulate_feedback: bool = True,
    ) -> None:
        if dt <= 0:
            return

        requested = (
            self.config.speed_for_gear(self.gear)
            if state is ControlState.ARMED
            else 0.0
        )

        # Demo operating envelope: do not integrate beyond the displayed track.
        if self.position <= self.minimum_position and requested < 0:
            requested = 0.0
        if self.position >= self.maximum_position and requested > 0:
            requested = 0.0
        self.target_speed = requested

        accelerating = (
            self.reference_speed == 0.0
            or requested == 0.0
            or math.copysign(1.0, self.reference_speed)
            == math.copysign(1.0, requested)
            and abs(requested) > abs(self.reference_speed)
        )
        rate = self.maximum_acceleration if accelerating else self.maximum_deceleration
        if state is ControlState.SOFT_STOPPING:
            rate = self.maximum_deceleration
        self.reference_speed = _move_towards(
            self.reference_speed,
            requested,
            rate * dt,
        )

        if not simulate_feedback:
            return

        # First-order simulated sensor response. This value is display-only.
        response_fraction = min(1.0, 9.0 * dt)
        self.measured_speed += (
            self.reference_speed - self.measured_speed
        ) * response_fraction
        self.position = min(
            self.maximum_position,
            max(
                self.minimum_position,
                self.position + self.measured_speed * dt,
            ),
        )

    @property
    def normalized_position(self) -> float:
        span = self.maximum_position - self.minimum_position
        if span <= 0:
            return 0.0
        return (self.position - self.minimum_position) / span


class DemoControlModel:
    def __init__(self, axes: dict[str, AxisRuntime]) -> None:
        self.axes = axes
        self.state = ControlState.DISARMED
        self.last_status = "Demo ready. Press Enter to arm simulated control."

    def arm(self) -> bool:
        if self.state is ControlState.SOFT_STOPPING:
            self.last_status = "Wait for the soft stop to complete before re-arming."
            return False
        self.state = ControlState.ARMED
        self.last_status = "Simulated control armed. No hardware output is connected."
        return True

    def request_soft_stop(self) -> None:
        for axis in self.axes.values():
            axis.gear = 0
        if self.state is ControlState.DISARMED:
            self.last_status = "Control is already disarmed."
            return
        self.state = ControlState.SOFT_STOPPING
        self.last_status = "Soft stopping all simulated axes…"

    def set_gear(self, axis_name: str, gear: int) -> bool:
        if gear not in {-2, -1, 0, 1, 2}:
            raise ValueError(f"Invalid gear: {gear}")
        if self.state is not ControlState.ARMED:
            self.last_status = "Gear input ignored: press Enter to arm the demo."
            return False
        axis = self.axes[axis_name]
        axis.gear = gear
        axis.config.speed_for_gear(gear)
        self.last_status = (
            f"{axis.config.dof_name}: gear {gear:+d}, target "
            f"{axis.config.speed_for_gear(gear):+.3f} {axis.config.unit}."
        )
        return True

    def apply_speed_settings(self, proposed: dict[str, float]) -> None:
        if self.state is not ControlState.DISARMED:
            raise RuntimeError("Speed settings can only be changed while disarmed.")
        if set(proposed) != set(self.axes):
            raise ValueError("A speed value is required for every axis.")

        for axis_name, value in proposed.items():
            self.axes[axis_name].config.validate_default_speed(value)
        for axis_name, value in proposed.items():
            self.axes[axis_name].config.default_speed = float(value)
        self.last_status = "Speed settings applied to this demo session."

    def update(self, dt: float, *, simulate_feedback: bool = True) -> None:
        for axis in self.axes.values():
            axis.update(dt, self.state, simulate_feedback=simulate_feedback)

        if self.state is ControlState.SOFT_STOPPING and all(
            abs(axis.reference_speed) < 0.0005
            and abs(axis.measured_speed) < 0.001
            for axis in self.axes.values()
        ):
            for axis in self.axes.values():
                axis.reference_speed = 0.0
                axis.measured_speed = 0.0
            self.state = ControlState.DISARMED
            self.last_status = "Soft stop complete. Speed settings are editable."

    def force_disarmed(self, status: str) -> None:
        for axis in self.axes.values():
            axis.gear = 0
            axis.target_speed = 0.0
            axis.reference_speed = 0.0
        self.state = ControlState.DISARMED
        self.last_status = status


def _move_towards(current: float, target: float, maximum_delta: float) -> float:
    difference = target - current
    if abs(difference) <= maximum_delta:
        return target
    return current + math.copysign(maximum_delta, difference)


def create_default_model() -> DemoControlModel:
    # Maximum slow speeds are abs(gear_ratio) * 30 rad/s / 2x fast ratio.
    # This keeps the most aggressive UI gear at the CyberGear velocity limit.
    return DemoControlModel(
        axes={
            "slewing": AxisRuntime(
                config=AxisSpeedConfig(
                    motor_id=100,
                    dof_name="Slewing",
                    unit="rad/s",
                    default_speed=0.02,
                    minimum_default_speed=0.005,
                    maximum_default_speed=1.9995,
                ),
                minimum_position=-math.pi,
                maximum_position=math.pi,
                position=math.radians(-24.3),
                maximum_acceleration=0.45,
                maximum_deceleration=0.70,
            ),
            "trolleying": AxisRuntime(
                config=AxisSpeedConfig(
                    motor_id=101,
                    dof_name="Trolleying",
                    unit="m/s",
                    default_speed=0.005,
                    minimum_default_speed=0.001,
                    maximum_default_speed=0.24225,
                ),
                minimum_position=0.0,
                maximum_position=2.5,
                position=1.14,
                maximum_acceleration=0.30,
                maximum_deceleration=0.45,
            ),
            "hoisting": AxisRuntime(
                config=AxisSpeedConfig(
                    motor_id=102,
                    dof_name="Hoisting",
                    unit="m/s",
                    default_speed=0.002,
                    minimum_default_speed=0.0005,
                    maximum_default_speed=0.0525,
                ),
                minimum_position=0.0,
                maximum_position=1.5,
                position=0.72,
                maximum_acceleration=0.22,
                maximum_deceleration=0.34,
            ),
        }
    )
