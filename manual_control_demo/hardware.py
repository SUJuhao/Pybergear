from __future__ import annotations

import threading
import time
from enum import Enum
from typing import Any, Callable

from Cybergear import Cybergear, V_MAX, V_MIN
from communication.models import MotorCommand, MotorState


class HardwareState(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTING = "CONNECTING"
    CONNECTED = "CONNECTED"
    ARMED = "ARMED"
    FAULT = "FAULT"


class ManualHardwareBridge:
    """Translate manual joint-speed references onto the CyberGear bus."""

    def __init__(
        self,
        *,
        port: str,
        baud_rate: int,
        axis_motor_ids: dict[str, int],
        gear_ratios: dict[str, float],
        current_limit_a: float = 3.0,
        axis_current_limits_a: dict[str, float] | None = None,
        controller_factory: Callable[..., Cybergear] = Cybergear,
    ) -> None:
        if current_limit_a <= 0.0 or current_limit_a > 23.0:
            raise ValueError("current_limit_a must be in (0, 23]")
        if set(axis_motor_ids) != set(gear_ratios):
            raise ValueError("Every manual axis requires a motor ID and gear ratio")
        if any(ratio == 0.0 for ratio in gear_ratios.values()):
            raise ValueError("Gear ratios must be non-zero")
        axis_current_limits_a = dict(axis_current_limits_a or {})
        unknown_axes = set(axis_current_limits_a) - set(axis_motor_ids)
        if unknown_axes:
            raise ValueError(f"Unknown current-limit axes: {sorted(unknown_axes)}")
        invalid_limits = {
            axis: value
            for axis, value in axis_current_limits_a.items()
            if value <= 0.0 or value > 23.0
        }
        if invalid_limits:
            raise ValueError(f"Axis current limits must be in (0, 23]: {invalid_limits}")

        self.port = port
        self.baud_rate = baud_rate
        self.axis_motor_ids = dict(axis_motor_ids)
        self.gear_ratios = dict(gear_ratios)
        self.current_limit_a = current_limit_a
        self.axis_current_limits_a = axis_current_limits_a
        self._controller_factory = controller_factory
        self._controller: Cybergear | None = None
        self._state = HardwareState.DISCONNECTED
        self._available_motor_ids: frozenset[int] = frozenset()
        self._last_error = ""
        self._lock = threading.RLock()

    @property
    def state(self) -> HardwareState:
        with self._lock:
            return self._state

    @property
    def last_error(self) -> str:
        with self._lock:
            return self._last_error

    @property
    def is_connected(self) -> bool:
        return self.state in {HardwareState.CONNECTED, HardwareState.ARMED}

    @property
    def is_armed(self) -> bool:
        return self.state is HardwareState.ARMED

    def available_axes(self) -> frozenset[str]:
        with self._lock:
            available = self._available_motor_ids
        return frozenset(
            axis
            for axis, motor_id in self.axis_motor_ids.items()
            if motor_id in available
        )

    def current_limit_for_axis(self, axis: str) -> float:
        if axis not in self.axis_motor_ids:
            raise KeyError(axis)
        return self.axis_current_limits_a.get(axis, self.current_limit_a)

    def connect(self) -> tuple[int, ...]:
        with self._lock:
            if self._state is not HardwareState.DISCONNECTED:
                raise RuntimeError(f"Cannot connect while {self._state.value.lower()}")
            self._state = HardwareState.CONNECTING
            self._last_error = ""

        controller: Cybergear | None = None
        try:
            motor_order = tuple(self.axis_motor_ids.values())
            controller = self._controller_factory(
                baud_rate=self.baud_rate,
                port=self.port,
                timeout=0.0,
                write_timeout=0.02,
                motor_order=motor_order,
            )
            controller.enter_at_mode()
            discovered = controller.discover_motors()
            configured = frozenset(motor_order)
            available = frozenset(discovered) & configured
            if not available:
                raise RuntimeError(
                    "No configured manual-control motors were discovered"
                )
            controller.start_bus_workers()
            with self._lock:
                self._controller = controller
                self._available_motor_ids = available
                self._state = HardwareState.CONNECTED
            return tuple(sorted(available))
        except Exception as exc:
            if controller is not None:
                controller.close()
            with self._lock:
                self._controller = None
                self._available_motor_ids = frozenset()
                self._state = HardwareState.FAULT
                self._last_error = str(exc)
            raise

    def arm(self) -> None:
        with self._lock:
            if self._state is not HardwareState.CONNECTED:
                raise RuntimeError("Hardware must be connected and disarmed before arming")
            controller = self._require_controller()
            motor_ids = tuple(sorted(self._available_motor_ids))

        enabled: list[int] = []
        try:
            for motor_id in motor_ids:
                axis = next(
                    name
                    for name, configured_id in self.axis_motor_ids.items()
                    if configured_id == motor_id
                )
                current_limit = self.axis_current_limits_a.get(
                    axis, self.current_limit_a
                )
                if not controller.configure_speed_mode(motor_id):
                    raise RuntimeError(f"Failed to configure motor {motor_id}")
                if not controller.enable_motor(motor_id):
                    raise RuntimeError(f"Failed to enable motor {motor_id}")
                enabled.append(motor_id)
                if not controller.set_current_limit(motor_id, current_limit):
                    raise RuntimeError(
                        f"Failed to set {current_limit:g} A limit for motor {motor_id}"
                    )
                if not controller.queue_speed_target(motor_id, 0.0):
                    raise RuntimeError(f"Failed to zero motor {motor_id}")
            with self._lock:
                self._state = HardwareState.ARMED
                self._last_error = ""
        except Exception as exc:
            if not self._disable_ids(controller, enabled):
                controller.emergency_stop_all()
                controller.wait_until_emergency_sent(timeout_s=1.0)
            with self._lock:
                self._state = HardwareState.FAULT
                self._last_error = str(exc)
            raise

    def publish_joint_speeds(self, joint_speeds: dict[str, float]) -> bool:
        with self._lock:
            if self._state is not HardwareState.ARMED:
                return False
            controller = self._require_controller()
            available = self._available_motor_ids

        commands: dict[int, MotorCommand] = {}
        for axis, joint_speed in joint_speeds.items():
            motor_id = self.axis_motor_ids[axis]
            if motor_id not in available:
                continue
            motor_speed = float(joint_speed) / self.gear_ratios[axis]
            # Defense in depth for callers outside the bounded Qt spin boxes.
            motor_speed = min(V_MAX, max(V_MIN, motor_speed))
            commands[motor_id] = MotorCommand(
                mode="speed",
                target_position_rad=0.0,
                target_velocity_rad_s=motor_speed,
            )
        return bool(commands) and controller.queue_control_batch(commands)

    def feedback(self) -> dict[str, MotorState]:
        with self._lock:
            if not self.is_connected:
                return {}
            controller = self._require_controller()
            available = self._available_motor_ids
        states: dict[str, MotorState] = {}
        for axis, motor_id in self.axis_motor_ids.items():
            if motor_id not in available:
                continue
            state = controller.get_state(motor_id)
            if state is not None:
                states[axis] = state
        return states

    def feedback_age_seconds(self, axis: str) -> float | None:
        with self._lock:
            if not self.is_connected:
                return None
            controller = self._require_controller()
        motor_id = self.axis_motor_ids[axis]
        return controller.get_state_age_seconds(motor_id)

    def disarm(self) -> bool:
        with self._lock:
            if self._state is not HardwareState.ARMED:
                return self._state is HardwareState.CONNECTED
            controller = self._require_controller()
            motor_ids = tuple(sorted(self._available_motor_ids))

        for motor_id in motor_ids:
            controller.queue_speed_target(motor_id, 0.0)
        time.sleep(0.05)
        disabled = self._disable_ids(controller, motor_ids)
        if not disabled:
            self.emergency_stop("Disable failed during soft stop")
            return False
        with self._lock:
            if self._state is HardwareState.ARMED:
                self._state = HardwareState.CONNECTED
        return True

    def emergency_stop(self, reason: str = "Emergency stop requested") -> None:
        with self._lock:
            controller = self._controller
            connected = self._state in {
                HardwareState.CONNECTED,
                HardwareState.ARMED,
            }
        if controller is not None and connected:
            controller.emergency_stop_all()
            controller.wait_until_emergency_sent(timeout_s=1.0)
        with self._lock:
            self._state = HardwareState.FAULT
            self._last_error = reason

    def close(self) -> None:
        with self._lock:
            controller = self._controller
            state = self._state
        if controller is not None:
            if state is HardwareState.ARMED:
                self.disarm()
            elif state is HardwareState.CONNECTED:
                if not self._disable_ids(controller, self._available_motor_ids):
                    controller.emergency_stop_all()
                    controller.wait_until_emergency_sent(timeout_s=1.0)
            controller.close()
        with self._lock:
            self._controller = None
            self._available_motor_ids = frozenset()
            self._state = HardwareState.DISCONNECTED

    def _disable_ids(self, controller: Cybergear, motor_ids: Any) -> bool:
        successful = True
        for motor_id in motor_ids:
            try:
                successful = controller.disable_motor(int(motor_id)) and successful
            except Exception:
                successful = False
        return successful

    def _require_controller(self) -> Cybergear:
        if self._controller is None:
            raise RuntimeError("Hardware controller is not available")
        return self._controller
