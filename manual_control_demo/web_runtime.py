from __future__ import annotations

import threading
import time
from typing import Any

from manual_control_demo.hardware import HardwareState, ManualHardwareBridge
from manual_control_demo.models import ControlState, DemoControlModel, create_default_model


class ManualWebRuntime:
    """Own the browser-independent 100 Hz manual-control lifecycle."""

    FEEDBACK_TIMEOUT_S = 0.30
    FEEDBACK_STARTUP_GRACE_S = 0.75

    def __init__(
        self,
        hardware: ManualHardwareBridge,
        model: DemoControlModel | None = None,
        update_hz: float = 100.0,
    ) -> None:
        if update_hz <= 0.0:
            raise ValueError("update_hz must be positive")
        self.hardware = hardware
        self.model = model or create_default_model()
        self.update_hz = update_hz
        self._period_s = 1.0 / update_hz
        self._lock = threading.RLock()
        self._operation_lock = threading.Lock()
        self._shutdown = threading.Event()
        self._thread: threading.Thread | None = None
        self._armed_at: float | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._shutdown.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="Manual-Web-Control",
            daemon=True,
        )
        self._thread.start()

    def connect(self) -> tuple[int, ...]:
        with self._operation_lock:
            if self.hardware.state is HardwareState.FAULT:
                self.hardware.close()
            discovered = self.hardware.connect()
        with self._lock:
            self.model.last_status = (
                f"Connected to {self.hardware.port}; discovered motors "
                f"{list(discovered)}."
            )
        return discovered

    def arm(self) -> None:
        with self._operation_lock:
            self.hardware.arm()
        with self._lock:
            self.model.arm()
            limits = ", ".join(
                f"{axis} {self.hardware.current_limit_for_axis(axis):g} A"
                for axis in sorted(self.hardware.available_axes())
            )
            self.model.last_status = f"Hardware armed ({limits})."
            self._armed_at = time.monotonic()

    def set_gear(self, axis: str, gear: int) -> bool:
        with self._lock:
            if axis not in self.model.axes:
                raise KeyError(axis)
            if axis not in self.hardware.available_axes():
                raise RuntimeError(f"{axis.title()} motor is not available")
            return self.model.set_gear(axis, gear)

    def apply_speed_settings(self, speeds: dict[str, float]) -> None:
        with self._lock:
            self.model.apply_speed_settings(speeds)

    def soft_stop(self) -> None:
        with self._lock:
            self.model.request_soft_stop()

    def emergency_stop(self, reason: str = "Operator emergency stop") -> None:
        with self._operation_lock:
            self.hardware.emergency_stop(reason)
        with self._lock:
            self.model.force_disarmed(
                "Emergency stop latched. Reconnect to resume."
            )
            self._armed_at = None

    def disconnect(self) -> None:
        with self._operation_lock:
            self.hardware.close()
        with self._lock:
            self.model.force_disarmed("Hardware disconnected. Outputs blocked.")
            self._armed_at = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            available = self.hardware.available_axes()
            axes = {}
            for name, axis in self.model.axes.items():
                age = (
                    self.hardware.feedback_age_seconds(name)
                    if name in available and self.hardware.is_connected
                    else None
                )
                axes[name] = {
                    "motor_id": axis.config.motor_id,
                    "name": axis.config.dof_name,
                    "unit": axis.config.unit,
                    "available": name in available,
                    "gear": axis.gear,
                    "default_speed": axis.config.default_speed,
                    "minimum_speed": axis.config.minimum_default_speed,
                    "maximum_speed": axis.config.maximum_default_speed,
                    "fast_speed": axis.config.default_speed * axis.config.fast_ratio,
                    "target_speed": axis.target_speed,
                    "reference_speed": axis.reference_speed,
                    "measured_speed": axis.measured_speed,
                    "position": axis.position,
                    "normalized_position": axis.normalized_position,
                    "current_limit_a": self.hardware.current_limit_for_axis(name),
                    "feedback_age_s": age,
                }
            return {
                "hardware": {
                    "state": self.hardware.state.value,
                    "port": self.hardware.port,
                    "connected": self.hardware.is_connected,
                    "armed": self.hardware.is_armed,
                    "last_error": self.hardware.last_error,
                },
                "control": {
                    "state": self.model.state.value,
                    "status": self.model.last_status,
                    "update_hz": self.update_hz,
                },
                "axes": axes,
                "timestamp": time.time(),
            }

    def close(self) -> None:
        self._shutdown.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        with self._operation_lock:
            self.hardware.close()
        with self._lock:
            self.model.force_disarmed("Server stopped. Hardware disabled.")
            self._armed_at = None

    def _run(self) -> None:
        previous = time.monotonic()
        next_tick = previous
        while not self._shutdown.is_set():
            now = time.monotonic()
            if now < next_tick:
                self._shutdown.wait(next_tick - now)
                continue
            dt = min(0.05, max(0.0, now - previous))
            previous = now
            next_tick += self._period_s
            if now - next_tick > self._period_s:
                next_tick = now + self._period_s
            try:
                self._tick(now, dt)
            except Exception as exc:
                try:
                    self.hardware.emergency_stop(f"Control loop failure: {exc}")
                finally:
                    with self._lock:
                        self.model.force_disarmed(
                            f"Control loop fault: {exc}"
                        )
                        self._armed_at = None

    def _tick(self, now: float, dt: float) -> None:
        with self._lock:
            self.model.update(dt, simulate_feedback=False)
            references = {
                name: axis.reference_speed
                for name, axis in self.model.axes.items()
            }
            control_state = self.model.state

        if self.hardware.is_armed:
            if not self.hardware.publish_joint_speeds(references):
                raise RuntimeError("Hardware rejected manual speed batch")
            self._apply_feedback()
            if self._feedback_is_stale(now):
                self.hardware.emergency_stop("Motor feedback timeout")
                with self._lock:
                    self.model.force_disarmed(
                        "Feedback timeout: emergency stop latched."
                    )
                    self._armed_at = None
                return

        if control_state is ControlState.SOFT_STOPPING and all(
            abs(speed) < 0.0005 for speed in references.values()
        ):
            with self._operation_lock:
                disabled = self.hardware.disarm()
            with self._lock:
                status = (
                    "Soft stop complete. Motors disabled."
                    if disabled
                    else "Disable failed: emergency stop latched."
                )
                self.model.force_disarmed(status)
                self._armed_at = None

    def _apply_feedback(self) -> None:
        feedback = self.hardware.feedback()
        with self._lock:
            for axis_name, state in feedback.items():
                axis = self.model.axes[axis_name]
                ratio = self.hardware.gear_ratios[axis_name]
                axis.position = state.angle_rad * ratio
                axis.measured_speed = state.speed_rad_s * ratio

    def _feedback_is_stale(self, now: float) -> bool:
        with self._lock:
            armed_at = self._armed_at
        if armed_at is None or now - armed_at < self.FEEDBACK_STARTUP_GRACE_S:
            return False
        for axis in self.hardware.available_axes():
            age = self.hardware.feedback_age_seconds(axis)
            if age is None or age > self.FEEDBACK_TIMEOUT_S:
                return True
        return False
