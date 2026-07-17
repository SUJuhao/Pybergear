from __future__ import annotations

import logging
import threading
import time
from collections import deque
from time import monotonic_ns
from typing import Callable, Protocol

from communication.frame_parser import ATFrameParser
from communication.models import MotorState, TimingRecord, TxItem


class SerialPort(Protocol):
    """The subset of ``serial.Serial`` owned by the bus workers."""

    is_open: bool
    in_waiting: int

    def write(self, data: bytes) -> int: ...

    def read(self, size: int = 1) -> bytes: ...


class CyberGearBusManager:
    """Own all runtime serial I/O for one CyberGear CAN adapter."""

    def __init__(
        self,
        serial_port: SerialPort,
        decode_feedback: Callable[[bytes, int], MotorState | None],
        motor_order: tuple[int, ...],
        timing_history_size: int = 10_000,
    ) -> None:
        self._serial = serial_port
        self._decode_feedback = decode_feedback
        self._motor_order = motor_order

        self._shutdown = threading.Event()
        self._estop_latched = threading.Event()
        self._started = False

        # These locks protect mailboxes and caches, never serial I/O.
        self._tx_condition = threading.Condition()
        self._urgent_queue: deque[TxItem] = deque()
        self._service_queue: deque[TxItem] = deque()
        self._latest_control: dict[int, TxItem] = {}
        self._urgent_in_flight = 0
        self._service_in_flight = 0

        self._state_lock = threading.Lock()
        self._states: dict[int, MotorState] = {}
        self._rx_sequences: dict[int, int] = {}
        self._last_rx_ns: dict[int, int] = {}

        self._timing_lock = threading.Lock()
        self._last_tx_ns: dict[int, int] = {}
        self._last_tx_timing: dict[int, TimingRecord] = {}
        self._timing_records: deque[TimingRecord] = deque(
            maxlen=timing_history_size
        )

        self.overwritten_commands = 0
        self.rejected_control_commands = 0
        self.tx_errors = 0
        self.rx_errors = 0

        self._parser = ATFrameParser(self._handle_frame)
        self._tx_thread = threading.Thread(
            target=self._tx_loop,
            name="CyberGear-TX",
            daemon=True,
        )
        self._rx_thread = threading.Thread(
            target=self._rx_loop,
            name="CyberGear-RX",
            daemon=True,
        )

    @property
    def emergency_stop_latched(self) -> bool:
        return self._estop_latched.is_set()

    @property
    def parser_invalid_bytes(self) -> int:
        return self._parser.invalid_bytes

    @property
    def parser_frames_parsed(self) -> int:
        return self._parser.frames_parsed

    def start(self) -> None:
        if self._started:
            raise RuntimeError("Bus workers have already been started")
        if not self._serial.is_open:
            raise RuntimeError("Serial port must be open before starting bus workers")

        self._shutdown.clear()
        self._started = True
        self._tx_thread.start()
        self._rx_thread.start()

    def close(self) -> None:
        self._shutdown.set()
        with self._tx_condition:
            self._tx_condition.notify_all()

        if self._started:
            self._tx_thread.join(timeout=2.0)
            self._rx_thread.join(timeout=2.0)

    # ------------------------------------------------------------------
    # Control commands: latest value wins
    # ------------------------------------------------------------------

    def submit_control(
        self,
        motor_id: int,
        frame: bytes,
        command_type: str = "control",
        reference_time_ns: int | None = None,
        submission_time_ns: int | None = None,
    ) -> bool:
        return self.submit_control_batch(
            {
                motor_id: TxItem.create(
                    frame=frame,
                    motor_id=motor_id,
                    command_type=command_type,
                    reference_time_ns=reference_time_ns,
                    submission_time_ns=submission_time_ns,
                    queue_kind="control",
                )
            }
        )

    def submit_control_batch(self, commands: dict[int, TxItem]) -> bool:
        if self._estop_latched.is_set():
            self.rejected_control_commands += len(commands)
            return False

        with self._tx_condition:
            # Recheck under the mailbox lock so an emergency-stop cannot race
            # between the first check and publication.
            if self._estop_latched.is_set():
                self.rejected_control_commands += len(commands)
                return False

            for motor_id, item in commands.items():
                if motor_id in self._latest_control:
                    self.overwritten_commands += 1
                self._latest_control[motor_id] = item

            self._tx_condition.notify()
        return True

    # ------------------------------------------------------------------
    # Reliable service/configuration commands
    # ------------------------------------------------------------------

    def submit_service(
        self,
        frame: bytes,
        motor_id: int | None,
        command_type: str,
        wait_until_sent: bool = False,
        timeout_s: float = 1.0,
    ) -> bool:
        sent_event = threading.Event() if wait_until_sent else None
        item = TxItem.create(
            frame=frame,
            motor_id=motor_id,
            command_type=command_type,
            sent_event=sent_event,
            queue_kind="service",
        )

        with self._tx_condition:
            if self._estop_latched.is_set() and command_type != "disable":
                return False
            self._service_queue.append(item)
            self._tx_condition.notify()

        if sent_event is None:
            return True
        return sent_event.wait(timeout=timeout_s) and item.sent_successfully is True

    def wait_until_service_queue_empty(self, timeout_s: float = 2.0) -> bool:
        deadline = time.monotonic() + timeout_s
        with self._tx_condition:
            while (
                (self._service_queue or self._service_in_flight)
                and time.monotonic() < deadline
            ):
                self._tx_condition.wait(timeout=min(0.01, deadline - time.monotonic()))
            return not self._service_queue and self._service_in_flight == 0

    # ------------------------------------------------------------------
    # Emergency handling
    # ------------------------------------------------------------------

    def emergency_stop(self, disable_frames: dict[int, bytes]) -> None:
        self._estop_latched.set()
        with self._tx_condition:
            self._latest_control.clear()

            # Prevent an unsent configuration command such as enable from
            # executing after the emergency-disable batch.
            while self._service_queue:
                dropped = self._service_queue.popleft()
                dropped.sent_successfully = False
                if dropped.sent_event is not None:
                    dropped.sent_event.set()

            self._urgent_queue.clear()
            for motor_id in reversed(self._motor_order):
                frame = disable_frames.get(motor_id)
                if frame is not None:
                    self._urgent_queue.appendleft(
                        TxItem.create(
                            frame=frame,
                            motor_id=motor_id,
                            command_type="emergency_disable",
                            queue_kind="urgent",
                        )
                    )

            # Include additional configured frames after the stable motor order.
            known = set(self._motor_order)
            for motor_id, frame in disable_frames.items():
                if motor_id not in known:
                    self._urgent_queue.append(
                        TxItem.create(
                            frame=frame,
                            motor_id=motor_id,
                            command_type="emergency_disable",
                            queue_kind="urgent",
                        )
                    )
            self._tx_condition.notify_all()

    def wait_until_emergency_sent(self, timeout_s: float = 1.0) -> bool:
        deadline = time.monotonic() + timeout_s
        with self._tx_condition:
            while (
                (self._urgent_queue or self._urgent_in_flight)
                and time.monotonic() < deadline
            ):
                self._tx_condition.wait(timeout=min(0.01, deadline - time.monotonic()))
            return not self._urgent_queue and self._urgent_in_flight == 0

    def reset_emergency_stop(self) -> None:
        self._estop_latched.clear()

    # ------------------------------------------------------------------
    # Latest-state and timing access
    # ------------------------------------------------------------------

    def get_state(self, motor_id: int) -> MotorState | None:
        with self._state_lock:
            return self._states.get(motor_id)

    def get_state_age_seconds(self, motor_id: int) -> float | None:
        with self._state_lock:
            last_rx = self._last_rx_ns.get(motor_id)
        if last_rx is None:
            return None
        return (monotonic_ns() - last_rx) / 1e9

    def get_timing_records(self) -> tuple[TimingRecord, ...]:
        with self._timing_lock:
            return tuple(self._timing_records)

    # ------------------------------------------------------------------
    # Worker loops
    # ------------------------------------------------------------------

    def _tx_loop(self) -> None:
        while not self._shutdown.is_set():
            items = self._take_next_tx_items()
            if not items:
                continue

            for item in items:
                if self._shutdown.is_set():
                    self._finish_item(item, False)
                    return
                # Emergency commands may pre-empt an in-progress control batch
                # between frames.
                if (
                    item.command_type not in {"emergency_disable", "disable"}
                    and self._estop_latched.is_set()
                ):
                    self._finish_item(item, False)
                    break
                self._transmit(item)

    def _transmit(self, item: TxItem) -> None:
        try:
            written = self._serial.write(item.frame)
            if written != len(item.frame):
                raise IOError(f"Partial serial write: {written}/{len(item.frame)}")

            sent_ns = monotonic_ns()
            if item.motor_id is not None:
                timing = TimingRecord(
                    motor_id=item.motor_id,
                    command_type=item.command_type,
                    reference_time_ns=item.reference_time_ns,
                    submission_time_ns=item.submission_time_ns or item.created_ns,
                    transmission_time_ns=sent_ns,
                )
                with self._timing_lock:
                    self._last_tx_ns[item.motor_id] = sent_ns
                    self._last_tx_timing[item.motor_id] = timing
                    self._timing_records.append(timing)
            item.sent_successfully = True
        except Exception:
            item.sent_successfully = False
            self.tx_errors += 1
            logging.exception(
                "TX failure for motor=%s type=%s",
                item.motor_id,
                item.command_type,
            )
        finally:
            self._finish_item(item, item.sent_successfully is True)

    def _finish_item(self, item: TxItem, successful: bool) -> None:
        item.sent_successfully = successful
        with self._tx_condition:
            if item.queue_kind == "urgent" and self._urgent_in_flight > 0:
                self._urgent_in_flight -= 1
            elif item.queue_kind == "service" and self._service_in_flight > 0:
                self._service_in_flight -= 1
            self._tx_condition.notify_all()
        if item.sent_event is not None:
            item.sent_event.set()

    def _take_next_tx_items(self) -> list[TxItem]:
        with self._tx_condition:
            while (
                not self._shutdown.is_set()
                and not self._urgent_queue
                and not self._service_queue
                and not self._latest_control
            ):
                self._tx_condition.wait(timeout=0.01)

            if self._shutdown.is_set():
                return []
            if self._urgent_queue:
                item = self._urgent_queue.popleft()
                self._urgent_in_flight += 1
                self._tx_condition.notify_all()
                return [item]
            if self._service_queue:
                item = self._service_queue.popleft()
                self._service_in_flight += 1
                self._tx_condition.notify_all()
                return [item]

            latest = self._latest_control
            self._latest_control = {}

        ordered: list[TxItem] = []
        for motor_id in self._motor_order:
            item = latest.pop(motor_id, None)
            if item is not None:
                ordered.append(item)
        ordered.extend(latest.values())
        return ordered

    def _rx_loop(self) -> None:
        while not self._shutdown.is_set():
            try:
                waiting = self._serial.in_waiting
                if waiting > 0:
                    self._parser.feed(self._serial.read(waiting))
                else:
                    time.sleep(0.0005)
            except Exception:
                self.rx_errors += 1
                logging.exception("RX worker failure")
                time.sleep(0.01)

    def _handle_frame(self, frame: bytes) -> None:
        try:
            motor_id = self._extract_motor_id(frame)
            sequence = self._rx_sequences.get(motor_id, 0) + 1
            state = self._decode_feedback(frame, sequence)
            if state is None:
                return

            with self._state_lock:
                self._states[state.motor_id] = state
                self._rx_sequences[state.motor_id] = sequence
                self._last_rx_ns[state.motor_id] = state.received_ns

            with self._timing_lock:
                tx_timing = self._last_tx_timing.get(state.motor_id)
                if tx_timing is not None:
                    self._timing_records.append(
                        TimingRecord(
                            motor_id=state.motor_id,
                            command_type=tx_timing.command_type,
                            reference_time_ns=tx_timing.reference_time_ns,
                            submission_time_ns=tx_timing.submission_time_ns,
                            transmission_time_ns=tx_timing.transmission_time_ns,
                            feedback_time_ns=state.received_ns,
                        )
                    )
        except Exception:
            self.rx_errors += 1
            logging.exception("Failed to decode frame: %s", frame.hex(" "))

    @staticmethod
    def _extract_motor_id(frame: bytes) -> int:
        # This preserves the verified extraction used by the existing receiver.
        can_id_value = int.from_bytes(frame[3:5], byteorder="big")
        return can_id_value // 8
