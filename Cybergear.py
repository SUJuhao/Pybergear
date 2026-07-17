from __future__ import annotations

import logging
import platform
import struct
import time
from enum import Enum
from time import monotonic_ns
from typing import Any

import numpy as np

try:
    import serial
    import serial.tools.list_ports
    from serial.serialutil import SerialException
except ImportError:  # Allow protocol and concurrency tests without hardware extras.
    serial = None

    class SerialException(RuntimeError):
        pass

from communication.bus_manager import CyberGearBusManager
from communication.models import MotorCommand, MotorState, TxItem


CMD_IDENTIFY = 0x00
CMD_MIXWRITE = 0x01
CMD_ENABLE = 0x03
CMD_DISABLE = 0x04
CMD_SETZERO = 0x06
CMD_SETID = 0x07
CMD_PREAD = 0x11
CMD_PWRITE = 0x12

INDEX_MODE = 0x0570
INDEX_VEC = 0x0A70
INDEX_POS = 0x1670
INDEX_VECLT = 0x1770
INDEX_CURLT = 0x1870
INDEX_MECH_POS = 0x1970
INDEX_MECH_VEC = 0x1B70
INDEX_CIRCLE = 0x1D70

P_MIN = -12.5
P_MAX = 12.5
V_MIN = -30.0
V_MAX = 30.0
T_MIN = -12.0
T_MAX = 12.0
KP_MIN = 0.0
KP_MAX = 500.0
KD_MIN = 0.0
KD_MAX = 5.0


class MotionType(Enum):
    MOTION = 0
    POSITION = 1
    SPEED = 2
    CURRENT = 3


class Cybergear:
    """CyberGear protocol facade backed by a single-owner serial bus.

    Direct serial access is deliberately confined to synchronous startup. After
    :meth:`start_bus_workers`, all writes and reads belong to the bus workers.
    """

    def __init__(
        self,
        baud_rate: int = 921600,
        port: str = "auto",
        timeout: float = 0.0,
        write_timeout: float = 0.02,
        motor_order: tuple[int, ...] = (100, 101, 102),
        serial_factory: Any | None = None,
    ) -> None:
        self.baud_rate = baud_rate
        self.port = port
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.motor_ids = tuple(motor_order)
        self.current_motor_motion_type: dict[int, MotionType] = {}

        self._serial_factory = serial_factory
        self._serial_port: Any | None = None
        self._at_mode_entered = False
        self.bus: CyberGearBusManager | None = None

    # ------------------------------------------------------------------
    # Synchronous startup. Runtime code must not access the serial object.
    # ------------------------------------------------------------------

    def _resolve_port(self) -> str:
        if self.port != "auto":
            return self.port
        if platform.system() == "Linux":
            return "/dev/ttyUSB0"
        if serial is None:
            raise SerialException("pyserial is required for automatic port discovery")

        available_ports = list(serial.tools.list_ports.grep("CH340"))
        if not available_ports:
            raise SerialException("YourCee USB-CAN device not found")
        return available_ports[0].device

    def _open_serial_port(self) -> None:
        if self._serial_port is not None and self._serial_port.is_open:
            return

        factory = self._serial_factory
        if factory is None:
            if serial is None:
                raise SerialException(
                    "pyserial is not installed; run pip install -r requirements.txt"
                )
            factory = serial.Serial

        self.port = self._resolve_port()
        self._serial_port = factory(
            port=self.port,
            baudrate=self.baud_rate,
            timeout=0,
            write_timeout=self.write_timeout,
        )

    def enter_at_mode(self, response_timeout_s: float = 1.0) -> None:
        self._open_serial_port()
        command = bytes.fromhex("41 54 2b 41 54 0d 0a")
        self._startup_write(command)

        response = self._startup_read_until_quiet(response_timeout_s)
        if response != b"OK\r\n":
            raise RuntimeError(f"AT mode command returned an error: {response!r}")
        self._at_mode_entered = True

    def discover_motors(
        self,
        response_timeout_s: float = 1.0,
    ) -> tuple[int, ...]:
        if not self._at_mode_entered:
            raise RuntimeError("enter_at_mode() must complete before discovery")

        for motor_can_id in range(128):
            self._startup_write(self.build_identify_frame(motor_can_id))

        response = self._startup_read_until_quiet(response_timeout_s)
        discovered = self._analyze_raw(response.hex(" ")) if response else []
        if not discovered:
            raise RuntimeError("No available motors found")

        self.current_motor_motion_type = {
            motor_id: MotionType.MOTION for motor_id, _ in discovered
        }
        return tuple(self.current_motor_motion_type)

    def _startup_write(self, frame: bytes) -> None:
        if self._serial_port is None or not self._serial_port.is_open:
            raise RuntimeError("Serial port is not open")
        written = self._serial_port.write(frame)
        if written != len(frame):
            raise IOError(f"Partial serial write: {written}/{len(frame)}")

    def _startup_read_until_quiet(self, timeout_s: float) -> bytes:
        if self._serial_port is None:
            raise RuntimeError("Serial port is not open")

        deadline = time.monotonic() + timeout_s
        chunks: list[bytes] = []
        last_data_at: float | None = None
        while time.monotonic() < deadline:
            waiting = self._serial_port.in_waiting
            if waiting:
                chunks.append(self._serial_port.read(waiting))
                last_data_at = time.monotonic()
            elif last_data_at is not None and time.monotonic() - last_data_at >= 0.02:
                break
            else:
                time.sleep(0.001)
        return b"".join(chunks)

    def start_bus_workers(self) -> None:
        if not self._at_mode_entered:
            raise RuntimeError("Startup must enter AT mode before bus workers start")
        if self._serial_port is None:
            raise RuntimeError("Serial port is not open")
        if self.bus is not None:
            raise RuntimeError("Bus workers have already been created")

        self._serial_port.timeout = self.timeout
        self._serial_port.write_timeout = self.write_timeout
        self.bus = CyberGearBusManager(
            serial_port=self._serial_port,
            decode_feedback=self.decode_feedback_frame,
            motor_order=self.motor_ids,
        )
        self.bus.start()

    # ------------------------------------------------------------------
    # Existing protocol encoding. Kept separate from concurrency changes.
    # ------------------------------------------------------------------

    @staticmethod
    def _generate_can_id_and_com_type(
        communication_type: int,
        motor_can_id: int,
        target_can_id: int = 0,
        host_id: int = 253,
    ) -> str:
        motor_can_id_bin = (
            f"{communication_type:08b}"
            + f"{target_can_id:08b}"
            + f"{host_id:08b}"
            + f"{motor_can_id:08b}"
            + "100"
        )
        hex_str = f"{int(motor_can_id_bin, 2):08X}"
        return " ".join(hex_str[i : i + 2] for i in range(0, len(hex_str), 2))

    def _generate_can_id_and_comm_hex(
        self,
        communication_type: int,
        motor_can_id: int,
        target_can_id: int,
    ) -> str:
        return self._generate_can_id_and_com_type(
            communication_type, motor_can_id, target_can_id
        )

    @staticmethod
    def _build_at_command_hex(can_payload_hex: str) -> str:
        return f"41 54 {can_payload_hex} 0d 0a"

    @staticmethod
    def _hex_command_to_bytes(hex_command: str) -> bytes:
        return bytes.fromhex(hex_command)

    @staticmethod
    def _map_can_id_to_hex_identifier(motor_can_id: int) -> str:
        if motor_can_id < 0:
            raise ValueError("motor_can_id must be non-negative")
        hex_value = 8 * motor_can_id - 764
        return format(max(0, min(hex_value, 255)), "02X")

    @staticmethod
    def _map_hex_identifier_to_can_id(hex_value: int) -> int:
        return (hex_value + 764) // 8

    @staticmethod
    def trans_to_4bit_float(float_num: float) -> str:
        return struct.pack("<f", float_num).hex(" ")

    @staticmethod
    def _float_to_uint16_hex(value: float, min_value: float, max_value: float) -> str:
        value = max(min_value, min(value, max_value))
        scale = 65535 / (max_value - min_value)
        return format(int((value - min_value) * scale), "04x")

    def _float_to_uint16_hex_kp(self, value: float) -> str:
        return self._float_to_uint16_hex(value, KP_MIN, KP_MAX)

    def _float_to_uint16_hex_kd(self, value: float) -> str:
        return self._float_to_uint16_hex(value, KD_MIN, KD_MAX)

    def _float_to_uint16_hex_pos(self, value: float) -> str:
        return self._float_to_uint16_hex(value, P_MIN, P_MAX)

    def _float_to_uint16_hex_vel(self, value: float) -> str:
        return self._float_to_uint16_hex(value, V_MIN, V_MAX)

    def _generate_identify_payload_hex(self, motor_can_id: int) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_IDENTIFY, motor_can_id, target_can_id=0
        )
        return f"{can_id} 01 00"

    def _generate_enable_payload_hex(self, motor_can_id: int) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_ENABLE, motor_can_id, target_can_id=0
        )
        return f"{can_id} 08 00 00 00 00 00 00 00 00"

    def _generate_disable_payload_hex(self, motor_can_id: int) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_DISABLE, motor_can_id, target_can_id=0
        )
        return f"{can_id} 08 00 00 00 00 00 00 00 00"

    def _generate_set_zero_position_payload_hex(self, motor_can_id: int) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_SETZERO, motor_can_id, target_can_id=0
        )
        return f"{can_id} 08 01 01 00 00 00 00 00 00"

    def _generate_set_canid_payload_hex(
        self, motor_can_id: int, target_can_id: int
    ) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_SETID, motor_can_id, target_can_id
        )
        return f"{can_id} 08 00 00 00 00 00 00 00 00"

    def _generate_pread_payload_hex(
        self, motor_can_id: int, parameter_index: int
    ) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_PREAD, motor_can_id, target_can_id=0
        )
        index_hex = format(parameter_index, "04x")
        index_part = f"{index_hex[:2]} {index_hex[2:]}"
        return f"{can_id} 08 {index_part} 00 00 00"

    def _generate_motion_mix_payload_hex(
        self,
        motor_can_id: int,
        t_ref: float,
        p_ref: float,
        v_ref: float,
        Kp: float,
        Kd: float,
    ) -> str:
        # t_ref is retained for API compatibility with the verified encoder.
        self._float_to_uint16_hex_pos(t_ref)
        position = self._float_to_uint16_hex_pos(p_ref)
        velocity = self._float_to_uint16_hex_vel(v_ref)
        kp = self._float_to_uint16_hex_kp(Kp)
        kd = self._float_to_uint16_hex_kd(Kd)
        data = (
            f"{position[:2]} {position[2:]} {velocity[:2]} {velocity[2:]} "
            f"{kp[:2]} {kp[2:]} {kd[:2]} {kd[2:]}"
        )
        can_identifier = self._map_can_id_to_hex_identifier(motor_can_id)
        return f"0b ff fb {can_identifier} 08 {data}"

    def _generate_pwrite_payload_hex(
        self, motor_can_id: int, parameter_index: int, value: float
    ) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_PWRITE, motor_can_id, target_can_id=0
        )
        index_hex = format(parameter_index, "04x")
        index_part = f"{index_hex[:2]} {index_hex[2:]}"
        return f"{can_id} 08 {index_part} 00 00 {self.trans_to_4bit_float(value)}"

    def _generate_speed_mode_payload_hex(
        self, motor_can_id: int, parameter_index: int
    ) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_PWRITE, motor_can_id, target_can_id=0
        )
        index_hex = format(parameter_index, "04x")
        index_part = f"{index_hex[:2]} {index_hex[2:]}"
        return f"{can_id} 08 {index_part} 00 00 02 00 00 00"

    def _generate_position_mode_payload_hex(
        self, motor_can_id: int, parameter_index: int
    ) -> str:
        can_id = self._generate_can_id_and_comm_hex(
            CMD_PWRITE, motor_can_id, target_can_id=0
        )
        index_hex = format(parameter_index, "04x")
        index_part = f"{index_hex[:2]} {index_hex[2:]}"
        return f"{can_id} 08 {index_part} 00 00 01 00 00 00"

    # ------------------------------------------------------------------
    # Pure frame builders
    # ------------------------------------------------------------------

    def _payload_to_frame(self, payload_hex: str) -> bytes:
        return self._hex_command_to_bytes(self._build_at_command_hex(payload_hex))

    def build_identify_frame(self, motor_can_id: int) -> bytes:
        return self._payload_to_frame(self._generate_identify_payload_hex(motor_can_id))

    def build_enable_frame(self, motor_can_id: int) -> bytes:
        return self._payload_to_frame(self._generate_enable_payload_hex(motor_can_id))

    def build_disable_frame(self, motor_can_id: int) -> bytes:
        return self._payload_to_frame(self._generate_disable_payload_hex(motor_can_id))

    def build_zero_position_frame(self, motor_can_id: int) -> bytes:
        return self._payload_to_frame(
            self._generate_set_zero_position_payload_hex(motor_can_id)
        )

    def build_set_can_id_frame(self, motor_can_id: int, target_can_id: int) -> bytes:
        return self._payload_to_frame(
            self._generate_set_canid_payload_hex(motor_can_id, target_can_id)
        )

    def build_motion_target_frame(
        self,
        motor_can_id: int,
        target_angle_rad: float,
        target_velocity_rad_s: float,
        kp: float,
        kd: float,
    ) -> bytes:
        return self._payload_to_frame(
            self._generate_motion_mix_payload_hex(
                motor_can_id=motor_can_id,
                t_ref=0.0,
                p_ref=target_angle_rad,
                v_ref=target_velocity_rad_s,
                Kp=kp,
                Kd=kd,
            )
        )

    def build_speed_target_frame(
        self, motor_can_id: int, target_speed_rad_s: float
    ) -> bytes:
        return self._payload_to_frame(
            self._generate_pwrite_payload_hex(
                motor_can_id, INDEX_VEC, target_speed_rad_s
            )
        )

    def build_position_target_frame(
        self, motor_can_id: int, target_position_rad: float
    ) -> bytes:
        return self._payload_to_frame(
            self._generate_pwrite_payload_hex(
                motor_can_id, INDEX_POS, target_position_rad
            )
        )

    # ------------------------------------------------------------------
    # Configuration APIs: service queue, optionally wait until sent.
    # ------------------------------------------------------------------

    def _require_bus(self) -> CyberGearBusManager:
        if self.bus is None:
            raise RuntimeError("start_bus_workers() must be called first")
        return self.bus

    def _submit_service(
        self,
        frame: bytes,
        motor_can_id: int | None,
        command_type: str,
        wait_until_sent: bool = True,
        timeout_s: float = 1.0,
    ) -> bool:
        return self._require_bus().submit_service(
            frame=frame,
            motor_id=motor_can_id,
            command_type=command_type,
            wait_until_sent=wait_until_sent,
            timeout_s=timeout_s,
        )

    def configure_motion_mode(self, motor_can_id: int) -> bool:
        frame = self._payload_to_frame(
            self._generate_pwrite_payload_hex(motor_can_id, INDEX_MODE, 0.0)
        )
        success = self._submit_service(frame, motor_can_id, "configure_motion")
        if success:
            self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        return success

    def configure_speed_mode(self, motor_can_id: int) -> bool:
        frame = self._payload_to_frame(
            self._generate_speed_mode_payload_hex(motor_can_id, INDEX_MODE)
        )
        success = self._submit_service(frame, motor_can_id, "configure_speed")
        if success:
            self.current_motor_motion_type[motor_can_id] = MotionType.SPEED
        return success

    def configure_position_mode(self, motor_can_id: int) -> bool:
        frame = self._payload_to_frame(
            self._generate_position_mode_payload_hex(motor_can_id, INDEX_MODE)
        )
        success = self._submit_service(frame, motor_can_id, "configure_position")
        if success:
            self.current_motor_motion_type[motor_can_id] = MotionType.POSITION
        return success

    def set_current_limit(self, motor_can_id: int, current_limit_a: float) -> bool:
        frame = self._payload_to_frame(
            self._generate_pwrite_payload_hex(
                motor_can_id, INDEX_CURLT, current_limit_a
            )
        )
        return self._submit_service(frame, motor_can_id, "set_current_limit")

    def enable_motor(self, motor_can_id: int) -> bool:
        return self._submit_service(
            self.build_enable_frame(motor_can_id), motor_can_id, "enable"
        )

    def disable_motor(self, motor_can_id: int) -> bool:
        return self._submit_service(
            self.build_disable_frame(motor_can_id), motor_can_id, "disable"
        )

    def set_zero_position(self, motor_can_id: int) -> bool:
        return self._submit_service(
            self.build_zero_position_frame(motor_can_id), motor_can_id, "set_zero"
        )

    def set_can_id(self, motor_can_id: int, target_can_id: int) -> bool:
        success = self._submit_service(
            self.build_set_can_id_frame(motor_can_id, target_can_id),
            motor_can_id,
            "set_can_id",
        )
        if success and motor_can_id in self.current_motor_motion_type:
            mode = self.current_motor_motion_type.pop(motor_can_id)
            self.current_motor_motion_type[target_can_id] = mode
        return success

    def configure_motor_modes(self, config: dict[str, Any]) -> None:
        for motor in config["motors"].values():
            motor_id = int(motor["can_id"])
            mode = motor["mode"]
            if mode == "motion":
                success = self.configure_motion_mode(motor_id)
            elif mode == "speed":
                success = self.configure_speed_mode(motor_id)
            elif mode == "position":
                success = self.configure_position_mode(motor_id)
            else:
                raise ValueError(f"Unsupported motor mode: {mode}")
            if not success:
                raise TimeoutError(f"Failed to configure motor {motor_id} in {mode} mode")

    def configure_motor_limits(self, config: dict[str, Any]) -> None:
        for motor in config["motors"].values():
            current_limit = motor.get("current_limit_a")
            if current_limit is not None and not self.set_current_limit(
                int(motor["can_id"]), float(current_limit)
            ):
                raise TimeoutError(
                    f"Failed to set current limit for motor {motor['can_id']}"
                )

    def enable_all_motors(self) -> None:
        for motor_id in self.motor_ids:
            if not self.enable_motor(motor_id):
                raise TimeoutError(f"Failed to enable motor {motor_id}")

    def wait_until_configuration_sent(self, timeout_s: float = 2.0) -> bool:
        return self._require_bus().wait_until_service_queue_empty(timeout_s)

    # ------------------------------------------------------------------
    # Runtime APIs: encode and publish only; never wait or read.
    # ------------------------------------------------------------------

    def queue_motion_target(
        self,
        motor_can_id: int,
        target_angle_rad: float,
        target_velocity_rad_s: float,
        kp: float,
        kd: float,
        reference_time_ns: int | None = None,
    ) -> bool:
        return self._require_bus().submit_control(
            motor_id=motor_can_id,
            frame=self.build_motion_target_frame(
                motor_can_id,
                target_angle_rad,
                target_velocity_rad_s,
                kp,
                kd,
            ),
            command_type="motion_target",
            reference_time_ns=reference_time_ns,
        )

    def queue_speed_target(
        self,
        motor_can_id: int,
        target_speed_rad_s: float,
        reference_time_ns: int | None = None,
    ) -> bool:
        return self._require_bus().submit_control(
            motor_id=motor_can_id,
            frame=self.build_speed_target_frame(motor_can_id, target_speed_rad_s),
            command_type="speed_target",
            reference_time_ns=reference_time_ns,
        )

    def queue_motion_batch(
        self,
        commands: dict[int, tuple[float, float, float, float]],
        reference_time_ns: int | None = None,
    ) -> bool:
        mixed = {
            motor_id: MotorCommand(
                mode="motion",
                target_position_rad=position,
                target_velocity_rad_s=velocity,
                kp=kp,
                kd=kd,
            )
            for motor_id, (position, velocity, kp, kd) in commands.items()
        }
        return self.queue_control_batch(mixed, reference_time_ns)

    def queue_control_batch(
        self,
        commands: dict[int, MotorCommand],
        reference_time_ns: int | None = None,
    ) -> bool:
        submission_ns = monotonic_ns()
        items: dict[int, TxItem] = {}
        for motor_id, command in commands.items():
            if command.mode == "motion":
                frame = self.build_motion_target_frame(
                    motor_id,
                    command.target_position_rad,
                    command.target_velocity_rad_s,
                    command.kp,
                    command.kd,
                )
                command_type = "motion_target"
            elif command.mode == "speed":
                frame = self.build_speed_target_frame(
                    motor_id, command.target_velocity_rad_s
                )
                command_type = "speed_target"
            elif command.mode == "position":
                frame = self.build_position_target_frame(
                    motor_id, command.target_position_rad
                )
                command_type = "position_target"
            else:
                raise ValueError(f"Unsupported runtime mode: {command.mode}")

            items[motor_id] = TxItem.create(
                frame=frame,
                motor_id=motor_id,
                command_type=command_type,
                reference_time_ns=reference_time_ns,
                submission_time_ns=submission_ns,
            )
        return self._require_bus().submit_control_batch(items)

    # ------------------------------------------------------------------
    # Asynchronous feedback and emergency handling
    # ------------------------------------------------------------------

    def decode_feedback_frame(
        self, frame: bytes, sequence: int
    ) -> MotorState | None:
        if len(frame) < 17 or frame[2] not in (0x10, 0x14):
            return None

        motor_id = self._extract_verified_motor_id(frame)
        data = frame[7:15]
        angle_raw = int.from_bytes(data[0:2], "big")
        speed_raw = int.from_bytes(data[2:4], "big")
        torque_raw = int.from_bytes(data[4:6], "big")
        temperature_raw = int.from_bytes(data[6:8], "big")

        return MotorState(
            motor_id=motor_id,
            angle_rad=(angle_raw / 65535.0) * (8.0 * np.pi) - 4.0 * np.pi,
            speed_rad_s=(speed_raw / 65535.0) * 60.0 - 30.0,
            torque_nm=(torque_raw / 65535.0) * 24.0 - 12.0,
            temperature_c=temperature_raw / 10.0,
            received_ns=monotonic_ns(),
            sequence=sequence,
        )

    @staticmethod
    def _extract_verified_motor_id(frame: bytes) -> int:
        return int.from_bytes(frame[3:5], byteorder="big") // 8

    def get_state(self, motor_can_id: int) -> MotorState | None:
        return self._require_bus().get_state(motor_can_id)

    def emergency_stop_all(self) -> None:
        self._require_bus().emergency_stop(
            {motor_id: self.build_disable_frame(motor_id) for motor_id in self.motor_ids}
        )

    def wait_until_emergency_sent(self, timeout_s: float = 1.0) -> bool:
        return self._require_bus().wait_until_emergency_sent(timeout_s)

    def close(self) -> None:
        if self.bus is not None:
            self.bus.close()
        if self._serial_port is not None and self._serial_port.is_open:
            self._serial_port.close()

    @staticmethod
    def _analyze_raw(raw_data: str) -> list[tuple[int, str]]:
        if len(raw_data) < 12:
            return []
        raw_frames = raw_data[6:-6].split(" 0d 0a 41 54 ")
        messages: list[tuple[int, str]] = []
        for data in raw_frames:
            if len(data) < 11:
                continue
            motor_bits = "".join(
                f"{byte:08b}" for byte in bytes.fromhex(data[0:11])
            )[:29]
            motor_can_id_hex = f"{int(motor_bits, 2):08X}"
            motor_can_id = int(motor_can_id_hex[4:6], 16)
            raw_bytes = bytes.fromhex(data[14:])
            mcu_id = hex(int.from_bytes(raw_bytes, byteorder="little"))[2:]
            messages.append((motor_can_id, mcu_id))
        return messages
