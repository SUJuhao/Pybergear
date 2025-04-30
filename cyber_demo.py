# region: Imports and Constants
# ┌───────────────────────────────────────────────┐
# │ This region contains all imports and global   │
# │ constants used throughout the script.         │
# └───────────────────────────────────────────────┘
# -*- coding: utf-8 -*-
import time
import serial
import serial.tools.list_ports
import logging
import platform
import numpy as np
from serial.serialutil import SerialException
from collections import deque
import struct
from enum import Enum
import threading

CMD_IDENTIFY = 0x00
CMD_MIXWRITE = 0x01
CMD_ENABLE = 0x03
CMD_DISABLE = 0x04
CMD_SETZERO = 0x06
CMD_PWRITE = 0x12

INDEX_MODE = 0x0570
INDEX_VEC = 0x0A70
INDEX_POS = 0x1670
INDEX_CUR = 0x1870
INDEX_POSKP = 0x1470
INDEX_VECKP = 0x0B70
INDEX_VECKI = 0x0C70
INDEX_CURKP = 0x0D70
INDEX_CURKI = 0x0E70
INDEX_VECLT = 0x1770
INDEX_CURLT = 0x1870
INDEX_TORLT = 0x1F70
INDEX_MECH_POS = 0x0170
INDEX_MECH_VEC = 0x0270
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

MST_CAN_ID = 0xFF
# endregion

# region: Cybergear Class and Utilities
# ┌───────────────────────────────────────────────┐
# │ This region defines the Cybergear class,      │
# │ including all utility methods and CAN         │
# │ communication logic.                          │
# └───────────────────────────────────────────────┘
class MotionType(Enum):
    MOTION = 0      # Motion control mode: 5 parameters
    ELECTRIC = 1    # Electric current mode: Iq current
    SPEED = 2       # Speed mode: target speed
    POSITION = 3    # Position mode: target position

class Cybergear:
    def __init__(self, baud_rate: int = 921600, port: str = "auto", timeout: int = 1):
        # Initialize class variables
        self.baud_rate: int = baud_rate
        self.port: str = port
        self.timeout: int = timeout
        self.serial_port: serial.Serial = None
        self.current_motor_motion_type: dict[int, MotionType] = {}
        self._serial_rx_buffer = deque()
        if self.port == "auto":
            if platform.system() == 'Linux':
                self.port = '/dev/ttyUSB0'
            else:
                available_ports = list(serial.tools.list_ports.grep('CH340'))
                if available_ports:
                    self.port = available_ports[0].device
                else:
                    raise SerialException("Youcee USB-CAN device not found")
        self._open_serial_port()
        self._test_connection_and_discover_motors()
        self.target_angle_log = []
        self.target_speed_log = []
        self.sensor_angle_log = {}  # {can_id: [angle, ...]}
        self.sensor_speed_log = {}
        self.sensor_time_log = {}
        self.time_log= {}
        self._last_command_time = None
        self.serial_lock = threading.Lock()  # Add a lock for thread-safe serial access

    # region: Utility Methods
    # ┌───────────────────────────────────────────────┐
    # │ Utility functions for data conversion,        │
    # │ command sending, and CAN ID generation.       │
    # └───────────────────────────────────────────────┘
    @staticmethod
    def trans_to_4bit_float(float_num: float) -> str:
        """
        Convert a float to a 4-byte hex string (little-endian).
        :param float_num: Float number.
        :return: Hex string, e.g. "00 00 46 41"
        """
        byte_data = struct.pack('<f', float_num)
        return byte_data.hex(' ')

    @staticmethod
    def send_command(ser, hex_data, lock=None):
        """
        Send a hex string command to the serial port.
        :param ser: Serial port object.
        :param hex_data: Hex string to send.
        :param lock: threading.Lock for thread safety.
        """
        try:
            if lock:
                with lock:
                    ser.write(bytes.fromhex(hex_data))
            else:
                ser.write(bytes.fromhex(hex_data))
        except SerialException as e:
            logging.error(f"Send error: {e}")
            ser.close()
            ser.open()

    @staticmethod
    def _generate_can_id_and_com_type(communication_type: int, motor_can_id: int, host_id: int = 253) -> str:
        """
        Generate a 29-bit CAN ID for extended frame.
        :param communication_type: Communication type (decimal)
        :param motor_can_id: Motor CAN ID
        :param host_id: Host ID (default 253)
        :return: Hex string for extended CAN frame
        """
        motor_can_id_bin = (
            f"{communication_type:08b}"  # communication_type, 8 bits
            + "00000000"                 # reserved, 8 bits
            + f"{host_id:08b}"           # host_id, 8 bits
            + f"{motor_can_id:08b}"      # motor_can_id, 8 bits
            + "100"                      # 3 bits
        )
        motor_can_id_int = int(motor_can_id_bin, 2)
        hex_str = f"{motor_can_id_int:08X}"
        return ' '.join([hex_str[i:i+2] for i in range(0, len(hex_str), 2)])

    @staticmethod
    def _analyze_raw(raw_data: str) -> list:
        """
        Parse response frames of communication type 0.
        :param raw_data: Raw hex string from CAN response.
        :return: List of (motor_can_id, mcu_id) tuples.
        """
        raw_data = raw_data[6:-6].split(" 0d 0a 41 54 ")
        message = []
        for data in raw_data:
            motor_can_id_str = ''.join(f'{byte:08b}' for byte in bytes.fromhex(data[0:11]))[:29]
            motor_can_id_int = int(motor_can_id_str, 2)
            motor_can_id_hex = f"{motor_can_id_int:08X}"
            motor_can_id = int(motor_can_id_hex[4:6], 16)
            raw_bytes = bytes.fromhex(data[14:])
            parsed_value = int.from_bytes(raw_bytes, byteorder='little')
            mcu_id = hex(parsed_value)[2:]
            message.append((motor_can_id, mcu_id))
        return message

    # endregion

    def _open_serial_port(self):
        # Open the serial port and send AT command
        try:
            self.serial_port = serial.Serial(self.port, self.baud_rate, timeout=self.timeout)
            at_command_hex = '41 54 2b 41 54 0d 0a'
            self.send_command(self.serial_port, at_command_hex)
            time.sleep(0.1)
            if self.serial_port.in_waiting:
                response_data = self.serial_port.read(self.serial_port.in_waiting)
                if response_data != b'OK\r\n':
                    raise Exception(f"AT mode command returned an error: {response_data}")
            else:
                raise Exception("No response from AT mode command")
        except SerialException as e:
            raise e
        except Exception as e:
            raise e

    def close_serial_port(self):
        # Close the serial port
        if self.serial_port and self.serial_port.isOpen():
            try:
                self.serial_port.close()
            except Exception as e:
                raise e

    def _test_connection_and_discover_motors(self):
        # Test connection and discover available motors
        self._serial_rx_buffer.clear()
        for motor_can_id in range(0, 128):
            can_payload_hex = f'{self._generate_can_id_and_com_type(CMD_IDENTIFY, motor_can_id)} 01 00'
            at_command_hex = self._build_at_command_hex(can_payload_hex)
            self.send_command(self.serial_port, at_command_hex)
        time.sleep(1)
        if self.serial_port.in_waiting:
            response_data = self.serial_port.read(self.serial_port.in_waiting)
            response_hex_string = response_data.hex(' ')
            print(f"Received CAN data: {response_hex_string}")  # Print received CAN data
            discovered_motors = self._analyze_raw(response_hex_string)
            if not discovered_motors:
                raise Exception("No available motors found")
            for motor_can_id, mcu_id in discovered_motors:
                self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        else:
            raise Exception("Please check device connection, no available motors found")

    def _float_to_uint16_hex(self, value: float, min_value: float, max_value: float) -> str:
        # Convert a float value to a 16-bit unsigned integer in hexadecimal format
        if not (min_value <= value <= max_value):
            value = max(min_value, min(value, max_value))
        scale = 65535 / (max_value - min_value)
        integer_value = int((value - min_value) * scale)
        hex_code = format(integer_value, '04x')
        return hex_code

    def _float_to_uint16_hex_kp(self, kp_value: float) -> str:
        return self._float_to_uint16_hex(kp_value, KP_MIN, KP_MAX)

    def _float_to_uint16_hex_kd(self, kd_value: float) -> str:
        return self._float_to_uint16_hex(kd_value, KD_MIN, KD_MAX)

    def _float_to_uint16_hex_pos(self, position_rad: float) -> str:
        return self._float_to_uint16_hex(position_rad, P_MIN, P_MAX)

    def _float_to_uint16_hex_vel(self, velocity_rad_s: float) -> str:
        return self._float_to_uint16_hex(velocity_rad_s, V_MIN, V_MAX)

    def _map_can_id_to_hex_identifier(self, motor_can_id: int) -> str:
        if motor_can_id < 0:
            return "Invalid CAN ID"
        hex_value = 8 * motor_can_id - 764
        clamped_hex_value = max(0, min(hex_value, 255))
        hex_code = format(clamped_hex_value, '02X')
        return hex_code

    def _generate_can_id_and_comm_hex(self, communication_type: int, motor_can_id: int) -> str:
        id_comm_bytes = self._generate_can_id_and_com_type(communication_type, motor_can_id)
        return id_comm_bytes

    def _build_at_command_hex(self, can_payload_hex: str) -> str:
        return f'41 54 {can_payload_hex} 0d 0a'

    def _generate_identify_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_IDENTIFY, motor_can_id)
        data_length = '01'
        data = '00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_enable_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_ENABLE, motor_can_id)
        data_length = '08'
        data = '00 00 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_disable_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_DISABLE, motor_can_id)
        data_length = '08'
        data = '00 00 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_set_zero_position_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_SETZERO, motor_can_id)
        data_length = '01'
        data = '01'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_motion_mix_payload_hex(self, motor_can_id: int, t_ref: float, p_ref: float, v_ref: float, Kp: float, Kd: float) -> str:
        hex_t_ref_u16 = self._float_to_uint16_hex_pos(t_ref)
        hex_p_ref_u16 = self._float_to_uint16_hex_pos(p_ref)
        hex_v_ref_u16 = self._float_to_uint16_hex_vel(v_ref)
        hex_kp_u16 = self._float_to_uint16_hex_kp(Kp)
        hex_kd_u16 = self._float_to_uint16_hex_kd(Kd)
        payload_data_hex = f'{hex_p_ref_u16[:2]} {hex_p_ref_u16[2:]} {hex_v_ref_u16[:2]} {hex_v_ref_u16[2:]} {hex_kp_u16[:2]} {hex_kp_u16[2:]} {hex_kd_u16[:2]} {hex_kd_u16[2:]}'
        can_id_hex_identifier = self._map_can_id_to_hex_identifier(motor_can_id)
        can_id_part = f'0b ff fb {can_id_hex_identifier}'
        data_length = '08'
        return f'{can_id_part} {data_length} {payload_data_hex}'

    def _generate_pwrite_payload_hex(self, motor_can_id: int, parameter_index: int, value: float) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_PWRITE, motor_can_id)
        data_length = '08'
        index_hex = format(parameter_index, '04x')
        index_part = f'{index_hex[:2]} {index_hex[2:]}'
        value_hex = self.trans_to_4bit_float(value)
        payload_data_hex = f'{index_part} 00 00 {value_hex}'
        return f'{can_id_comm_part} {data_length} {payload_data_hex}'

    def enable_motor(self, motor_can_id: int):
        can_payload_hex = self._generate_enable_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self._read_and_print_can_data()  # Read and print returned CAN data

    def disable_motor(self, motor_can_id: int):
        can_payload_hex = self._generate_disable_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self._read_and_print_can_data()  # Read and print returned CAN data

    def set_zero_position(self, motor_can_id: int):
        can_payload_hex = self._generate_set_zero_position_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self._read_and_print_can_data()  # Read and print returned CAN data

    def set_motion_target(self, motor_can_id: int, target_angle_rad: float, target_velocity_rad_s: float, Kp: float, Kd: float):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.MOTION:
            can_payload_mode_switch = self._generate_pwrite_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE,
                value=0.0
            )
        self.enable_motor(motor_can_id)
        can_payload_hex = self._generate_motion_mix_payload_hex(
            motor_can_id,
            t_ref=0.0,
            p_ref=target_angle_rad,
            v_ref=target_velocity_rad_s,
            Kp=Kp,
            Kd=Kd
        )
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        self._last_command_time = time.time()

    def set_speed_target(self, motor_can_id: int, target_speed_rad_s: float, current_limit_a: float = 23.0):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.SPEED:
            can_payload_mode_switch = self._generate_pwrite_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE,
                value=2.0
            )
            at_command_mode_switch_hex = self._build_at_command_hex(can_payload_mode_switch)
            self.send_command(self.serial_port, at_command_mode_switch_hex, lock=self.serial_lock)
            self.current_motor_motion_type[motor_can_id] = MotionType.SPEED
        self.enable_motor(motor_can_id)
        can_payload_current_limit = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_CURLT,
            value=current_limit_a
        )
        at_command_current_limit_hex = self._build_at_command_hex(can_payload_current_limit)
        self.send_command(self.serial_port, at_command_current_limit_hex, lock=self.serial_lock)
        can_payload_speed = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_VEC,
            value=target_speed_rad_s
        )
        at_command_speed_hex = self._build_at_command_hex(can_payload_speed)
        self.send_command(self.serial_port, at_command_speed_hex, lock=self.serial_lock)

    def set_position_target(self, motor_can_id: int, target_position_rad: float, speed_limit_rad_s: float = 1.0):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.POSITION:
            can_payload_mode_switch = self._generate_pwrite_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE,
                value=1.0
            )
            at_command_mode_switch_hex = self._build_at_command_hex(can_payload_mode_switch)
            self.send_command(self.serial_port, at_command_mode_switch_hex, lock=self.serial_lock)
            self.current_motor_motion_type[motor_can_id] = MotionType.POSITION
        self.enable_motor(motor_can_id)
        can_payload_speed_limit = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_VECLT,
            value=speed_limit_rad_s
        )
        at_command_speed_limit_hex = self._build_at_command_hex(can_payload_speed_limit)
        self.send_command(self.serial_port, at_command_speed_limit_hex, lock=self.serial_lock)
        can_payload_position = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_POS,
            value=target_position_rad
        )
        at_command_position_hex = self._build_at_command_hex(can_payload_position)
        self.send_command(self.serial_port, at_command_position_hex, lock=self.serial_lock)

    def hex_identifier_to_can_id(self, hex_code: int) -> int:
        # Convert hex identifier back to decimal CAN ID
        return (hex_code + 764) // 8

    def _read_and_print_can_data(self):
        # Read CAN data from serial port, decode, and store by CAN ID
        if self.serial_port.in_waiting:
            response_data = self.serial_port.read(self.serial_port.in_waiting)
            buffer = bytearray(response_data)
            idx = 0
            while idx < len(buffer):
                if idx + 1 < len(buffer) and buffer[idx] == 0x41 and buffer[idx+1] == 0x54:
                    end_idx = buffer.find(b'\x0d\x0a', idx)
                    if end_idx != -1:
                        frame = buffer[idx:end_idx+2]
                        if len(frame) >= 15:
                            # Parse 29-bit CAN ID (4 bytes), Bit8~Bit15 is the motor CAN ID
                            # Assume frame[2:6] is CAN ID (4 bytes), so motor CAN ID is frame[4]
                            hex_can_id = frame[4]
                            can_id = self.hex_identifier_to_can_id(hex_can_id)
                            data = frame[7:15]
                            if len(data) == 8:
                                angle_raw = int.from_bytes(data[0:2], byteorder='big', signed=False)
                                speed_raw = int.from_bytes(data[2:4], byteorder='big', signed=False)
                                torque_raw = int.from_bytes(data[4:6], byteorder='big', signed=False)
                                temp_raw = int.from_bytes(data[6:8], byteorder='big', signed=False)
                                angle = (angle_raw / 65535) * (8 * np.pi) - 4 * np.pi
                                speed = (speed_raw / 65535) * 60 - 30
                                torque = (torque_raw / 65535) * 24 - 12
                                temp = temp_raw / 10
                                if logging.getLogger().isEnabledFor(logging.DEBUG):
                                    logging.info(f"[SENSOR][CANID={can_id}] Angle: {angle:.3f} rad, Speed: {speed:.3f} rad/s, Torque: {torque:.3f} Nm, Temp: {temp:.1f} ℃")
                                # Store by CAN ID
                                if can_id not in self.sensor_angle_log:
                                    self.sensor_angle_log[can_id] = []
                                    self.sensor_speed_log[can_id] = []
                                    self.sensor_time_log[can_id] = []
                                self.sensor_angle_log[can_id].append(angle)
                                self.sensor_speed_log[can_id].append(speed)
                                self.sensor_time_log[can_id].append(time.time())
                        idx = end_idx + 2
                    else:
                        break
                else:
                    idx += 1

# endregion

# region: Example Usage and Threaded Motor Control
# ┌───────────────────────────────────────────────┐
# │ This region contains the multi-threaded motor │
# │ control logic with a sign wave and two step   │
# │ response, main function, and plotting/saving  │
# │ for each motor.                               │
# └───────────────────────────────────────────────┘
def motor_task(motor_controller, motor_id, direction, amplitude_rad, angular_frequency_rad_s, duration_sec, timestep_sec, Kp_gain, Kd_gain, log_buffer):
    start_time = time.time()
    elapsed_time = 0.0
    # Sine wave phase
    logging.info(f"Motor {motor_id}: Applying sine wave signal...")
    while elapsed_time < duration_sec:
        current_time = time.time()
        elapsed_time = current_time - start_time
        target_velocity_rad_s = - direction * amplitude_rad * angular_frequency_rad_s * np.sin(angular_frequency_rad_s * elapsed_time)
        target_angle_rad = direction * amplitude_rad * np.cos(angular_frequency_rad_s * elapsed_time)
        motor_controller.set_motion_target(
            motor_can_id=motor_id,
            target_angle_rad=target_angle_rad,
            target_velocity_rad_s=target_velocity_rad_s,
            Kp=Kp_gain,
            Kd=Kd_gain
        )
        # Log target values
        log_buffer['target_angle'].append(target_angle_rad)
        log_buffer['target_speed'].append(target_velocity_rad_s)
        log_buffer['time'].append(current_time)
        # Log latest sensor data (assuming a new data is received after each set_motion_target)
        if (motor_id in motor_controller.sensor_angle_log and
            motor_controller.sensor_angle_log[motor_id] and
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
        time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
        if time_to_wait > 0:
            time.sleep(time_to_wait)

    # Step signal: -3 rad relative to end position
    logging.info(f"Motor {motor_id}: Applying {direction * -3} rad step signal...")
    wave_end_pos = direction * amplitude_rad * np.cos(angular_frequency_rad_s * duration_sec)
    step_start_time = time.time()
    target_angle_rad = wave_end_pos - direction * 3.0
    target_velocity_rad_s = 0.0
    while time.time() - step_start_time < 1.0:
        current_time = time.time()
        motor_controller.set_motion_target(
            motor_can_id=motor_id,
            target_angle_rad=target_angle_rad,
            target_velocity_rad_s=target_velocity_rad_s,
            Kp=Kp_gain,
            Kd=Kd_gain
        )
        # Log target values
        log_buffer['target_angle'].append(target_angle_rad)
        log_buffer['target_speed'].append(target_velocity_rad_s)
        log_buffer['time'].append(current_time)
        # Log latest sensor data
        if (motor_id in motor_controller.sensor_angle_log and
            motor_controller.sensor_angle_log[motor_id] and
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
        time.sleep(timestep_sec)

    # Step signal: back to previous end position
    logging.info(f"Motor {motor_id}: Applying {-direction * -3} rad step signal to original pos...")
    step_start_time = time.time()
    target_angle_rad = wave_end_pos
    target_velocity_rad_s = 0.0
    while time.time() - step_start_time < 1.0:
        current_time = time.time()
        motor_controller.set_motion_target(
            motor_can_id=motor_id,
            target_angle_rad=target_angle_rad,
            target_velocity_rad_s=target_velocity_rad_s,
            Kp=Kp_gain,
            Kd=Kd_gain
        )
        # Log target values
        log_buffer['target_angle'].append(target_angle_rad)
        log_buffer['target_speed'].append(target_velocity_rad_s)
        log_buffer['time'].append(current_time)
        # Log latest sensor data
        if (motor_id in motor_controller.sensor_angle_log and
            motor_controller.sensor_angle_log[motor_id] and
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
        time.sleep(timestep_sec)

    # Stop the motor
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(0.5)
    logging.info(f"Motor {motor_id} thread finished.")

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
    serial_port_name = "COM5" # Example port name

    try:
        motor_controller = Cybergear(baud_rate=921600, port=serial_port_name)

        amplitude_rad = np.pi*2
        frequency_hz = 0.5
        duration_sec = 2.0
        timestep_sec = 0.01
        angular_frequency_rad_s = 2 * np.pi * frequency_hz
        Kp_gain = 3.0
        Kd_gain = 0.25

        log_buffers = {}
        threads = []
        
        if 101 in motor_controller.current_motor_motion_type:
            log_buffers[101] = {'target_angle': [], 'target_speed': [], 'time': [], 'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []}
            t1 = threading.Thread(target=motor_task, args=(motor_controller, 101, 1, amplitude_rad, angular_frequency_rad_s, duration_sec, timestep_sec, Kp_gain, Kd_gain, log_buffers[101]))
            threads.append(t1)
            
        if 102 in motor_controller.current_motor_motion_type:
            log_buffers[102] = {'target_angle': [], 'target_speed': [], 'time': [], 'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []}
            t2 = threading.Thread(target=motor_task, args=(motor_controller, 102, -1, amplitude_rad, angular_frequency_rad_s, duration_sec, timestep_sec, Kp_gain, Kd_gain, log_buffers[102]))
            threads.append(t2)

        for t in threads:
            t.start()
        for t in threads:
            t.join()

    except Exception as e:
        logging.error(f"An error occurred during example execution: {e}")

    finally:
        if 'motor_controller' in locals() and motor_controller.serial_port and motor_controller.serial_port.isOpen():
            logging.info("Closing serial port...")
            motor_controller.close_serial_port()
        # Plot each motor's data and exit automatically
        import matplotlib.pyplot as plt
        for motor_id, buf in log_buffers.items():
            if not buf['time'] or not buf['sensor_time']:
                continue
            t0 = min(buf['time'][0], buf['sensor_time'][0])
            t_target = [x - t0 for x in buf['time']]
            t_sensor = [x - t0 for x in buf['sensor_time']]
            plt.figure(figsize=(12, 6))
            plt.subplot(2, 1, 1)
            plt.plot(t_target, buf['target_angle'], label='Target Angle (rad)')
            plt.plot(t_sensor, buf['sensor_angle'], label='Sensor Angle (rad)')
            plt.legend()
            plt.ylabel('Angle (rad)')
            plt.title(f'Motor {motor_id} Closed-loop Angle Tracking')
            plt.subplot(2, 1, 2)
            plt.plot(t_target, buf['target_speed'], label='Target Speed (rad/s)')
            plt.plot(t_sensor, buf['sensor_speed'], label='Sensor Speed (rad/s)')
            plt.legend()
            plt.ylabel('Speed (rad/s)')
            plt.xlabel('Time (s)')
            plt.title(f'Motor {motor_id} Closed-loop Speed Tracking')
            plt.tight_layout()
            # Save plot to file instead of showing
            import os
            os.makedirs('plots', exist_ok=True)
            plt.savefig(f'plots/motor_{motor_id}_closed_loop.png')
            plt.close()
        # Program will exit automatically after saving plots
# endregion
