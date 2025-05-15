# Cybergear.py

# region: Imports and Constants
# ============================================================
#  This region contains all imports and global   
#  constants used throughout the script.         
# ============================================================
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
CMD_PREAD  = 0x11
CMD_SETID = 0x07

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

MST_CAN_ID = 0xFF
# endregion

# region: Cybergear Class and Utilities
# ============================================================
#  This region defines the Cybergear class,      
#  including all utility methods and CAN         
#  communication logic.                          
# ============================================================
class MotionType(Enum):
    MOTION = 0      # Motion control mode:  
    POSITION = 1     # Position mode:         
    SPEED = 2       # Speed mode:           
    CURRENT = 3    # Current mode:        

class Cybergear:
    def __init__(self, baud_rate: int = 921600, port: str = "auto", timeout: int = 1):
        # Initialization and serial port setup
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
        self.serial_lock = threading.Lock() 

    # region: Serial Port and Device Management
    # ============================================================
    #  Functions for opening, closing, and testing   
    #  the serial port and discovering motors.       
    # ============================================================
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
            response_hex_string = response_data.hex(' ')  # Print received CAN data
            discovered_motors = self._analyze_raw(response_hex_string)
            if not discovered_motors:
                raise Exception("No available motors found")
            for motor_can_id, mcu_id in discovered_motors:
                self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        else:
            raise Exception("Please check device connection, no available motors found")

    # endregion

    # region: CAN ID and Command Generation
    # ============================================================
    #  Functions for generating CAN IDs, building    
    #  AT commands, and encoding/decoding protocol.  
    # ============================================================
    @staticmethod
    def _generate_can_id_and_com_type(communication_type: int, motor_can_id: int, target_can_id: int = 0, host_id: int = 253) -> str:
        """
        Generate a 29-bit CAN ID for extended frame.
        :param communication_type: Communication type (decimal)
        :param motor_can_id: Motor CAN ID
        :param host_id: Host ID (default 253)
        :return: Hex string for extended CAN frame
        """
        motor_can_id_bin = (
            f"{communication_type:08b}"  # communication_type, 8 bits
            + f"{target_can_id:08b}"     # target_can_id, 8 bits
            + f"{host_id:08b}"           # host_id, 8 bits
            + f"{motor_can_id:08b}"      # motor_can_id, 8 bits
            + "100"                      # 3 bits
        )
        # print(f"withX:{communication_type:X}, with 8b:{communication_type:08b}")
        motor_can_id_int = int(motor_can_id_bin, 2)
        hex_str = f"{motor_can_id_int:08X}"
        return ' '.join([hex_str[i:i+2] for i in range(0, len(hex_str), 2)])

    def _generate_can_id_and_comm_hex(self, communication_type: int, motor_can_id: int, target_can_id: int) -> str:
        id_comm_bytes = self._generate_can_id_and_com_type(communication_type, motor_can_id, target_can_id)
        return id_comm_bytes

    def _build_at_command_hex(self, can_payload_hex: str) -> str:
        return f'41 54 {can_payload_hex} 0d 0a'

    # For both sending and receiving, the CAN ID is represented as a SINGLE byte in hex string.
    def _map_can_id_to_hex_identifier(self, motor_can_id: int) -> str:
        if motor_can_id < 0:
            return "Invalid CAN ID"
        hex_value = 8 * motor_can_id - 764
        clamped_hex_value = max(0, min(hex_value, 255))
        hex_code = format(clamped_hex_value, '02X')
        return hex_code
    
    def _map_hex_identifier_to_can_id(self, hex_value: int) -> int:
        can_id = (hex_value + 764) // 8
        return can_id

    # endregion

    # region: Data Conversion Utilities
    # ============================================================
    #  Functions for converting float values to      
    #  protocol-specific hex representations.        
    # ============================================================
    @staticmethod
    def trans_to_4bit_float(float_num: float) -> str:
        """
        Convert a float to a 4-byte hex string (little-endian).
        :param float_num: Float number.
        :return: Hex string, e.g. "00 00 46 41"
        """
        byte_data = struct.pack('<f', float_num)
        return byte_data.hex(' ')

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

    # endregion

    # region: Command Payload Generation
    # ============================================================
    #  Functions for generating CAN payloads for     
    #  various motor commands.                       
    # ============================================================
    def _generate_identify_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_IDENTIFY, motor_can_id, target_can_id=0)
        data_length = '01'
        data = '00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_enable_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_ENABLE, motor_can_id, target_can_id=0)
        data_length = '08'
        data = '00 00 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_disable_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_DISABLE, motor_can_id, target_can_id=0)
        data_length = '08'
        data = '00 00 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'

    def _generate_set_zero_position_payload_hex(self, motor_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_SETZERO, motor_can_id, target_can_id=0)
        data_length = '08'
        data = '01 01 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'
    
    def _generate_set_canid_payload_hex(self, motor_can_id: int, target_can_id: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_SETID, motor_can_id, target_can_id)
        data_length = '08'
        data = '00 00 00 00 00 00 00 00'
        return f'{can_id_comm_part} {data_length} {data}'
    
    def _generate_pread_payload_hex(self, motor_can_id: int, parameter_index: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_PREAD, motor_can_id, target_can_id=0)
        data_length = '08'
        index_hex = format(parameter_index, '04x')
        index_part = f'{index_hex[:2]} {index_hex[2:]}'
        payload_data_hex = f'{index_part} 00 00 00'  
        return f'{can_id_comm_part} {data_length} {payload_data_hex}'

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
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_PWRITE, motor_can_id, target_can_id=0)
        data_length = '08'
        index_hex = format(parameter_index, '04x')
        index_part = f'{index_hex[:2]} {index_hex[2:]}'
        value_hex = self.trans_to_4bit_float(value)
        payload_data_hex = f'{index_part} 00 00 {value_hex}'
        return f'{can_id_comm_part} {data_length} {payload_data_hex}'
    
    def _generate_speed_mode_payload_hex(self, motor_can_id: int, parameter_index: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_PWRITE, motor_can_id, target_can_id=0)
        data_length = '08'
        index_hex = format(parameter_index, '04x')
        index_part = f'{index_hex[:2]} {index_hex[2:]}'
        value_hex = '02 00 00 00'  # Fixed value for speed mode
        payload_data_hex = f'{index_part} 00 00 {value_hex}'
        return f'{can_id_comm_part} {data_length} {payload_data_hex}'
    
    def _generate_position_mode_payload_hex(self, motor_can_id: int, parameter_index: int) -> str:
        can_id_comm_part = self._generate_can_id_and_comm_hex(CMD_PWRITE, motor_can_id, target_can_id=0)
        data_length = '08'
        index_hex = format(parameter_index, '04x')
        index_part = f'{index_hex[:2]} {index_hex[2:]}'
        value_hex = '01 00 00 00'  # Fixed value for position mode
        payload_data_hex = f'{index_part} 00 00 {value_hex}'
        return f'{can_id_comm_part} {data_length} {payload_data_hex}'

    # endregion

    # region: Command Sending and Protocol
    # ============================================================
    #  Functions for sending commands to the serial  
    #  port and parsing protocol responses.          
    # ============================================================
    def send_command(self, ser, hex_data, lock=None, log_command=True):
        """
        Send a hex string command to the serial port.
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
        if log_command:
            logging.debug(f"[COMMAND][SEND] {hex_data}")
        

    @staticmethod
    def _analyze_raw(raw_data: str) -> list:
        """
        Parse response frames of communication type 0.
        :param raw_data: Raw hex string from CAN response.
        :return: List of (motor_can_id, mcu_id) tuples.
        """
        # Remove header and tail, split by frame
        raw_data = raw_data[6:-6].split(" 0d 0a 41 54 ")
        message = []
        for data in raw_data:
            if len(data) < 11:
                continue
            # Get CAN ID
            motor_can_id_str = ''.join(f'{byte:08b}' for byte in bytes.fromhex(data[0:11]))[:29]
            motor_can_id_int = int(motor_can_id_str, 2)
            motor_can_id_hex = f"{motor_can_id_int:08X}"
            motor_can_id = int(motor_can_id_hex[4:6], 16)
            # MCU ID (little endian)
            raw_bytes = bytes.fromhex(data[14:])
            parsed_value = int.from_bytes(raw_bytes, byteorder='little')
            mcu_id = hex(parsed_value)[2:]
            message.append((motor_can_id, mcu_id))
        return message
    
    # endregion

    # region: Motor Control APIs
    # ============================================================
    #  High-level APIs for enabling, disabling,      
    #  zeroing, and setting targets for motors.      
    # ============================================================
    def enable_motor(self, motor_can_id: int):
        can_payload_hex = self._generate_enable_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self._read_and_print_can_data()  # Read and print returned CAN data

    def disable_motor(self, motor_can_id: int):
        can_payload_hex = self._generate_disable_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self._read_and_print_can_data()

    def set_zero_position(self, motor_can_id: int):
        can_payload_hex = self._generate_set_zero_position_payload_hex(motor_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        logging.debug(f"Set zero position command: {at_command_hex}")
        self._read_and_print_can_data()  # Read and print returned CAN data

    def set_can_id(self, motor_can_id: int, target_can_id: int):
        can_payload_hex = self._generate_set_canid_payload_hex(motor_can_id, target_can_id)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        logging.debug(f"Set CAN ID command: {at_command_hex}")
        self._read_and_print_can_data()

    def read_mechPos(self, motor_can_id: int):
        can_payload_hex = self._generate_pread_payload_hex(motor_can_id, INDEX_MECH_POS)
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        logging.debug(f"Read single parameter command: {at_command_hex}")
        # Read and print returned CAN data
        self._read_and_print_can_data()

    def set_motion_target(self, motor_can_id: int, target_angle_rad: float, target_velocity_rad_s: float, Kp: float, Kd: float):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.MOTION:
            can_payload_mode_switch = self._generate_pwrite_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE,
                value=0.0
            )
            at_command_mode_switch_hex = self._build_at_command_hex(can_payload_mode_switch)
            self.send_command(self.serial_port, at_command_mode_switch_hex, lock=self.serial_lock)
            self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        can_payload_hex = self._generate_motion_mix_payload_hex(
            motor_can_id,
            t_ref=0.0,
            p_ref=target_angle_rad,
            v_ref=target_velocity_rad_s,
            Kp=Kp,
            Kd=Kd
        )
        at_command_hex = self._build_at_command_hex(can_payload_hex)
        logging.debug(f"Motion target for ID: {motor_can_id} position: {target_angle_rad}, speed: {target_velocity_rad_s}, Kp: {Kp}, Kd: {Kd}")
        self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
        self.current_motor_motion_type[motor_can_id] = MotionType.MOTION
        self._last_command_time = time.time()
        # Read and print returned CAN data
        self._read_and_print_can_data()

    def set_speed_target(self, motor_can_id: int, target_speed_rad_s: float, current_limit_a: float = 23.0):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.SPEED:
            logging.info(f"Motor {motor_can_id} not in speed mode yet")
            can_payload_mode_switch = self._generate_speed_mode_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE
            )
            at_command_mode_switch_hex = self._build_at_command_hex(can_payload_mode_switch)
            self.send_command(self.serial_port, at_command_mode_switch_hex, lock=self.serial_lock)
            logging.info(f"Motor {motor_can_id} switched to speed mode")
            self.current_motor_motion_type[motor_can_id] = MotionType.SPEED
            self.enable_motor(motor_can_id)

        # print(f"Motor {motor_can_id} in speed mode")
        can_payload_current_limit = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_CURLT,
            value=current_limit_a
        )
        at_command_current_limit_hex = self._build_at_command_hex(can_payload_current_limit)
        # print(f"Current command: {at_command_current_limit_hex}")
        self.send_command(self.serial_port, at_command_current_limit_hex, lock=self.serial_lock)
        can_payload_speed = self._generate_pwrite_payload_hex(
            motor_can_id,
            parameter_index=INDEX_VEC,
            value=target_speed_rad_s
        )
        at_command_speed_hex = self._build_at_command_hex(can_payload_speed)
        # print(f"Speed command: {at_command_speed_hex}")
        self.send_command(self.serial_port, at_command_speed_hex, lock=self.serial_lock)
        # Read and print returned CAN data
        self._read_and_print_can_data()
        
    def set_position_target(self, motor_can_id: int, target_position_rad: float, speed_limit_rad_s: float = 1.0):
        if self.current_motor_motion_type.get(motor_can_id) != MotionType.POSITION:
            can_payload_mode_switch = self._generate_position_mode_payload_hex(
                motor_can_id,
                parameter_index=INDEX_MODE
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
        # Read and print returned CAN data
        self._read_and_print_can_data()

    # endregion

    # region: CAN Data Reading and Logging
    # ============================================================
    #  Functions for reading CAN data from serial    
    #  port and logging sensor feedback by CAN ID.   
    # ============================================================
    def _read_and_print_can_data(self):
        """
        Read CAN data from serial port, decode, and store by CAN ID.
        NOTE: This function didnt use the hex2can_id function because
        the turnable motor have an odd CAN ID of 1, that cannot be expressed
        in 8 bits with the standard hex2can_id function. It can cause bugs
        """

        if self.serial_port.in_waiting:
            response_data = self.serial_port.read(self.serial_port.in_waiting)
            logging.debug(f"[COMMAND][RECV RAW] {response_data.hex(' ')}")  # DEBUG: log received raw hex
            buffer = bytearray(response_data)
            idx = 0
            while idx < len(buffer):
                if idx + 1 < len(buffer) and buffer[idx] == 0x41 and buffer[idx+1] == 0x54:
                    end_idx = buffer.find(b'\x0d\x0a', idx)
                    if end_idx != -1:
                        frame = buffer[idx:end_idx+2]
                        if len(frame) >= 15:
                            # Parse 29-bit CAN ID (4 bytes), Bit8~Bit15 is the motor CAN ID
                            can_id_bytes = frame[3:5]  # get first 2 bytes as CANID
                            can_id_hex = int.from_bytes(can_id_bytes, byteorder='big', signed=False) # get the canid as int
                            can_id = can_id_hex // 8
                            data = frame[7:15]

                            if len(data) == 8:
                                # Check the third byte of the frame (buffer[2])
                                # If the third byte is 14, 10
                                if len(frame) > 2 and (frame[2] == 0x14 or frame[2] == 0x10):
                                    # Extract data from the frame
                                    angle_raw = int.from_bytes(data[0:2], byteorder='big', signed=False)
                                    speed_raw = int.from_bytes(data[2:4], byteorder='big', signed=False)
                                    torque_raw = int.from_bytes(data[4:6], byteorder='big', signed=False)
                                    temp_raw = int.from_bytes(data[6:8], byteorder='big', signed=False)

                                    angle = (angle_raw / 65535) * (8 * np.pi) - 4 * np.pi
                                    speed = (speed_raw / 65535) * 60 - 30
                                    torque = (torque_raw / 65535) * 24 - 12
                                    temp = temp_raw / 10

                                    logging.debug(f"[SENSOR][CANID={can_id}] Angle: {angle:.3f} rad, Speed: {speed:.3f} rad/s, Torque: {torque:.3f} Nm, Temp: {temp:.1f} C")

                                    # Store by CAN ID
                                    if can_id not in self.sensor_angle_log:
                                        self.sensor_angle_log[can_id] = []
                                        self.sensor_speed_log[can_id] = []
                                        self.sensor_time_log[can_id] = []
                                    # Only store angle and speed for this case
                                    self.sensor_angle_log[can_id].append(angle)
                                    self.sensor_speed_log[can_id].append(speed)
                                    self.sensor_time_log[can_id].append(time.time())

                                elif len(frame) > 2 and frame[2] == 0x88:
                                    logging.info(f"[SENSOR][CANID={can_id}] Received 0x88 frame")
                                    # New handling for 0x88 - treat last 4 bytes of data as float
                                    if len(data) >= 4:
                                        float_bytes = data[4:8] # Get the last 4 bytes of data
                                        try:
                                            # Unpack as a single-precision float (little-endian)
                                            position_float = struct.unpack('<f', float_bytes)[0]
                                            logging.info(f"[SENSOR][CANID={can_id}] Position (Float): {position_float} rad")

                                            # Store by CAN ID (assuming position is stored in angle log)
                                            if 103 not in self.sensor_angle_log:
                                                self.sensor_angle_log[103] = []
                                                self.sensor_speed_log[103] = [] # Initialize even if not used
                                                self.sensor_time_log[103] = []
                                            self.sensor_angle_log[103].append(position_float)
                                            # You might want to store speed/torque/temp as None or 0 for this frame type
                                            self.sensor_speed_log[103].append(None) # Or 0 depending on your needs
                                            self.sensor_time_log[103].append(time.time())

                                        except struct.error as e:
                                            logging.error(f"Failed to unpack float from bytes: {float_bytes.hex(' ')} - {e}")
                                    else:
                                        logging.warning(f"Data length less than 4 bytes for 0x88 frame, cannot extract float. Data: {data.hex(' ')}")

                                else:
                                    # Handle other possible values of buffer[2] or frames shorter than 3 bytes
                                    logging.debug(f"Unknown frame type (buffer[2]): {frame[2] if len(frame) > 2 else 'N/A'}")
                                    # You might want to process or skip these frames
                                    # For now, we just log a warning

                            else:
                                logging.warning(f"Data length is not 8 bytes. Data: {data.hex(' ')}")

                        else:
                            logging.warning(f"Frame length less than 15 bytes. Frame: {frame.hex(' ')}")

                        idx = end_idx + 2
                    else:
                        # No end delimiter found, break to avoid infinite loop on partial frame
                        logging.warning("Partial frame received, no end delimiter found.")
                        break # Exit the loop
                else:
                    # Not the start of a frame, move to the next byte
                    idx += 1

    # endregion
