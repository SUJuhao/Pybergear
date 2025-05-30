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
import pandas as pd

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

# PI Controller Coefficients for Speed Control
SPEED_P_GAIN = 2.0  # Proportional gain for speed control
SPEED_I_GAIN = 0.1  # Integral gain for speed control
POSITION_P_GAIN = 1.0  # Proportional gain for position control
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
    def send_command(self, ser, hex_data, lock=None, log_command=True, max_retries=3):
        """
        Send a hex string command to the serial port with retry mechanism.
        """
        for attempt in range(max_retries):
            try:
                if lock:
                    with lock:
                        if not ser.isOpen():
                            ser.open()
                        ser.write(bytes.fromhex(hex_data))
                        ser.flush()  # Ensure data is actually sent
                else:
                    if not ser.isOpen():
                        ser.open()
                    ser.write(bytes.fromhex(hex_data))
                    ser.flush()  # Ensure data is actually sent
                
                if log_command:
                    logging.debug(f"[COMMAND][SEND][Attempt {attempt+1}] {hex_data}")
                return True  # Success
                
            except SerialException as e:
                logging.error(f"Send error (attempt {attempt+1}/{max_retries}): {e}")
                try:
                    if ser.isOpen():
                        ser.close()
                    time.sleep(0.1)  # Wait before retry
                    ser.open()
                    time.sleep(0.1)  # Wait for port to stabilize
                except Exception as recovery_error:
                    logging.error(f"Serial port recovery failed: {recovery_error}")
                    
                if attempt == max_retries - 1:
                    logging.critical(f"Failed to send command after {max_retries} attempts. Motor safety risk!")
                    raise SerialException(f"Command send failed after {max_retries} attempts: {e}")
            except Exception as e:
                logging.error(f"Unexpected error in send_command: {e}")
                if attempt == max_retries - 1:
                    raise
        
        return False  # All retries failed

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
        """Enable motor with error handling"""
        try:
            can_payload_hex = self._generate_enable_payload_hex(motor_can_id)
            at_command_hex = self._build_at_command_hex(can_payload_hex)
            success = self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
            if success:
                self._read_and_print_can_data()  # Read and print returned CAN data
            return success
        except Exception as e:
            logging.error(f"Exception in enable_motor for motor {motor_can_id}: {e}")
            return False

    def disable_motor(self, motor_can_id: int):
        """Disable motor with error handling"""
        try:
            can_payload_hex = self._generate_disable_payload_hex(motor_can_id)
            at_command_hex = self._build_at_command_hex(can_payload_hex)
            success = self.send_command(self.serial_port, at_command_hex, lock=self.serial_lock)
            if success:
                self._read_and_print_can_data()
            return success
        except Exception as e:
            logging.error(f"Exception in disable_motor for motor {motor_can_id}: {e}")
            return False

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
        """
        Set speed target with improved error handling and command optimization.
        """
        try:
            # Only switch to speed mode if not already in speed mode
            if self.current_motor_motion_type.get(motor_can_id) != MotionType.SPEED:
                logging.info(f"Motor {motor_can_id} not in speed mode yet")
                can_payload_mode_switch = self._generate_speed_mode_payload_hex(
                    motor_can_id,
                    parameter_index=INDEX_MODE
                )
                at_command_mode_switch_hex = self._build_at_command_hex(can_payload_mode_switch)
                success = self.send_command(self.serial_port, at_command_mode_switch_hex, lock=self.serial_lock)
                if not success:
                    logging.error(f"Failed to switch motor {motor_can_id} to speed mode")
                    return False
                    
                logging.info(f"Motor {motor_can_id} switched to speed mode")
                self.current_motor_motion_type[motor_can_id] = MotionType.SPEED
                
                # Enable motor only when first switching to speed mode
                success = self.enable_motor(motor_can_id)
                if not success:
                    logging.error(f"Failed to enable motor {motor_can_id}")
                    return False

            # Set current limit (only send if different from last sent value)
            # This optimization reduces unnecessary commands
            current_limit_key = f"current_limit_{motor_can_id}"
            if not hasattr(self, '_last_commands'):
                self._last_commands = {}
                
            if current_limit_key not in self._last_commands or self._last_commands[current_limit_key] != current_limit_a:
                can_payload_current_limit = self._generate_pwrite_payload_hex(
                    motor_can_id,
                    parameter_index=INDEX_CURLT,
                    value=current_limit_a
                )
                at_command_current_limit_hex = self._build_at_command_hex(can_payload_current_limit)
                success = self.send_command(self.serial_port, at_command_current_limit_hex, lock=self.serial_lock)
                if not success:
                    logging.error(f"Failed to set current limit for motor {motor_can_id}")
                    return False
                self._last_commands[current_limit_key] = current_limit_a

            # Send speed command
            can_payload_speed = self._generate_pwrite_payload_hex(
                motor_can_id,
                parameter_index=INDEX_VEC,
                value=target_speed_rad_s
            )
            at_command_speed_hex = self._build_at_command_hex(can_payload_speed)
            success = self.send_command(self.serial_port, at_command_speed_hex, lock=self.serial_lock)
            if not success:
                logging.error(f"Failed to set speed for motor {motor_can_id}")
                return False
                
            # Read response with timeout to verify command was received
            self._read_and_print_can_data(timeout_ms=50)  # Reduced timeout for faster response
            
            # Update last command time for watchdog
            self._last_command_time = time.time()
            
            return True
            
        except Exception as e:
            logging.error(f"Exception in set_speed_target for motor {motor_can_id}: {e}")
            return False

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
    def _read_and_print_can_data(self, timeout_ms=100):
        """
        Read CAN data from serial port, decode, and store by CAN ID.
        Uses proper locking to prevent race conditions with send operations.
        NOTE: This function didnt use the hex2can_id function because
        the turnable motor have an odd CAN ID of 1, that cannot be expressed
        in 8 bits with the standard hex2can_id function. It can cause bugs
        """
        try:
            with self.serial_lock:
                if not self.serial_port.isOpen():
                    logging.warning("Serial port is not open, cannot read CAN data")
                    return

                # Wait for data with timeout to prevent blocking
                start_time = time.time()
                while not self.serial_port.in_waiting and (time.time() - start_time) * 1000 < timeout_ms:
                    time.sleep(0.001)  # 1ms sleep to avoid busy waiting

                if not self.serial_port.in_waiting:
                    return  # No data available within timeout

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
                        
        except Exception as e:
            logging.error(f"Error in _read_and_print_can_data: {e}")

    # endregion

class MotorTask:
    # region Used tasks for traj tracking
    def load_and_validate_trajectory(
        csv_file_path, 
        motor_traj_num, 
        expected_ctrl_frequency_hz):
        """
        Load and validate trajectory data, returning parameters needed for task execution.
        
        Args:
            csv_file_path: Path to CSV file containing trajectory data
            motor_traj_num: Motor trajectory number identifier
            expected_ctrl_frequency_hz: Expected control frequency
            
        Returns:
            Tuple (df_motor_state, traj_duration, actual_timestep_sec) or None if error
        """
        try:
            # Load CSV data
            df_motor_state = pd.read_csv(csv_file_path)
            pos_col = f'motor_pos_{motor_traj_num}'
            vel_col = f'motor_vel_{motor_traj_num}'

            # Validate required columns exist
            if 'time' not in df_motor_state.columns or \
            pos_col not in df_motor_state.columns or \
            vel_col not in df_motor_state.columns:
                logging.error(f"CSV file {csv_file_path} must contain 'time', '{pos_col}' and '{vel_col}' columns for motor trajectory {motor_traj_num}.")
                return None

            # Get trajectory duration
            traj_duration = df_motor_state['time'].iloc[-1] - df_motor_state['time'].iloc[0]
            if traj_duration <= 0:
                logging.error("Invalid trajectory duration in CSV.")
                return None

            # Calculate original sampling frequency
            original_time_points = df_motor_state['time'].values
            original_timesteps = np.diff(original_time_points)
            if not np.allclose(original_timesteps, original_timesteps[0]):
                logging.warning("Non-uniform timesteps in CSV may affect timing precision.")
            original_timestep_sec = np.mean(original_timesteps)
            original_frequency_hz = 1.0 / original_timestep_sec if original_timestep_sec > 0 else 0

            if original_frequency_hz == 0:
                logging.error("Unable to determine valid original frequency from CSV data.")
                return None

            # Calculate actual control loop timestep
            if expected_ctrl_frequency_hz <= 0:
                logging.error("Expected frequency must be positive.")
                return None
                
            actual_timestep_sec = 1.0 / expected_ctrl_frequency_hz

            # Log frequency information
            logging.debug(f"Original CSV frequency: {original_frequency_hz:.2f} Hz")
            logging.debug(f"Expected control frequency: {expected_ctrl_frequency_hz:.2f} Hz")

            # Check frequency relationships
            if expected_ctrl_frequency_hz > original_frequency_hz:
                logging.warning(f"Control frequency ({expected_ctrl_frequency_hz:.2f} Hz) is higher than CSV original frequency ({original_frequency_hz:.2f} Hz). This is upsampling and may be inaccurate without interpolation.")
            elif expected_ctrl_frequency_hz < original_frequency_hz:
                logging.debug(f"Control frequency ({expected_ctrl_frequency_hz:.2f} Hz) is lower than CSV original frequency ({original_frequency_hz:.2f} Hz). Downsampling will be applied.")

            return df_motor_state, traj_duration, actual_timestep_sec

        except FileNotFoundError:
            logging.error(f"CSV file not found: {csv_file_path}")
            return None
        except Exception as e:
            logging.error(f"Error reading CSV file {csv_file_path}: {e}")
            return None

    def motor_task_for_motion_traj(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        csv_file_path,         # str, path to the CSV file containing motor state data
        motor_traj_num,        # int, 1, 2, or 3, specifies which motor trajectory column to use
        scaling_factor,        # float, factor to scale position and velocity references
                            # ============================================================      
                            # NOTE: This is a naive method to scale the trajectory like gear ratio.
                            # NOTE: When the traj is not starting from 0, the scaling factor will also
                            # NOTE: add scaling to the offset.
                            # ============================================================
        expected_ctrl_frequency_hz,   # float, the desired actual control loop frequency (Hz), need to be smaller than 20
        Kp_gain,               # float, position loop proportional gain
        Kd_gain,               # float, velocity loop proportional gain
        log_buffer             # dict, buffer for logging target and sensor data for this thread
    ):
        
        load_result = MotorTask.load_and_validate_trajectory(csv_file_path, motor_traj_num, expected_ctrl_frequency_hz)
        if load_result is None:
            return
            
        df_motor_state, traj_duration, actual_timestep_sec = load_result
        pos_col = f'motor_pos_{motor_traj_num}'
        vel_col = f'motor_vel_{motor_traj_num}'
        
        start_time = time.time()
        command_count = 0 # Counter for sent commands
        
        # Enable the motor before starting the task
        logging.debug(f"Enabling motor {motor_id}...")
        motor_controller.enable_motor(motor_can_id=motor_id)

        logging.debug(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

        # The loop controls the timing based on the desired actual frequency
        while command_count * actual_timestep_sec <= traj_duration + 1e-9: # Add epsilon for floating point comparison at the end
            # Calculate the target time offset for the current command based on desired frequency
            target_command_time_offset = command_count * actual_timestep_sec
            # Calculate the real wall-clock time when this command should ideally be sent
            target_command_real_time = start_time + target_command_time_offset

            # Calculate how long to wait to meet the desired frequency
            time_to_wait = target_command_real_time - time.time()

            if time_to_wait > 0:
                time.sleep(time_to_wait)

            # Get the actual elapsed time since the start (after waiting)
            current_elapsed_time = time.time() - start_time

            # Find the data point in the CSV closest to the current actual elapsed time
            # Use np.searchsorted for efficient lookup assuming time is sorted in CSV
            # side='left' finds the index of the first value >= current_elapsed_time
            closest_index = np.searchsorted(df_motor_state['time'], current_elapsed_time, side='left')
            # Ensure index is within bounds, especially at the very end of the trajectory
            closest_index = min(closest_index, len(df_motor_state) - 1)

            # Get target position and velocity from the closest data point
            # Apply the scaling factor
            target_angle_rad = df_motor_state[pos_col].iloc[closest_index] * scaling_factor
            target_velocity_rad_s = df_motor_state[vel_col].iloc[closest_index] * scaling_factor

            # Send motion command to motor (using position and velocity reference with gains)
            # Assuming set_motion_target takes pos, vel, Kp, Kd
            motor_controller.set_motion_target(
                motor_can_id=motor_id,
                target_angle_rad=target_angle_rad,
                target_velocity_rad_s=target_velocity_rad_s,
                Kp=Kp_gain, # Use Kp and Kd for trajectory following
                Kd=Kd_gain
            )

            # Log target values (the scaled references being sent)
            log_buffer['target_angle'].append(target_angle_rad)
            log_buffer['target_speed'].append(target_velocity_rad_s)
            log_buffer['time'].append(time.time()) # Log the actual time the command was sent

            # Log latest sensor data if available
            # Ensure sensor logs are initialized in the log_buffer
            if (motor_id in motor_controller.sensor_angle_log and
                motor_controller.sensor_angle_log[motor_id] and
                motor_id in motor_controller.sensor_speed_log and
                motor_controller.sensor_speed_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])

            # Increment command counter
            command_count += 1

        logging.info(f"Motor {motor_id}: Trajectory {motor_traj_num} from {csv_file_path} completed.")
        # Stop the motor after test
        logging.debug(f"Stopping motor {motor_id}...")
        motor_controller.disable_motor(motor_can_id=motor_id)
        time.sleep(1.0)  # Allow time for the motor to stop
        logging.debug(f"Motor {motor_id} stopped")
        time.sleep(1.0) 
        logging.info(f"Motor {motor_id} thread finished.")

    def motor_task_for_speed_traj(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        csv_file_path,         # str, path to the CSV file containing motor state data
        motor_traj_num,        # int, 1, 2, or 3, specifies which motor trajectory column to use
        scaling_factor,        # float, factor to scale position and velocity references
        expected_ctrl_frequency_hz,   # float, the desired actual control loop frequency (Hz)
        log_buffer             # dict, buffer for logging target and sensor data for this thread
    ):
        
        try:
            load_result = MotorTask.load_and_validate_trajectory(csv_file_path, motor_traj_num, expected_ctrl_frequency_hz)
            if load_result is None:
                logging.error(f"Motor {motor_id}: Failed to load trajectory, exiting task")
                return
                
            df_motor_state, traj_duration, actual_timestep_sec = load_result
            pos_col = f'motor_pos_{motor_traj_num}'
            vel_col = f'motor_vel_{motor_traj_num}'
            
            # Enable the motor before starting the task
            logging.debug(f"Enabling motor {motor_id}...")
            success = motor_controller.enable_motor(motor_can_id=motor_id)
            if not success:
                logging.error(f"Motor {motor_id}: Failed to enable, exiting task")
                return

            logging.debug(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

            start_time = time.time()
            command_count = 0 # Counter for sent commands
            
            # The loop controls the timing based on the desired actual frequency
            while command_count * actual_timestep_sec <= traj_duration + 1e-9: # Add epsilon for floating point comparison at the end
                try:
                    # Calculate the target time offset for the current command based on desired frequency
                    target_command_time_offset = command_count * actual_timestep_sec
                    # Calculate the real wall-clock time when this command should ideally be sent
                    target_command_real_time = start_time + target_command_time_offset

                    # Calculate how long to wait to meet the desired frequency
                    time_to_wait = target_command_real_time - time.time()

                    if time_to_wait > 0:
                        time.sleep(time_to_wait)

                    # Get the actual elapsed time since the start (after waiting)
                    current_elapsed_time = time.time() - start_time

                    # Find the data point in the CSV closest to the current actual elapsed time
                    # Use np.searchsorted for efficient lookup assuming time is sorted in CSV
                    # side='left' finds the index of the first value >= current_elapsed_time
                    closest_index = np.searchsorted(df_motor_state['time'], current_elapsed_time, side='left')
                    # Ensure index is within bounds, especially at the very end of the trajectory
                    closest_index = min(closest_index, len(df_motor_state) - 1)

                    # Get target position and velocity from the closest data point
                    # Apply the scaling factor
                    target_angle_rad = df_motor_state[pos_col].iloc[closest_index] * scaling_factor
                    target_velocity_rad_s = df_motor_state[vel_col].iloc[closest_index] * scaling_factor

                    # Send motion command to motor (using position and velocity reference with gains)
                    # Assuming set_motion_target takes pos, vel, Kp, Kd
                    success = motor_controller.set_speed_target(
                        motor_can_id=motor_id,
                        target_speed_rad_s=target_velocity_rad_s,
                    )
                    
                    if not success:
                        logging.warning(f"Motor {motor_id}: Failed to send speed command at step {command_count}")
                        # Continue trying instead of breaking to avoid incomplete trajectories

                    # Log target values (the scaled references being sent)
                    log_buffer['target_angle'].append(target_angle_rad)
                    log_buffer['target_speed'].append(target_velocity_rad_s)
                    log_buffer['time'].append(time.time()) # Log the actual time the command was sent

                    # Log latest sensor data if available
                    # Ensure sensor logs are initialized in the log_buffer
                    if (motor_id in motor_controller.sensor_angle_log and
                        motor_controller.sensor_angle_log[motor_id] and
                        motor_id in motor_controller.sensor_speed_log and
                        motor_controller.sensor_speed_log[motor_id] and
                        motor_id in motor_controller.sensor_time_log and
                        motor_controller.sensor_time_log[motor_id]):
                        log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                        log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                        log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])

                    # Increment command counter
                    command_count += 1
                    
                except Exception as e:
                    logging.error(f"Motor {motor_id}: Error in control loop at step {command_count}: {e}")
                    # Continue with next iteration instead of breaking
                    command_count += 1
                    
        except Exception as e:
            logging.error(f"Motor {motor_id}: Critical error in speed trajectory task: {e}")
            
        finally:
            # Always try to stop the motor, even if there were errors
            try:
                # Log the completion of the trajectory
                logging.info(f"Motor {motor_id}: Trajectory {motor_traj_num} from {csv_file_path} completed.")
                
                # Stop the motor after test
                logging.debug(f"Stopping motor {motor_id}...")
                motor_controller.disable_motor(motor_can_id=motor_id)
                time.sleep(1.0)  # Allow time for the motor to stop
                logging.debug(f"Motor {motor_id} stopped")
                time.sleep(1.0)
                logging.debug(f"Motor {motor_id} thread finished.")
            except Exception as e:
                logging.error(f"Motor {motor_id}: Error during cleanup: {e}")

    def motor_task_for_speed_pi_traj(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        csv_file_path,         # str, path to the CSV file containing motor state data
        motor_traj_num,        # int, 1, 2, or 3, specifies which motor trajectory column to use
        scaling_factor,        # float, factor to scale position and velocity references
        expected_ctrl_frequency_hz,   # float, the desired actual control loop frequency (Hz)
        log_buffer             # dict, buffer for logging target and sensor data for this thread
    ):
        """
        Threaded task for speed control using PI controller with position and speed feedback.
        Uses both position and speed references from trajectory and sensor feedback to calculate
        control input using a PI controller structure.
        """
        try:
            load_result = MotorTask.load_and_validate_trajectory(csv_file_path, motor_traj_num, expected_ctrl_frequency_hz)
            if load_result is None:
                logging.error(f"Motor {motor_id}: Failed to load trajectory, exiting task")
                return
                
            df_motor_state, traj_duration, actual_timestep_sec = load_result
            pos_col = f'motor_pos_{motor_traj_num}'
            vel_col = f'motor_vel_{motor_traj_num}'
            
            # Enable the motor before starting the task
            logging.debug(f"Enabling motor {motor_id}...")
            success = motor_controller.enable_motor(motor_can_id=motor_id)
            if not success:
                logging.error(f"Motor {motor_id}: Failed to enable, exiting task")
                return

            logging.debug(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

            start_time = time.time()
            command_count = 0
            
            # Initialize PI controller variables
            speed_error_integral = 0.0
            last_speed_error = 0.0
            last_position_error = 0.0
            
            # The loop controls the timing based on the desired actual frequency
            while command_count * actual_timestep_sec <= traj_duration + 1e-9:
                try:
                    # Calculate timing for control loop
                    target_command_time_offset = command_count * actual_timestep_sec
                    target_command_real_time = start_time + target_command_time_offset
                    time_to_wait = target_command_real_time - time.time()
                    if time_to_wait > 0:
                        time.sleep(time_to_wait)

                    current_elapsed_time = time.time() - start_time

                    # Get target position and velocity from trajectory
                    closest_index = np.searchsorted(df_motor_state['time'], current_elapsed_time, side='left')
                    closest_index = min(closest_index, len(df_motor_state) - 1)
                    target_angle_rad = df_motor_state[pos_col].iloc[closest_index] * scaling_factor
                    target_velocity_rad_s = df_motor_state[vel_col].iloc[closest_index] * scaling_factor

                    # Get current sensor readings
                    if (motor_id in motor_controller.sensor_angle_log and
                        motor_controller.sensor_angle_log[motor_id] and
                        motor_id in motor_controller.sensor_speed_log and
                        motor_controller.sensor_speed_log[motor_id]):
                        
                        current_angle = motor_controller.sensor_angle_log[motor_id][-1]
                        current_velocity = motor_controller.sensor_speed_log[motor_id][-1]
                        
                        # Calculate errors
                        position_error = target_angle_rad - current_angle
                        speed_error = target_velocity_rad_s - current_velocity
                        
                        # Update integral term (with anti-windup)
                        speed_error_integral += speed_error * actual_timestep_sec
                        # Anti-windup: limit integral term
                        speed_error_integral = np.clip(speed_error_integral, -10.0, 10.0)
                        
                        # Calculate control input using PI controller
                        # Position error contributes to speed reference
                        position_control = POSITION_P_GAIN * position_error
                        speed_control = SPEED_P_GAIN * speed_error + SPEED_I_GAIN * speed_error_integral
                        
                        # Combine position and speed control
                        final_speed_command = target_velocity_rad_s + position_control + speed_control
                        
                        # Limit the final speed command
                        final_speed_command = np.clip(final_speed_command, V_MIN, V_MAX)
                        
                        # Send speed command to motor
                        success = motor_controller.set_speed_target(
                            motor_can_id=motor_id,
                            target_speed_rad_s=final_speed_command
                        )
                        
                        if not success:
                            logging.warning(f"Motor {motor_id}: Failed to send speed command at step {command_count}")
                        
                        # Log control signals and errors
                        log_buffer['target_angle'].append(target_angle_rad)
                        log_buffer['target_speed'].append(target_velocity_rad_s)
                        log_buffer['time'].append(time.time())
                        log_buffer['position_error'].append(position_error)
                        log_buffer['speed_error'].append(speed_error)
                        log_buffer['speed_integral'].append(speed_error_integral)
                        log_buffer['final_speed_command'].append(final_speed_command)
                        
                        # Log sensor data
                        log_buffer['sensor_angle'].append(current_angle)
                        log_buffer['sensor_speed'].append(current_velocity)
                        log_buffer['sensor_time'].append(time.time())
                        
                        # Update last errors for next iteration
                        last_speed_error = speed_error
                        last_position_error = position_error
                    else:
                        logging.warning(f"Motor {motor_id}: No sensor data available at step {command_count}")
                    
                    command_count += 1
                    
                except Exception as e:
                    logging.error(f"Motor {motor_id}: Error in control loop at step {command_count}: {e}")
                    command_count += 1
                    
        except Exception as e:
            logging.error(f"Motor {motor_id}: Critical error in speed PI trajectory task: {e}")
            
        finally:
            try:
                logging.info(f"Motor {motor_id}: Trajectory {motor_traj_num} from {csv_file_path} completed.")
                logging.debug(f"Stopping motor {motor_id}...")
                motor_controller.disable_motor(motor_can_id=motor_id)
                time.sleep(1.0)
                logging.debug(f"Motor {motor_id} stopped")
                time.sleep(1.0)
                logging.debug(f"Motor {motor_id} thread finished.")
            except Exception as e:
                logging.error(f"Motor {motor_id}: Error during cleanup: {e}")

    def sensor_preading_task(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        frequency_hz,          # float, frequency of the sensor reading task (Hz)
        csv_file_path,         # str, path to the CSV file containing motor state data
        log_buffer             # dict, buffer for logging sensor data for this task
    ):
        """
        Threaded task for reading sensor data at a specified frequency,
        for the duration of the trajectory in the CSV file.
        Reads sensor data by calling read_mechPos() and logs the latest data
        from the controller's internal logs (sensor_angle_log, sensor_speed_log, sensor_time_log)
        into a standalone log_buffer.
        """
        # Load CSV to determine task duration
        try:
            # Only need the time column to determine the duration
            df_time = pd.read_csv(csv_file_path, usecols=['time'])
            if 'time' not in df_time.columns:
                logging.error(f"CSV file {csv_file_path} must contain a 'time' column.")
                # Indicate failure by not proceeding and potentially marking log_buffer
                log_buffer['error'] = f"Missing 'time' column in {csv_file_path}"
                return
        except FileNotFoundError:
            logging.error(f"CSV file not found at: {csv_file_path}")
            log_buffer['error'] = f"CSV file not found at: {csv_file_path}"
            return
        except Exception as e:
            logging.error(f"Error reading CSV file {csv_file_path}: {e}")
            log_buffer['error'] = f"Error reading CSV file {csv_file_path}: {e}"
            return

        # Get trajectory duration from the CSV data
        if df_time.empty:
            logging.error(f"CSV file {csv_file_path} is empty or has no time data.")
            log_buffer['error'] = f"CSV file {csv_file_path} is empty or has no time data."
            return

        # Assuming time is in ascending order and starts near 0
        # Calculate duration relative to the first time point
        traj_duration = df_time['time'].iloc[-1] - df_time['time'].iloc[0]

        if traj_duration < 0: # Handle cases where time might be in descending order
            logging.error(f"Invalid trajectory duration ({traj_duration:.2f} s) from CSV. Ensure time is ascending.")
            log_buffer['error'] = f"Invalid trajectory duration ({traj_duration:.2f} s) from CSV. Ensure time is ascending."
            return
        elif traj_duration == 0 and len(df_time) > 1:
            logging.warning("CSV has multiple points but zero duration. Check time column for uniformity.")
        elif traj_duration == 0 and len(df_time) == 1:
            logging.info("CSV has only one time point. Task duration is effectively zero.")


        # Calculate the actual desired sensor reading time step
        if frequency_hz <= 0:
            logging.error("Sensor reading frequency must be positive.")
            log_buffer['error'] = "Sensor reading frequency must be positive."
            return

        reading_timestep_sec = 1.0 / frequency_hz
        logging.info(f"Desired sensor reading frequency: {frequency_hz:.2f} Hz")
        logging.info(f"Sensor reading task duration based on CSV: {traj_duration:.2f} seconds")

        # Initialize the standalone log_buffer keys if they don't exist
        log_buffer.setdefault('sensor_angle', [])
        log_buffer.setdefault('sensor_speed', [])
        log_buffer.setdefault('sensor_time', []) # Timestamp from the sensor/controller logs
        log_buffer.setdefault('task_time', [])    # Timestamp from this sensor task's loop

        start_time = time.time()
        reading_count = 0 # Counter for readings taken

        logging.info(f"Starting sensor reading task for motor {motor_id} at {frequency_hz:.2f} Hz.")

        # The loop controls the timing based on the desired reading frequency
        # Add a small epsilon to traj_duration to ensure the last point is potentially included
        # If traj_duration is 0, the loop condition handles it correctly (0 <= 0 + epsilon)
        # However, if there's only one point and duration is 0, the loop will run once.
        while reading_count * reading_timestep_sec <= traj_duration + 1e-9:
            # Calculate the target time offset for the current reading from the start of the task
            target_reading_time_offset = reading_count * reading_timestep_sec
            # Calculate the real wall-clock time when this reading should ideally be taken
            target_reading_real_time = start_time + target_reading_time_offset

            # Calculate how long to wait to meet the desired frequency
            time_to_wait = target_reading_real_time - time.time()

            if time_to_wait > 0:
                time.sleep(time_to_wait)

            # Get the actual wall-clock time when the reading is processed (after waiting)
            current_real_time = time.time()

            # Call read_mechPos() - assuming this triggers data update in controller logs
            # This sends a request to the motor. The actual sensor data will arrive later
            # and be processed by the controller's background tasks, updating its internal logs.
            try:
                # logging.debug(f"Calling read_mechPos for motor {motor_id} at task time {current_real_time:.4f}")
                motor_controller.read_mechPos(motor_can_id=motor_id)
                logging.info(f"Called read_mechPos for motor {motor_id} at task time {current_real_time:.4f}")
            except Exception as e:
                logging.warning(f"Error calling read_mechPos for motor {motor_id}: {e}")
                # Continue logging from buffer even if read_mechPos failed

            # Log latest sensor data from controller's internal logs.
            # We read from the controller's log dictionaries, assuming they are
            # being updated asynchronously by the controller's communication handling.
            # We append the *latest* data available when this sensor task's loop runs.
            try:
                # Check if motor ID has logs and logs are not empty
                if motor_id in motor_controller.sensor_angle_log and \
                motor_controller.sensor_angle_log[motor_id] and \
                motor_id in motor_controller.sensor_speed_log and \
                motor_controller.sensor_speed_log[motor_id] and \
                motor_id in motor_controller.sensor_time_log and \
                motor_controller.sensor_time_log[motor_id]:

                    # Append the latest data point from the controller's logs
                    log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                    log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                    log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
                else:
                    # If no sensor data is available for this motor yet, log None placeholders
                    logging.debug(f"No sensor data available for motor {motor_id} in controller logs at task time {current_real_time:.4f}. Appending None.")
                    log_buffer['sensor_angle'].append(None)
                    log_buffer['sensor_speed'].append(None)
                    log_buffer['sensor_time'].append(None)

            except Exception as e:
                # Catch potential errors during accessing controller logs (e.g., index out of range if log clear happens)
                logging.error(f"Error accessing controller sensor logs for motor {motor_id}: {e}")
                log_buffer['sensor_angle'].append(None)
                log_buffer['sensor_speed'].append(None)
                log_buffer['sensor_time'].append(None)

            # Always log the task's processing time
            log_buffer['task_time'].append(current_real_time)


            # Increment reading counter
            reading_count += 1

        logging.info(f"Sensor reading task for motor {motor_id} finished after {reading_count} readings.")

    # endregion

    #region Unused tasks for sine/cosine traj testing
    def motor_task_for_motion(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        direction,             # int, +1 or -1, direction of the sine/step signal
        amplitude_rad,         # float, amplitude of the sine wave (in radians)
        angular_frequency_rad_s, # float, angular frequency of the sine wave (rad/s)
        mix_step_amplitude_rad, # float, amplitude of the step signal (in radians)
        duration_sec,          # float, duration of the sine wave phase (seconds)
        timestep_sec,          # float, control loop timestep (seconds)
        Kp_gain,               # float, position loop proportional gain
        Kd_gain,               # float, velocity loop proportional gain
        log_buffer             # dict, buffer for logging target and sensor data for this thread
    ):
        """
        Threaded task for position and velocity control using a sine wave and step signals.
        Logs both target and sensor data for later analysis and plotting.
        """
        start_time = time.time()
        elapsed_time = 0.0
        # Enable the motor before starting the test
        logging.debug(f"Enabling motor {motor_id}...")
        motor_controller.enable_motor(motor_can_id=motor_id)
        # Sine wave phase
        logging.info(f"Motor {motor_id}: Applying sine wave speed signal...")
        while elapsed_time < duration_sec:
            current_time = time.time()
            elapsed_time = current_time - start_time
            # Calculate target velocity and angle for sine wave
            target_velocity_rad_s = direction * amplitude_rad * angular_frequency_rad_s * np.cos(angular_frequency_rad_s * elapsed_time)
            target_angle_rad = direction * amplitude_rad * np.sin(angular_frequency_rad_s * elapsed_time)
            # Send motion command to motor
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
            # Log latest sensor data if available
            if (motor_id in motor_controller.sensor_angle_log and
                motor_controller.sensor_angle_log[motor_id] and
                motor_id in motor_controller.sensor_speed_log and
                motor_controller.sensor_speed_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
            # Wait for next control cycle
            time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
            if time_to_wait > 0:
                time.sleep(time_to_wait)

        # Step signal: move - step_amplitude_rad relative to end position
        logging.debug(f"Motor {motor_id}: Applying {direction * - mix_step_amplitude_rad} rad step signal...")
        wave_end_pos = direction * amplitude_rad * np.sin(angular_frequency_rad_s * duration_sec)
        step_start_time = time.time()
        target_angle_rad = wave_end_pos - direction * mix_step_amplitude_rad
        target_velocity_rad_s = 0.0
        while time.time() - step_start_time < 1.0:
            current_time = time.time()
            # Send step command to motor
            motor_controller.set_motion_target(
                motor_can_id=motor_id,
                target_angle_rad=target_angle_rad,
                target_velocity_rad_s=target_velocity_rad_s,
                Kp=Kp_gain,
                Kd=Kd_gain
            )
            # Log target and sensor values
            log_buffer['target_angle'].append(target_angle_rad)
            log_buffer['target_speed'].append(target_velocity_rad_s)
            log_buffer['time'].append(current_time)
            if (motor_id in motor_controller.sensor_angle_log and
                motor_controller.sensor_angle_log[motor_id] and
                motor_id in motor_controller.sensor_speed_log and
                motor_controller.sensor_speed_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
            time.sleep(timestep_sec)

        # Step signal: return to previous end position
        logging.debug(f"Motor {motor_id}: Applying {-direction * - mix_step_amplitude_rad} rad step signal to original pos...")
        step_start_time = time.time()
        target_angle_rad = wave_end_pos
        target_velocity_rad_s = 0.0
        while time.time() - step_start_time < 1.0:
            current_time = time.time()
            # Send step command to return to original position
            motor_controller.set_motion_target(
                motor_can_id=motor_id,
                target_angle_rad=target_angle_rad,
                target_velocity_rad_s=target_velocity_rad_s,
                Kp=Kp_gain,
                Kd=Kd_gain
            )
            # Log target and sensor values
            log_buffer['target_angle'].append(target_angle_rad)
            log_buffer['target_speed'].append(target_velocity_rad_s)
            log_buffer['time'].append(current_time)
            if (motor_id in motor_controller.sensor_angle_log and
                motor_controller.sensor_angle_log[motor_id] and
                motor_id in motor_controller.sensor_speed_log and
                motor_controller.sensor_speed_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
            time.sleep(timestep_sec)

        # Stop the motor after test
        logging.debug(f"Stopping motor {motor_id}...")
        motor_controller.disable_motor(motor_can_id=motor_id)
        logging.debug(f"Motor {motor_id} stopped")
        time.sleep(0.5)
        logging.debug(f"Motor {motor_id} thread finished.")

    def motor_task_for_speed(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        duration_sec,         # float, duration to hold the target speed (seconds)
        amplitude_rad,         # float, amplitude of the target speed (in radians)
        timestep_sec,          # float, control loop timestep (seconds)
        log_buffer,            # dict, buffer for logging target and sensor data for this thread
    ):
        """
        Threaded task for speed control with a sine trajectory.
        Logs both target and sensor data for later analysis and plotting.
        """
        start_time = time.time()
        elapsed_time = 0.0
        # Enable the motor before starting the test
        logging.debug(f"Enabling motor {motor_id}...")
        motor_controller.enable_motor(motor_can_id=motor_id)
        # Continuous speed control phase
        logging.info(f"Motor {motor_id}: Applying sine wave speed signal...")

        while elapsed_time < duration_sec:
            current_time = time.time()
            elapsed_time = current_time - start_time
            # Calculate target angle for sine wave 
            target_angle_speed_rad_s = 1 * amplitude_rad * np.sin(2 * np.pi * elapsed_time / duration_sec)
            # Calculate target angle for speed control using integration
            target_angle_rad =  - 1 * amplitude_rad * np.cos(2 * np.pi * elapsed_time / duration_sec)
            logging.debug(f"[COMMAND][CANID={motor_id}] Target speed (rad/s): {target_angle_speed_rad_s}")
            # Send speed command to motor
            motor_controller.set_speed_target(
                motor_can_id=motor_id,
                target_speed_rad_s=target_angle_speed_rad_s
            )
            log_buffer['target_angle'].append(target_angle_rad) # Placeholder for target angle. TODO: Implement if needed
            log_buffer['target_speed'].append(target_angle_speed_rad_s)
            log_buffer['time'].append(current_time)
            # Log latest sensor data if available
            if (motor_id in motor_controller.sensor_speed_log and
                motor_controller.sensor_speed_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])
            # Wait for next control cycle
            time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
            if time_to_wait > 0:
                time.sleep(time_to_wait)
            
        
        # Stop the motor after test
        logging.debug(f"Stopping motor {motor_id}...")
        motor_controller.disable_motor(motor_can_id=motor_id)
        logging.debug(f"Motor {motor_id} stopped")
        time.sleep(0.5)
        logging.debug(f"Motor {motor_id} thread finished.")

    def motor_task_for_position(
        motor_controller,      # Cybergear instance, handles all CAN/serial communication
        motor_id,              # int, CAN ID of the target motor
        direction,             # int, +1 or -1, direction of the target angle
        amplitude_rad,         # float, amplitude of the target angle (in radians)  
        duration_sec,          # float, duration to hold the target angle (seconds)
        speed_limit,           # float, speed limit (rad/s)
        timestep_sec,          # float, control loop timestep (seconds)
        log_buffer,            # dict, buffer for logging target and sensor data for this thread    
    ):
        """
        Threaded task for position control with a cosine trajectory.
        Logs both target and sensor data for later analysis and plotting.
        """
        start_time = time.time()
        elapsed_time = 0.0
        # Enable the motor before starting the test
        logging.debug(f"Enabling motor {motor_id}...")
        motor_controller.enable_motor(motor_can_id=motor_id)
        # Continuous position control phase
        logging.info(f"Motor {motor_id}: Applying continuous position signal (cosine)...")
        while elapsed_time < duration_sec:
            current_time = time.time()
            elapsed_time = current_time - start_time
            # Calculate target angle for sine wave
            target_angle_rad = direction * amplitude_rad * np.cos(2 * np.pi * elapsed_time / duration_sec)
            # Calculate target angle for position control using derivative
            target_speed_rad_s = -1 * direction * amplitude_rad * np.sin(2 * np.pi * elapsed_time / duration_sec)
            logging.debug(f"Motor {motor_id}: Target angle (rad): {target_angle_rad}")
            # Send position command to motor
            motor_controller.set_position_target(
                motor_can_id=motor_id,
                target_position_rad=target_angle_rad,
                speed_limit_rad_s=speed_limit,
            )
            log_buffer['target_angle'].append(target_angle_rad)
            log_buffer['target_speed'].append(target_speed_rad_s)  # Placeholder for target speed. TODO: Implement if needed
            log_buffer['time'].append(current_time)
            # Log latest sensor data if available
            if (motor_id in motor_controller.sensor_angle_log and
                motor_controller.sensor_angle_log[motor_id] and
                motor_id in motor_controller.sensor_time_log and
                motor_controller.sensor_time_log[motor_id]):
                log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
                log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
                log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])
            # Wait for next control cycle
            time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
            if time_to_wait > 0:
                time.sleep(time_to_wait)
        # Stop the motor after test
        logging.debug(f"Stopping motor {motor_id}...")
        motor_controller.disable_motor(motor_can_id=motor_id)
        logging.debug(f"Motor {motor_id} stopped")
        time.sleep(0.5)
        logging.debug(f"Motor {motor_id} thread finished.")
    # endregion