import threading
import time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import struct
from Cybergear import Cybergear
import numpy as np
import logging
import pandas as pd

# region: Example Usage and Threaded Motor Control
def motor_task_for_motion_traj(
    motor_controller,      # Cybergear instance, handles all CAN/serial communication
    motor_id,              # int, CAN ID of the target motor
    csv_file_path,         # str, path to the CSV file containing motor state data
    motor_traj_num,        # int, 1, 2, or 3, specifies which motor trajectory column to use
    scaling_factor,        # float, factor to scale position and velocity references
    expected_ctrl_frequency_hz,   # float, the desired actual control loop frequency (Hz)
    Kp_gain,               # float, position loop proportional gain
    Kd_gain,               # float, velocity loop proportional gain
    log_buffer             # dict, buffer for logging target and sensor data for this thread
):
    """
    Threaded task for trajectory following using scaled and potentially downsampled
    reference position and velocity from a CSV file.
    Logs both target and sensor data for later analysis and plotting.
    """
    # Load motor state data from CSV
    try:
        df_motor_state = pd.read_csv(csv_file_path)
        # Define column names based on motor_traj_num
        pos_col = f'motor_pos_{motor_traj_num}'
        vel_col = f'motor_vel_{motor_traj_num}'

        if 'time' not in df_motor_state.columns or \
           pos_col not in df_motor_state.columns or \
           vel_col not in df_motor_state.columns:
            logging.error(f"CSV file {csv_file_path} must contain 'time', '{pos_col}', and '{vel_col}' columns for motor trajectory number {motor_traj_num}.")
            return
    except FileNotFoundError:
        logging.error(f"CSV file not found at: {csv_file_path}")
        return
    except Exception as e:
        logging.error(f"Error reading CSV file {csv_file_path}: {e}")
        return

    # Get trajectory duration from the CSV data
    traj_duration = df_motor_state['time'].iloc[-1] - df_motor_state['time'].iloc[0]
    if traj_duration <= 0:
        logging.error("Trajectory duration from CSV is not valid.")
        return

    # Calculate the original time step and frequency from the CSV data
    original_time_points = df_motor_state['time'].values
    original_timesteps = np.diff(original_time_points)
    # Check if original time steps are reasonably uniform
    if not np.allclose(original_timesteps, original_timesteps[0], atol=1e-6): # Use a tolerance for float comparison
         logging.warning("CSV time steps are not perfectly uniform. Timing accuracy of downsampling may be affected.")
    original_timestep_sec = np.mean(original_timesteps)
    original_frequency_hz = 1.0 / original_timestep_sec if original_timestep_sec > 0 else 0

    if original_frequency_hz == 0:
        logging.error("Could not determine a valid original frequency from CSV data.")
        return

    logging.info(f"Original CSV frequency: {original_frequency_hz:.2f} Hz")

    # Calculate the actual desired control loop time step
    if expected_ctrl_frequency_hz <= 0:
        logging.error("Actual frequency must be positive.")
        return
    actual_timestep_sec = 1.0 / expected_ctrl_frequency_hz
    logging.info(f"Desired actual control frequency: {expected_ctrl_frequency_hz:.2f} Hz")

    if expected_ctrl_frequency_hz > original_frequency_hz:
        logging.warning(f"Actual frequency ({expected_ctrl_frequency_hz:.2f} Hz) is higher than original CSV frequency ({original_frequency_hz:.2f} Hz). This is upsampling. The current implementation uses nearest neighbor lookup; interpolation might be needed for better accuracy.")
    elif expected_ctrl_frequency_hz < original_frequency_hz:
        logging.info(f"Actual frequency ({expected_ctrl_frequency_hz:.2f} Hz) is lower than original CSV frequency ({original_frequency_hz:.2f} Hz). Downsampling will occur.")
    else:
         logging.info(f"Actual frequency ({expected_ctrl_frequency_hz:.2f} Hz) matches original CSV frequency.")


    start_time = time.time()
    command_count = 0 # Counter for sent commands

    # Enable the motor before starting the task
    logging.info(f"Enabling motor {motor_id}...")
    motor_controller.enable_motor(motor_can_id=motor_id)

    logging.info(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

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
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            # Use setdefault to ensure the lists exist before appending
            log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])

        # Increment command counter
        command_count += 1

    logging.info(f"Motor {motor_id}: Trajectory {motor_traj_num} from {csv_file_path} completed.")
    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    time.sleep(1.0)  # Allow time for the motor to stop
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(1.0) 
    logging.info(f"Motor {motor_id} thread finished.")

def motor_task_for_motion(
    motor_controller,      # Cybergear instance, handles all CAN/serial communication
    motor_id,              # int, CAN ID of the target motor
    direction,             # int, +1 or -1, direction of the sine/step signal
    amplitude_rad,         # float, amplitude of the sine wave (in radians)
    angular_frequency_rad_s, # float, angular frequency of the sine wave (rad/s)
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
    logging.info(f"Enabling motor {motor_id}...")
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
            motor_controller.sensor_speed_log[motor_id] and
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
            motor_controller.sensor_speed_log[motor_id] and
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
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            log_buffer['sensor_angle'].append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer['sensor_speed'].append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer['sensor_time'].append(motor_controller.sensor_time_log[motor_id][-1])
        time.sleep(timestep_sec)

    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(0.5)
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
    """
    Threaded task for trajectory following using scaled and potentially downsampled
    reference position and velocity from a CSV file. Logs both target and sensor data.
    """
    # Load motor state data from CSV
    try:
        df_motor_state = pd.read_csv(csv_file_path)
        # Define column names based on motor_traj_num
        pos_col = f'motor_pos_{motor_traj_num}'
        vel_col = f'motor_vel_{motor_traj_num}'

        if 'time' not in df_motor_state.columns or \
           pos_col not in df_motor_state.columns or \
           vel_col not in df_motor_state.columns:
            logging.error(f"CSV file {csv_file_path} must contain 'time', '{pos_col}', and '{vel_col}' columns for motor trajectory number {motor_traj_num}.")
            return
    except FileNotFoundError:
        logging.error(f"CSV file not found at: {csv_file_path}")
        return
    except Exception as e:
        logging.error(f"Error reading CSV file {csv_file_path}: {e}")
        return

    # Get trajectory duration from the CSV data
    traj_duration = df_motor_state['time'].iloc[-1] - df_motor_state['time'].iloc[0]
    if traj_duration <= 0:
        logging.error("Trajectory duration from CSV is not valid.")
        return

    # Calculate the original time step and frequency from the CSV data
    original_time_points = df_motor_state['time'].values
    original_timesteps = np.diff(original_time_points)
    # Check if original time steps are reasonably uniform
    if not np.allclose(original_timesteps, original_timesteps[0]):
         logging.warning("CSV time steps are not uniform. Timing accuracy may be affected.")
    original_timestep_sec = np.mean(original_timesteps)
    original_frequency_hz = 1.0 / original_timestep_sec if original_timestep_sec > 0 else 0

    if original_frequency_hz == 0:
        logging.error("Could not determine a valid original frequency from CSV data.")
        return

    logging.info(f"Original CSV frequency: {original_frequency_hz:.2f} Hz")

    # Calculate the actual desired control loop time step
    if expected_ctrl_frequency_hz <= 0:
        logging.error("Actual frequency must be positive.")
        return
    actual_timestep_sec = 1.0 / expected_ctrl_frequency_hz
    logging.info(f"Desired actual control frequency: {expected_ctrl_frequency_hz:.2f} Hz")

    if expected_ctrl_frequency_hz > original_frequency_hz:
        logging.warning(f"Actual frequency ({expected_ctrl_frequency_hz:.2f} Hz) is higher than original CSV frequency ({original_frequency_hz:.2f} Hz). This is upsampling and might not be accurate without interpolation.")
    elif expected_ctrl_frequency_hz < original_frequency_hz:
        logging.info(f"Actual frequency ({expected_ctrl_frequency_hz:.2f} Hz) is lower than original CSV frequency ({original_frequency_hz:.2f} Hz). Downsampling will occur.")

    logging.info(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

    start_time = time.time()
    command_count = 0 # Counter for sent commands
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
        motor_controller.set_speed_target(
            motor_can_id=motor_id,
            target_speed_rad_s=target_velocity_rad_s,
        )

        # Log target values (the scaled references being sent)
        log_buffer['target_angle'].append(target_angle_rad)
        log_buffer['target_speed'].append(target_velocity_rad_s)
        log_buffer['time'].append(time.time()) # Log the actual time the command was sent

        # Log latest sensor data if available
        # Ensure sensor logs are initialized in the log_buffer
        if (motor_id in motor_controller.sensor_angle_log and
            motor_controller.sensor_angle_log[motor_id] and
            motor_controller.sensor_speed_log[motor_id] and
            motor_controller.sensor_time_log[motor_id]):
            # Use setdefault to ensure the lists exist before appending
            log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])

        # Increment command counter
        command_count += 1

    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    time.sleep(1.0)  # Allow time for the motor to stop
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(1.0)
    logging.info(f"Motor {motor_id} thread finished.")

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
    logging.info(f"Enabling motor {motor_id}...")
    motor_controller.enable_motor(motor_can_id=motor_id)
    # Continuous speed control phase
    logging.info(f"Motor {motor_id}: Applying sine wave speed signal...")

    while elapsed_time < duration_sec:
        current_time = time.time()
        elapsed_time = current_time - start_time
        # Calculate target angle for sine wave 
        target_angle_speed_rad_s = 1 * amplitude_rad * np.sin(2 * np.pi * elapsed_time / duration_sec)
        # Calculate target angle for speed control using integration
        target_angle_rad = np.pi * 4 - 1 * amplitude_rad * np.cos(2 * np.pi * elapsed_time / duration_sec)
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
            motor_controller.sensor_time_log[motor_id]):
            log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])
        # Wait for next control cycle
        time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
        if time_to_wait > 0:
            time.sleep(time_to_wait)
        
    
    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(0.5)
    logging.info(f"Motor {motor_id} thread finished.")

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
    logging.info(f"Enabling motor {motor_id}...")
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
            motor_controller.sensor_time_log[motor_id]):
            log_buffer.setdefault('sensor_angle', []).append(motor_controller.sensor_angle_log[motor_id][-1])
            log_buffer.setdefault('sensor_speed', []).append(motor_controller.sensor_speed_log[motor_id][-1])
            log_buffer.setdefault('sensor_time', []).append(motor_controller.sensor_time_log[motor_id][-1])
        # Wait for next control cycle
        time_to_wait = start_time + elapsed_time + timestep_sec - time.time()
        if time_to_wait > 0:
            time.sleep(time_to_wait)
    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(0.5)
    logging.info(f"Motor {motor_id} thread finished.")

if __name__ == "__main__":
    # Set up logging
    logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
    # Suppress matplotlib/PIL debug output
    logging.getLogger('matplotlib').setLevel(logging.WARNING)
    logging.getLogger('matplotlib.font_manager').setLevel(logging.WARNING)
    logging.getLogger('PIL.PngImagePlugin').setLevel(logging.WARNING)

    serial_port_name = "COM5"  # Serial port name, change to your actual port
    data_event = threading.Event()
    # Logger parameters
    threads = []                       # List to store thread objects

    logging.info("Importing trajectory data from CSV file...")
    csv_file = 'frame_trans/motor_state_vs_time_uniform.csv'

    try:
        # Create Cybergear instance
        # Cybergear(baud_rate: int, port: str, timeout: int=1)
        #   baud_rate: serial baud rate (default 921600)
        #   port: serial port name (e.g., "COM5" or "/dev/ttyUSB0")
        #   timeout: serial timeout in seconds (default 1)
        motor_controller = Cybergear(baud_rate=921600, port=serial_port_name)
        
        # Log detected motors
        logging.info(f"Detected motors: {list(motor_controller.current_motor_motion_type.keys())}")

        # # Motion task parameters
        # mix_amplitude_rad = np.pi / 2          # Sine wave amplitude (radians)
        # mix_frequency_hz = 0.5                 # Sine wave frequency (Hz)
        # mix_duration_sec = 6.0                 # Sine wave duration (seconds)
        # mix_timestep_sec = 0.05                # Control loop timestep (seconds)
        # mix_angular_frequency_rad_s = 2 * np.pi * mix_frequency_hz  # Angular frequency (rad/s)
        Kp_gain_100 = 3.0                      # Position loop proportional gain
        Kd_gain_100 = 0.4                      # Velocity loop proportional gain
        Kp_gain_102 = 3.0                      # Position loop proportional gain
        Kd_gain_102 = 0.4                      # Velocity loop proportional gain
        # mix_step_amplitude_rad = 1.0           # Step signal amplitude (radians)
        # # Speed task parameters
        # speed_amplitude_rad = np.pi * 4        # Speed amplitude (radians)
        # speed_frequency_hz = 0.5               # Speed frequency (Hz)
        # speed_duration_sec = 10.0              # Hold duration (seconds, optional)
        # speed_timestep_sec = 0.2               # Control loop timestep (seconds)
        # # Position task parameters
        # pos_amplitude_rad = np.pi * 4          # Position amplitude (radians)
        # pos_frequency_hz = 1                 # Position frequency (Hz)
        # pos_duration_sec = 10.0                 # Position duration (seconds)
        # pos_timestep_sec = 0.2                 # Control loop timestep (seconds)
        # pos_speed_limit = 10                    # Speed limit (rad/s)

        # time.sleep(1.0)  # Allow time for the motor controller to initialize
        logging.info("Setting zero position for all detected motors...")
        # Set zero position for all detected motors and motor with CAN ID 1
        for motor_id in motor_controller.current_motor_motion_type.keys():
            Cybergear.set_zero_position(
                motor_controller,
                motor_can_id=motor_id,              # Motor ID
            )
            logging.info(f"Motor {motor_id} zero position set.")

        # Change CAN ID from 1 to 101 if 101 not in the list
        if 101 not in motor_controller.current_motor_motion_type:
            # Change CAN ID of motor 1 to 101
            logging.info("Changing CAN ID of motor 1 to 101, it may take 1 second...")
            Cybergear.set_can_id(
                motor_controller,
                motor_can_id=1,                       # Motor Original ID
                target_can_id=101                       # New CAN ID
            )
            time.sleep(0.01)  # Allow time for the motor controller to initialize
            Cybergear.set_zero_position(
                motor_controller,
                motor_can_id=101,              # Motor ID
            )
            logging.info(f"Motor {101} zero position set.")
        time.sleep(0.01)  # Allow time for the motor controller to initialize

        # TODO: Make loop for MechPos access
        # Cybergear.read_mechPos(
        #     motor_controller,
        #     motor_can_id=101,                    
        # )
        # logging.info(f'Reading mechpos... on motor 101')
        # time.sleep(1.0)  # Allow time for the motor controller to initialize

        log_buffers = {}                   # Dictionary to store log buffers for each motor
        # Create logger for all motors
        for motor_id in [1, 100, 101, 102]:
            log_buffers[motor_id] = {
                'target_angle': [], 'target_speed': [], 'time': [],
                'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []
            }
        # Start thread for cybergear 100 Trolley motor by motion control
        if 100 in motor_controller.current_motor_motion_type:
            t1 = threading.Thread(
                target=motor_task_for_motion_traj,
                args=(
                    motor_controller,
                    100,                        # motor_id
                    csv_file,                   # direction
                    2,                          # motor_traj_num
                    1,                          # scaling_factor
                    10,                         # expected_ctrl_frequency_hz
                    Kp_gain_100,                # Kp_gain
                    Kd_gain_100,                # Kd_gain
                    log_buffers[100]
                )
            )
            threads.append(t1)

        # Starting thread for gear 101 Rotation motor by speed control
        if True:
        # if 101 in motor_controller.current_motor_motion_type:
            t2 = threading.Thread(
                target=motor_task_for_speed_traj,
                args=(
                    motor_controller,
                    101,                        # motor_id
                    csv_file,                   # direction
                    1,                          # motor_traj_num
                    20,                        # scaling_factor
                    10,                         # expected_ctrl_frequency_hz
                    log_buffers[101]
                )
            )
            threads.append(t2)

        # Start thread for cybergear 102 Lifting motor by motion control
        if 102 in motor_controller.current_motor_motion_type:
            t3 = threading.Thread(
                target=motor_task_for_motion_traj,
                args=(
                    motor_controller,
                    102,                        # motor_id
                    csv_file,                   # direction
                    3,                          # motor_traj_num
                    1,                          # scaling_factor  
                    10,                         # expected_ctrl_frequency_hz
                    Kp_gain_102,                # Kp_gain
                    Kd_gain_102,                # Kd_gain
                    log_buffers[102]
                )
            )
            threads.append(t3)
            
        # Turnable controller in speed control mode
        # if True:
        # # # if 101 in motor_controller.current_motor_motion_type:
        # #     # TODO: Replace with a PI controller in the speed control mode (with position error feedback)
        # #     # Start thread for motor 1 (speed control)
        #     t3 = threading.Thread(
        #         target=motor_task_for_speed,
        #         args=(
        #             motor_controller,
        #             101,                  # motor_id
        #             speed_duration_sec,         # hold_duration
        #             speed_amplitude_rad,        # amplitude_rad
        #             speed_timestep_sec,         # timestep_sec
        #             log_buffers[101]
        #         )
        # #         target=motor_task_for_position,
        # #         args=(
        # #             motor_controller,
        # #             101,                  # motor_id
        # #             +1,                  # direction
        # #             pos_amplitude_rad,        # amplitude_rad
        # #             pos_duration_sec,         # duration_sec
        # #             pos_speed_limit,         # speed_limit
        # #             pos_timestep_sec,         # timestep_sec
        # #             log_buffers[101]
        # #         )
        #     )
        #     threads.append(t3)
        


        # Start and join all threads
        for t in threads:
            t.start()
        for t in threads:
            t.join()

    except Exception as e:
        # Handle exceptions and log errors
        logging.error(f"An error occurred during example execution: {e}")
        

    finally:
        # Always close serial port and save plots
        if 'motor_controller' in locals() and motor_controller.serial_port and motor_controller.serial_port.isOpen():
            logging.info("Closing serial port...")
            motor_controller.close_serial_port()
            # Plot and save results for each motor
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
                import os
                os.makedirs('plots', exist_ok=True)
                plt.savefig(f'plots/motor_{motor_id}_closed_loop.png')
                plt.close()
                logging.info(f"Plot saved for motor {motor_id} at plots/motor_{motor_id}_closed_loop.png")
    

# endregion
