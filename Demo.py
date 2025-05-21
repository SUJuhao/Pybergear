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
import os
import sys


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
    
    load_result = load_and_validate_trajectory(csv_file_path, motor_traj_num, expected_ctrl_frequency_hz)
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
    
    load_result = load_and_validate_trajectory(csv_file_path, motor_traj_num, expected_ctrl_frequency_hz)
    if load_result is None:
        return
        
    df_motor_state, traj_duration, actual_timestep_sec = load_result
    pos_col = f'motor_pos_{motor_traj_num}'
    vel_col = f'motor_vel_{motor_traj_num}'
    # Enable the motor before starting the task
    logging.debug(f"Enabling motor {motor_id}...")
    motor_controller.enable_motor(motor_can_id=motor_id)

    logging.debug(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path} with scaling {scaling_factor} and actual frequency {expected_ctrl_frequency_hz:.2f} Hz.")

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
    # Log the completion of the trajectory
    logging.info(f"Motor {motor_id}: Trajectory {motor_traj_num} from {csv_file_path} completed.")
    
    # Stop the motor after test
    logging.debug(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    time.sleep(1.0)  # Allow time for the motor to stop
    logging.debug(f"Motor {motor_id} stopped")
    time.sleep(1.0)
    logging.debug(f"Motor {motor_id} thread finished.")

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

# region Main function
if __name__ == "__main__":
    # Set up logging
    logging.basicConfig(level=logging.DEBUG, format='%(asctime)s - %(levelname)s - %(message)s')
    # Suppress matplotlib/PIL debug output
    logging.getLogger('matplotlib').setLevel(logging.WARNING)
    logging.getLogger('matplotlib.font_manager').setLevel(logging.WARNING)
    logging.getLogger('PIL.PngImagePlugin').setLevel(logging.WARNING)

    serial_port_name = "COM6"  # Serial port name, change to your actual port
    data_event = threading.Event()
    # Logger parameters
    threads = []                       # List to store thread objects
    task_direction = 1 # +1 for traj following, -1 for back to origin
    # Read CSV file for trajectory data
    logging.info("Importing trajectory data from CSV file...")
    csv_file = 'frame_trans/motor_state_vs_time_uniform.csv'

    try:
        # Create Cybergear instance
        # Cybergear(baud_rate: int, port: str, timeout: int=1)
        #   baud_rate: serial baud rate (default 921600)
        #   port: serial port name (e.g., "COM5" or "/dev/ttyUSB0")
        #   timeout: serial timeout in seconds (default 1)

        # region Initialize Cybergear
        motor_controller = Cybergear(baud_rate=921600, port=serial_port_name)
        
        # Log detected motors
        logging.info(f"Detected motors: {list(motor_controller.current_motor_motion_type.keys())}")
        # ============================================================
        # NOTE: The Rotation motor will reset its CAN ID to 1 after power on.
        # NOTE: The first run of the program may not able to move rotation motor.
        # NOTE: But it will reset its CAN ID to 101, and the next run will be able to move it.
        # ============================================================

        # Kp_gain_Trolley = 3.0                      # Position loop proportional gain
        # Kd_gain_Trolley = 0.2                     # Velocity loop proportional gain
        # Kp_gain_Lifting = 1.5                      # Position loop proportional gain
        # Kd_gain_Lifting = 0.5                      # Velocity loop proportional gain

        # ============================================================

        GearRatio_Lifting = -1/0.00025 # Unit is radian per meter 
        GearRatio_Rotation = -1/0.0028 # Unit is radian per meter
        GearRatio_Trolley = -1/0.01615 # Unit is radian per meter
        '''
        # ============================================================
        # Uncomment the following lines to set the motor parameters 
        # used in the sine/cosine traj
        # ============================================================
        '''
        # # Motion task parameters
        # mix_amplitude_rad = 1           # Sine wave amplitude (radians)
        # mix_frequency_hz = 0.25                 # Sine wave frequency (Hz)
        # mix_duration_sec = 4               # Sine wave duration (seconds)
        # mix_timestep_sec = 0.05                # Control loop timestep (seconds)
        # mix_angular_frequency_rad_s = 2 * np.pi * mix_frequency_hz  # Angular frequency (rad/s)
        # mix_step_amplitude_rad = 0.0           # Step signal amplitude (radians)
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

        # Set zero position for all detected motors
        logging.info("Setting zero position for all detected motors...")
        for motor_id in motor_controller.current_motor_motion_type.keys():
            Cybergear.set_zero_position(
                motor_controller,
                motor_can_id=motor_id,              # Motor ID
            )
            logging.debug(f"Motor {motor_id} zero position set.")
        # Change CAN ID from 1 to 102 if 102 not in the list
        if 102 not in motor_controller.current_motor_motion_type:
            # Change CAN ID of motor 1 to 102
            logging.debug("Changing CAN ID of motor 1 to 102...")
            Cybergear.set_can_id(
                motor_controller,
                motor_can_id=1,                       # Motor Original ID
                target_can_id=102                       # New CAN ID
            )
            time.sleep(0.01)  # Allow time for the motor controller to initialize better not remove it
            Cybergear.set_zero_position(
                motor_controller,
                motor_can_id=102,              # Motor ID
            )
            logging.debug(f"Motor {102} zero position set.")
        time.sleep(0.01)  # Allow time for the motor controller to initialize better not remove it

        # endregion

        # region Start multithreading tasks for motors

        # TODO: Make loop for MechPos access
        # Cybergear.read_mechPos(
        #     motor_controller,
        #     motor_can_id=101,                    
        # )
        # logging.info(f'Reading mechpos... on motor 101')
        # time.sleep(1.0)  # Allow time for the motor controller to initialize

        # Initialize log buffers for each motor
        log_buffers = {}                   # Dictionary to store log buffers for each motor
        # Create logger for all motors
        for motor_id in [1, 100, 101, 102]:
            log_buffers[motor_id] = {
                'target_angle': [], 'target_speed': [], 'time': [],
                'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []
            }
        # logging.info(f"Log buffers: {log_buffers}")


        # # Init
        

        # Start thread for cybergear 100 Trolley motor by motion control
        if 100 in motor_controller.current_motor_motion_type:
            t1 = threading.Thread(
                # target=motor_task_for_motion_traj,
                # args=(
                #     motor_controller,
                #     100,                        # motor_id
                #     csv_file,                   # direction
                #     2,                          # motor_traj_num trolley motor
                #     1,                          # scaling_factor
                #     10,                         # expected_ctrl_frequency_hz
                #     Kp_gain_100,                # Kp_gain
                #     Kd_gain_100,                # Kd_gain
                #     log_buffers[100]
                # )
                target=motor_task_for_speed_traj,
                args=(
                    motor_controller,
                    100,
                    csv_file,
                    2,
                    task_direction, # +1 for root to end, -1 for end to root
                    10,
                    log_buffers[100]
                )
            )
            threads.append(t1)

        # Starting thread for gear 102 Rotation motor by speed control
        if True:
        # if 102 in motor_controller.current_motor_motion_type:
            t2 = threading.Thread(
                target=motor_task_for_speed_traj,
                args=(
                    motor_controller,
                    102,                        # motor_id
                    csv_file,                   # direction
                    1,                          # motor_traj_num
                    task_direction,                         # +1 for cw, -1 for ccw (top view)
                    10,                         # expected_ctrl_frequency_hz
                    log_buffers[102]
                )
            )
            threads.append(t2)

        # Start thread for cybergear 101 Lifting motor by motion control
        if 101 in motor_controller.current_motor_motion_type:
            t3 = threading.Thread(
                # target=motor_task_for_motion_traj,
                # args=(
                #     motor_controller,
                #     101,                        # motor_id
                #     csv_file,                   # direction
                #     3,                          # motor_traj_num lifting motor
                #     1,                          # scaling_factor  
                #     10,                         # expected_ctrl_frequency_hz
                #     Kp_gain_102,                # Kp_gain
                #     Kd_gain_102,                # Kd_gain
                #     log_buffers[101]
                # )
                # target=motor_task_for_speed,
                # args=(
                #     motor_controller,
                #     101,
                #     mix_duration_sec,
                #     mix_amplitude_rad * GearRatio_Lifting / 100 / 1.5,
                #     mix_timestep_sec,
                #     log_buffers[101]
                # )
                target=motor_task_for_speed_traj,
                args=(
                    motor_controller,
                    101,
                    csv_file,
                    3,
                    task_direction,  #+1 for top to bottom, -1 for bottom to top
                    10,
                    log_buffers[101]
                )
            )
            threads.append(t3)
        
        # # Start thread for reading sensor data
        # # NOTE: Sometimes the threading may not work as expected
        # if 101 in motor_controller.current_motor_motion_type:
        #     t4 = threading.Thread(
        #         target=sensor_preading_task,
        #         args=(
        #             motor_controller,
        #             101,                        # motor_id
        #             1,                         # frequency_hz
        #             csv_file,                   # csv_file_path
        #             log_buffers[103]     # log_buffer
        #         )
        #     )
        #     threads.append(t4)
        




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
    
    # endregion

    #region Cleanup and save plots
    finally:
        # Always close serial port and save plots
        # Add a check to ensure motor_controller exists and is not None
        if 'motor_controller' in locals() and motor_controller is not None and \
        hasattr(motor_controller, 'serial_port') and motor_controller.serial_port and motor_controller.serial_port.isOpen():
            logging.info("Closing serial port...")
            try:
                motor_controller.close_serial_port()
            except Exception as e:
                logging.error(f"Error closing serial port: {e}")


        # Plot and save results for each motor's log buffer
        # Ensure log_buffers itself is a dictionary and exists
        if 'log_buffers' in locals() and isinstance(log_buffers, dict):
            os.makedirs('plots', exist_ok=True) # Ensure plots directory exists

            for motor_id, buf in log_buffers.items():
                # Check if the buffer is for a motion task (has target data)
                if 'target_angle' in buf and 'target_speed' in buf and 'time' in buf and 'sensor_angle' in buf and 'sensor_speed' in buf and 'sensor_time' in buf:
                    # This is likely a motion task log, plot target vs sensor
                    if not buf['time'] or not buf['sensor_time'] or not buf['target_angle'] or not buf['target_speed'] or not buf['sensor_angle'] or not buf['sensor_speed']:
                        logging.warning(f"Skipping plot for motor {motor_id}: Motion log buffer is incomplete or empty.")
                        continue

                    try:
                        # Align times to the start of the earliest logged event
                        t0 = min(buf['time'][0], buf['sensor_time'][0])
                        t_target = [x - t0 for x in buf['time']]
                        t_sensor = [x - t0 for x in buf['sensor_time']]

                        plt.figure(figsize=(12, 10)) # Increased figure height
                        plt.subplot(2, 1, 1)
                        plt.plot(t_target, buf['target_angle'], label='Target Angle (rad)')
                        plt.plot(t_sensor, buf['sensor_angle'], label='Sensor Angle (rad)')
                        plt.legend()
                        plt.ylabel('Angle (rad)')
                        plt.title(f'Motor {motor_id} Closed-loop Angle Tracking')
                        plt.grid(True) # Added grid

                        plt.subplot(2, 1, 2)
                        plt.plot(t_target, buf['target_speed'], label='Target Speed (rad/s)')
                        plt.plot(t_sensor, buf['sensor_speed'], label='Sensor Speed (rad/s)')
                        plt.legend()
                        plt.ylabel('Speed (rad/s)')
                        plt.xlabel('Time (s)')
                        plt.title(f'Motor {motor_id} Closed-loop Speed Tracking')
                        plt.grid(True) # Added grid

                        plt.tight_layout()
                        plot_filename = f'plots/motor_{motor_id}_motion_tracking.png'
                        plt.savefig(plot_filename)
                        plt.close()
                        logging.info(f"Motion tracking plot saved for motor {motor_id} at {plot_filename}")

                    except Exception as e:
                        logging.error(f"Error generating motion tracking plot for motor {motor_id}: {e}")
                        plt.close() # Ensure figure is closed on error

                # Check if the buffer is for a standalone sensor reading task
                # It should have 'task_time' and sensor data keys
                elif 'task_time' in buf and 'sensor_angle' in buf and 'sensor_speed' in buf and 'sensor_time' in buf:
                    # This is likely a sensor reading task log, plot sensor data only
                    if not buf['task_time'] or not buf['sensor_angle'] or not buf['sensor_speed']:
                        logging.warning(f"Skipping plot for motor {motor_id}: Sensor log buffer is incomplete or empty.")
                        continue

                    try:
                        # Use task_time as the primary time axis for the sensor log
                        t0 = buf['task_time'][0]
                        t_task = [x - t0 for x in buf['task_time']]
                        # Filter out None values for plotting if necessary, or let matplotlib handle them
                        # For simplicity, let's plot directly. Matplotlib usually handles None as breaks.

                        plt.figure(figsize=(12, 10)) # Consistent figure size
                        plt.subplot(2, 1, 1)
                        plt.plot(t_task, buf['sensor_angle'], label='Sensor Angle (rad)', color='orange') # Use a different color
                        # Optionally plot sensor_time vs task_time if you want to see timing alignment
                        # plt.plot([t - t0 for t in buf['sensor_time']], buf['sensor_angle'], 'x', label='Sensor Angle (Sensor Time)', alpha=0.5)
                        plt.legend()
                        plt.ylabel('Angle (rad)')
                        plt.title(f'Motor {motor_id} Sensor Reading (Angle)')
                        plt.grid(True)

                        plt.subplot(2, 1, 2)
                        plt.plot(t_task, buf['sensor_speed'], label='Sensor Speed (rad/s)', color='green') # Use a different color
                        # Optionally plot sensor_time vs task_time
                        # plt.plot([t - t0 for t in buf['sensor_time']], buf['sensor_speed'], 'x', label='Sensor Speed (Sensor Time)', alpha=0.5)
                        plt.legend()
                        plt.ylabel('Speed (rad/s)')
                        plt.xlabel('Time (s)')
                        plt.title(f'Motor {motor_id} Sensor Reading (Speed)')
                        plt.grid(True)

                        plt.tight_layout()
                        plot_filename = f'plots/motor_{motor_id}_sensor_reading.png'
                        plt.savefig(plot_filename)
                        plt.close()
                        logging.info(f"Sensor reading plot saved for motor {motor_id} at {plot_filename}")

                    except Exception as e:
                        logging.error(f"Error generating sensor reading plot for motor {motor_id}: {e}")
                        plt.close() # Ensure figure is closed on error

                else:
                    # If the buffer doesn't match known structures
                    logging.warning(f"Skipping plot for motor {motor_id}: Log buffer structure is not recognized.")
                    # Optionally inspect the keys: logging.info(f"Buffer keys for {motor_id}: {buf.keys()}")

# endregion
