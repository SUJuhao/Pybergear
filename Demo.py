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
    Kp_gain,               # float, position loop proportional gain
    Kd_gain,               # float, velocity loop proportional gain
    log_buffer             # dict, buffer for logging target and sensor data for this thread
):
    """
    Threaded task for position and velocity control using reference data from a CSV file.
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

    # Assuming uniform time steps in the CSV, calculate timestep
    timestep_sec = np.mean(np.diff(df_motor_state['time']))
    if timestep_sec <= 0:
        logging.error("Could not determine a valid timestep from CSV data.")
        return

    start_time = time.time()
    elapsed_time = 0.0
    data_index = 0 # Index to keep track of the current point in the CSV data

    # Enable the motor before starting the test
    logging.info(f"Enabling motor {motor_id}...")
    motor_controller.enable_motor(motor_can_id=motor_id)

    logging.info(f"Motor {motor_id}: Following trajectory {motor_traj_num} from {csv_file_path}")

    while elapsed_time <= traj_duration:
        current_time = time.time()
        elapsed_time = current_time - start_time

        # Find the data point in the CSV closest to the current elapsed time
        closest_index = np.searchsorted(df_motor_state['time'], elapsed_time, side='left')
        closest_index = min(closest_index, len(df_motor_state) - 1)

        # Get target position and velocity from the closest data point using the specified columns
        target_angle_rad = df_motor_state[pos_col].iloc[closest_index]
        target_velocity_rad_s = df_motor_state[vel_col].iloc[closest_index]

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

        # Calculate time to wait for the next control cycle
        next_target_time = df_motor_state['time'].iloc[closest_index] + timestep_sec
        time_to_wait = start_time + next_target_time - time.time()

        if time_to_wait > 0:
            time.sleep(time_to_wait)

    # Stop the motor after test
    logging.info(f"Stopping motor {motor_id}...")
    motor_controller.disable_motor(motor_can_id=motor_id)
    logging.info(f"Motor {motor_id} stopped")
    time.sleep(0.5)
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
    log_buffers = {}                   # Dictionary to store log buffers for each motor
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
        # Create logger for all motors
        for motor_id in [1, 100, 101, 102]:
            log_buffers[motor_id] = {
                'target_angle': [], 'target_speed': [], 'time': [],
                'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []
            }
        # Log detected motors
        logging.info(f"Detected motors: {list(motor_controller.current_motor_motion_type.keys())}")

        # Motion task parameters
        mix_amplitude_rad = np.pi / 2          # Sine wave amplitude (radians)
        mix_frequency_hz = 0.5                 # Sine wave frequency (Hz)
        mix_duration_sec = 6.0                 # Sine wave duration (seconds)
        mix_timestep_sec = 0.05                # Control loop timestep (seconds)
        mix_angular_frequency_rad_s = 2 * np.pi * mix_frequency_hz  # Angular frequency (rad/s)
        Kp_gain_100 = 2.0                      # Position loop proportional gain
        Kd_gain_100 = 0.4                      # Velocity loop proportional gain
        Kp_gain_102 = 2.0                      # Position loop proportional gain
        Kd_gain_102 = 0.4                      # Velocity loop proportional gain
        mix_step_amplitude_rad = 1.0           # Step signal amplitude (radians)
        # Speed task parameters
        speed_amplitude_rad = np.pi * 4        # Speed amplitude (radians)
        speed_frequency_hz = 0.5               # Speed frequency (Hz)
        speed_duration_sec = 10.0              # Hold duration (seconds, optional)
        speed_timestep_sec = 0.2               # Control loop timestep (seconds)
        # Position task parameters
        pos_amplitude_rad = np.pi * 4          # Position amplitude (radians)
        pos_frequency_hz = 1                 # Position frequency (Hz)
        pos_duration_sec = 10.0                 # Position duration (seconds)
        pos_timestep_sec = 0.2                 # Control loop timestep (seconds)
        pos_speed_limit = 10                    # Speed limit (rad/s)


        logging.info("Setting zero position for all detected motors...")
        # Set zero position for all detected motors and motor with CAN ID 1
        for motor_id in motor_controller.current_motor_motion_type.keys():
            Cybergear.set_zero_position(
                motor_controller,
                motor_can_id=motor_id,              # Motor ID
            )
            logging.info(f"Motor {motor_id} zero position set.")
  
        '''
        # Uncomment the following lines to change the CAN ID of a motor
        # Change CAN ID of motor 1 to 101
        '''
        # Change CAN ID of motor 1 to 101
        logging.info("Changing CAN ID of motor 1 to 101, it may take 1 second...")
        Cybergear.set_can_id(
            motor_controller,
            motor_can_id=1,                       # Motor Original ID
            target_can_id=101                       # New CAN ID
        )
        time.sleep(2.0)  # Wait for the change to take effect
        Cybergear.read_mechPos(
            motor_controller,
            motor_can_id=101,                    
        )
        logging.info(f'Reading mechpos... on motor 101')
        # Start thread for cybergear 100 (position and velocity control)
        if 100 in motor_controller.current_motor_motion_type:
            t1 = threading.Thread(
                target=motor_task_for_motion_traj,
                args=(
                    motor_controller,
                    100,                        # motor_id
                    csv_file,                   # direction
                    1,                          # motor_traj_num
                    Kp_gain_100,                # Kp_gain
                    Kd_gain_100,                # Kd_gain
                    log_buffers[100]
                )
            )
            threads.append(t1)

        # Cybergear 102 (position and velocity control)
        if 102 in motor_controller.current_motor_motion_type:
            t2 = threading.Thread(
                target=motor_task_for_motion_traj,
                args=(
                    motor_controller,
                    102,                        # motor_id
                    csv_file,                   # direction
                    2,                          # motor_traj_num
                    Kp_gain_102,                # Kp_gain
                    Kd_gain_102,                # Kd_gain
                    log_buffers[102]
                )
            )
            threads.append(t2)
            
        # Turnable controller in speed control mode
        if True:
        # # if 101 in motor_controller.current_motor_motion_type:
        #     # TODO: Replace with a PI controller in the speed control mode (with position error feedback)
        #     # Start thread for motor 1 (speed control)
            t3 = threading.Thread(
                target=motor_task_for_speed,
                args=(
                    motor_controller,
                    101,                  # motor_id
                    speed_duration_sec,         # hold_duration
                    speed_amplitude_rad,        # amplitude_rad
                    speed_timestep_sec,         # timestep_sec
                    log_buffers[101]
                )
        #         target=motor_task_for_position,
        #         args=(
        #             motor_controller,
        #             101,                  # motor_id
        #             +1,                  # direction
        #             pos_amplitude_rad,        # amplitude_rad
        #             pos_duration_sec,         # duration_sec
        #             pos_speed_limit,         # speed_limit
        #             pos_timestep_sec,         # timestep_sec
        #             log_buffers[101]
        #         )
            )
            threads.append(t3)
        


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
