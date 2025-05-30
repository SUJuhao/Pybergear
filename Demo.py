import threading
import time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import struct
# import cybergear api and motor task functions in Cybergear.py
from Cybergear import Cybergear, MotorTask
import numpy as np
import logging
import pandas as pd
import os
import sys

# Define the motor IDs

ROTATION_MOTOR_ID = 100
TROLLEY_MOTOR_ID = 101
LIFTING_MOTOR_ID = 102
Kp_gain_ROTATION_MOTOR_ID = 1.8
Kd_gain_ROTATION_MOTOR_ID = 0.5
# Kp_gain_TROLLEY_MOTOR_ID = 0.01
# Kd_gain_TROLLEY_MOTOR_ID = 0.001
# Kp_gain_LIFTING_MOTOR_ID = 0.01
# Kd_gain_LIFTING_MOTOR_ID = 0.001

# Safety watchdog class to monitor motor communication
class MotorSafetyWatchdog:
    def __init__(self, motor_controller, check_interval=1.0, max_silence_time=3.0):
        self.motor_controller = motor_controller
        self.check_interval = check_interval
        self.max_silence_time = max_silence_time
        self.last_command_times = {}
        self.running = False
        self.thread = None
        
    def start(self):
        """Start the watchdog monitoring"""
        self.running = True
        self.thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self.thread.start()
        logging.info("Motor safety watchdog started")
        
    def stop(self):
        """Stop the watchdog monitoring"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        logging.info("Motor safety watchdog stopped")
        
    def update_command_time(self, motor_id):
        """Update the last command time for a motor"""
        self.last_command_times[motor_id] = time.time()
        
    def _monitor_loop(self):
        """Main monitoring loop"""
        while self.running:
            try:
                current_time = time.time()
                for motor_id in self.motor_controller.current_motor_motion_type.keys():
                    if motor_id in self.last_command_times:
                        silence_time = current_time - self.last_command_times[motor_id]
                        if silence_time > self.max_silence_time:
                            logging.critical(f"SAFETY ALERT: Motor {motor_id} has not received commands for {silence_time:.1f}s! Attempting emergency stop.")
                            try:
                                # Use non-blocking emergency stop to prevent deadlock
                                emergency_thread = threading.Thread(
                                    target=self._emergency_stop_motor, 
                                    args=(motor_id,), 
                                    daemon=True
                                )
                                emergency_thread.start()
                            except Exception as e:
                                logging.error(f"Failed to start emergency stop thread for motor {motor_id}: {e}")
                                
            except Exception as e:
                logging.error(f"Error in safety watchdog: {e}")
                
            time.sleep(self.check_interval)
    
    def _emergency_stop_motor(self, motor_id):
        """Emergency stop a motor in a separate thread to prevent deadlocks"""
        try:
            # Try to acquire lock with timeout
            if self.motor_controller.serial_lock.acquire(timeout=1.0):
                try:
                    self.motor_controller.disable_motor(motor_can_id=motor_id)
                    logging.info(f"Emergency stop sent to motor {motor_id}")
                finally:
                    self.motor_controller.serial_lock.release()
            else:
                logging.error(f"Could not acquire lock for emergency stop of motor {motor_id}")
        except Exception as e:
            logging.error(f"Failed to emergency stop motor {motor_id}: {e}")


# region Main function
if __name__ == "__main__":
    # Set up logging
    # NOTE: Change the logging level to DEBUG for more detailed output
    logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
    
    # Suppress matplotlib/PIL debug output
    logging.getLogger('matplotlib').setLevel(logging.WARNING)
    logging.getLogger('matplotlib.font_manager').setLevel(logging.WARNING)
    logging.getLogger('PIL.PngImagePlugin').setLevel(logging.WARNING)

    # Serial port name, change to your actual port
    # NOTE: Use different USB port on PC will require different serial port name
    serial_port_name = "auto"  
    
    # NOTE: Use +1 for traj following demo and -1 for back to origin for the next run
    task_direction = 1
    # Read CSV file for trajectory data
    logging.info("Importing trajectory data from CSV file...")
    csv_file = 'Traj/motor_state_vs_time_uniform_2.csv'

    # Automatic workflow: Initialize twice, then run once
    try:
        for run_iteration in range(3):
            # NOTE: The rotation motor will reset its CAN ID to 1 after power on.
            # NOTE: The first run of the program may not able to move rotation motor.
            # NOTE: But it will reset its CAN ID to ROTATION_MOTOR_ID, and the next run will be able to move it.
            # First two iterations: initialization only (flag_run = False) to make sure the rotation motor is set to ROTATION_MOTOR_ID
            # Third iteration: actual trajectory execution (flag_run = True)
            flag_run = (run_iteration == 2)
            
            if run_iteration == 0:
                logging.info("="*60)
                logging.info("STARTING AUTOMATIC WORKFLOW")
                logging.info("="*60)
                logging.info(f"ITERATION {run_iteration + 1}/3: First Initialization (flag_run = {flag_run})")
            elif run_iteration == 1:
                logging.info("="*60)
                logging.info(f"ITERATION {run_iteration + 1}/3: Second Initialization (flag_run = {flag_run})")
            else:
                logging.info("="*60)
                logging.info(f"ITERATION {run_iteration + 1}/3: Trajectory Execution (flag_run = {flag_run})")
            logging.info("="*60)

            # data_event = threading.Event()
            # Logger parameters
            threads = []                       # List to store thread objects

            try:
                # Create Cybergear instance (or reuse existing one after first iteration)
                if run_iteration == 0:
                    # region Initialize Cybergear (First time only)
                    motor_controller = Cybergear(baud_rate=921600, port=serial_port_name)
                    
                    # Log detected motors
                    logging.info(f"Detected motors: {list(motor_controller.current_motor_motion_type.keys())}")
                    # endregion
                else:
                    # For subsequent iterations, re-detect motors to check connection
                    logging.info("Re-detecting motors for iteration {run_iteration + 1}...")
                    motor_controller._test_connection_and_discover_motors()
                    logging.info(f"Detected motors: {list(motor_controller.current_motor_motion_type.keys())}")

                # ============================================================
                # Uncomment the following lines to set the motor parameters 
                # used in the sine/cosine traj
                # ============================================================
          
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

                # Set current position as zero position for all detected motors
                logging.info("Setting zero position for all detected motors...")
                for motor_id in motor_controller.current_motor_motion_type.keys():
                    Cybergear.set_zero_position(
                        motor_controller,
                        motor_can_id=motor_id,              # Motor ID
                    )
                    logging.info(f"Motor {motor_id} zero position set.")
                    
                # Change CAN ID from 1 to ROTATION_MOTOR_ID if needed
                if 1 in motor_controller.current_motor_motion_type:
                    logging.info(f"Changing CAN ID of motor 1 to {ROTATION_MOTOR_ID}...")
                    Cybergear.set_can_id(
                        motor_controller,
                        motor_can_id=1,                       # Motor Original ID
                        target_can_id=ROTATION_MOTOR_ID                       # New CAN ID
                    )
                    time.sleep(1)  # Allow time for the motor controller to initialize better not remove it
                    Cybergear.set_zero_position(
                        motor_controller,
                        motor_can_id=ROTATION_MOTOR_ID,              # Motor ID
                    )
                    logging.info(f"Motor {ROTATION_MOTOR_ID} zero position set.")
                    time.sleep(1)  # Allow time for the motor controller to initialize better not remove it

                # region Start multithreading tasks for motors

                # Initialize safety watchdog only for trajectory execution
                if flag_run:
                    safety_watchdog = MotorSafetyWatchdog(motor_controller, check_interval=0.5, max_silence_time=2.0)
                    safety_watchdog.start()

                # TODO: Make loop for MechPos access
                # Cybergear.read_mechPos(
                #     motor_controller,
                #     motor_can_id=TROLLEY_MOTOR_ID,                    
                # )
                # logging.info(f'Reading mechpos... on motor TROLLEY_MOTOR_ID')
                # time.sleep(1.0)  # Allow time for the motor controller to initialize

                # Initialize log buffers for each motor
                log_buffers = {}                   # Dictionary to store log buffers for each motor
                # Create logger for all motors
                for motor_id in [1, ROTATION_MOTOR_ID, TROLLEY_MOTOR_ID, LIFTING_MOTOR_ID]:
                    log_buffers[motor_id] = {
                        'target_angle': [], 'target_speed': [], 'time': [],
                        'sensor_angle': [], 'sensor_speed': [], 'sensor_time': []
                    }

                if flag_run:
                    logging.info("Starting trajectory execution threads...")

                    # Starting thread for gear ROTATION_MOTOR_ID Rotation motor by speed control
                    if ROTATION_MOTOR_ID in motor_controller.current_motor_motion_type:
                        t1 = threading.Thread(
                            # ============================================================
                            # Uncomment the following lines to use motion control 
                            # for the rotation motor
                            # ============================================================
                            target=MotorTask.motor_task_for_motion_traj,
                            args=(
                                motor_controller,
                                ROTATION_MOTOR_ID,                        # motor_id
                                csv_file,                   # direction
                                1,                          # motor_traj_num rotation motor
                                task_direction,             # +1 for cw, -1 for ccw (top view)
                                10,                         # expected_ctrl_frequency_hz
                                Kp_gain_ROTATION_MOTOR_ID,                # Kp_gain
                                Kd_gain_ROTATION_MOTOR_ID,                # Kd_gain
                                log_buffers[ROTATION_MOTOR_ID]
                            ),
                            # ============================================================
                            # Uncomment the following lines to use speed control 
                            # for the rotation motor
                            # ============================================================
                            # target=MotorTask.motor_task_for_speed_traj,
                            # args=(
                            #     motor_controller,
                            #     ROTATION_MOTOR_ID,                        # motor_id
                            #     csv_file,                   # direction
                            #     1,                          # motor_traj_num
                            #     task_direction,                         # +1 for cw, -1 for ccw (top view)
                            #     10,                         # expected_ctrl_frequency_hz
                            #     log_buffers[ROTATION_MOTOR_ID]
                            # ),
                            name=f"Motor_ROTATION_MOTOR_ID_Thread"
                        )
                        threads.append(t1)

                    # Start thread for cybergear TROLLEY_MOTOR_ID Trolley motor by motion control
                    if TROLLEY_MOTOR_ID in motor_controller.current_motor_motion_type:
                        t2 = threading.Thread(
                            # ============================================================
                            # Uncomment the following lines to use motion control 
                            # for the trolley motor
                            # ============================================================
                            
                            # target=MotorTask.motor_task_for_motion_traj,
                            # args=(
                            #     motor_controller,
                            #     TROLLEY_MOTOR_ID,                        # motor_id
                            #     csv_file,                   # direction
                            #     2,                          # motor_traj_num trolley motor
                            #     task_direction,             # +1 for root to end, -1 for end to root
                            #     10,                         # expected_ctrl_frequency_hz
                            #     Kp_gain_TROLLEY_MOTOR_ID,                # Kp_gain
                            #     Kd_gain_TROLLEY_MOTOR_ID,                # Kd_gain
                            #     log_buffers[TROLLEY_MOTOR_ID]
                            # )
                            
                            # ============================================================
                            # Uncomment the following lines to use speed control 
                            # for the trolley motor
                            # ============================================================
                            target=MotorTask.motor_task_for_speed_traj,
                            args=(
                                motor_controller,
                                TROLLEY_MOTOR_ID,
                                csv_file,
                                2,
                                task_direction, # +1 for root to end, -1 for end to root
                                10,
                                log_buffers[TROLLEY_MOTOR_ID]
                            ),
                            name=f"Motor_TROLLEY_MOTOR_ID_Thread"
                        )
                        threads.append(t2)

                    

                    # Start thread for cybergear LIFTING_MOTOR_ID Lifting motor by motion control
                    if LIFTING_MOTOR_ID in motor_controller.current_motor_motion_type:
                        t3 = threading.Thread(
                            # ============================================================
                            # Uncomment the following lines to use motion control 
                            # for the lifting motor
                            # ============================================================
                            # target=MotorTask.motor_task_for_motion_traj,
                            # args=(
                            #     motor_controller,
                            #     LIFTING_MOTOR_ID,                        # motor_id
                            #     csv_file,                   # direction
                            #     3,                          # motor_traj_num lifting motor
                            #     task_direction,             # +1 for top to bottom, -1 for bottom to top
                            #     10,                         # expected_ctrl_frequency_hz
                            #     Kp_gain_LIFTING_MOTOR_ID,                # Kp_gain
                            #     Kd_gain_LIFTING_MOTOR_ID,                # Kd_gain
                            #     log_buffers[LIFTING_MOTOR_ID]
                            # )
                            
                            # ============================================================
                            # Uncomment the following lines to use speed control 
                            # for the lifting motor
                            # ============================================================
                            target=MotorTask.motor_task_for_speed_traj,
                            args=(
                                motor_controller,
                                LIFTING_MOTOR_ID,    
                                csv_file,
                                3,
                                task_direction,  #+1 for top to bottom, -1 for bottom to top
                                10,
                                log_buffers[LIFTING_MOTOR_ID]
                            ),
                            name=f"Motor_LIFTING_MOTOR_ID_Thread"
                        )
                        threads.append(t3)

                    # Start and join all threads
                    for t in threads:
                        t.start()
                    
                    # Join threads with timeout to prevent infinite waiting
                    for t in threads:
                        try:
                            t.join(timeout=90.0)  # 90 second timeout per thread
                            if t.is_alive():
                                logging.warning(f"Thread {t.name} did not finish within timeout")
                        except Exception as e:
                            logging.error(f"Error joining thread {t.name}: {e}")
                else:
                    logging.info("Initialization complete. No trajectory commands sent (flag_run = False)")

            except Exception as e:
                # Handle exceptions and log errors
                logging.error(f"Critical error occurred during iteration {run_iteration + 1}: {e}")
                # Clean up any resources before exiting
                if 'motor_controller' in locals() and motor_controller is not None:
                    try:
                        motor_controller.close_serial_port()
                    except:
                        pass
                sys.exit(1)  # Exit with error code 1
            
            # Add delay between iterations for motor settling
            if run_iteration < 2:  # Don't delay after the final iteration
                logging.info(f"Iteration {run_iteration + 1} complete. Waiting 2 seconds before next iteration...")
                time.sleep(2)

    except Exception as e:
        logging.error(f"Fatal error in main program: {e}")
        sys.exit(1)  # Exit with error code 1

    #region Final cleanup and save plots
    try:
        logging.info("="*60)
        logging.info("AUTOMATIC WORKFLOW COMPLETED - PERFORMING FINAL CLEANUP")
        logging.info("="*60)
        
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
                        t_sensor = [x - t0 for x in buf[
                            'sensor_time']]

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
    except Exception as e:
        logging.error(f"Error during final cleanup: {e}")
    
    logging.info("="*60)
    logging.info("DEMO EXECUTION COMPLETED SUCCESSFULLY")
    logging.info("="*60)
# endregion
