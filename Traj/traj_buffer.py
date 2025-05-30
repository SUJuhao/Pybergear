import os
import sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

""" load trajectory from buffer.txt to numpy array """

from mpl_toolkits.mplot3d import Axes3D
from joint_euclidean import JointEuclidean
from poly_nominal_traj import Trajectory
from config_loader import get_config
import numpy as np
from matplotlib import pyplot as plt
import pandas as pd # Import pandas library for handling CSV files
from traj_scripts import TrajWrapper


def load_traj_buf():
    with open("Traj/traj_buffer.txt", "r") as rf:
        lines = rf.readlines()

    traj_dur_list = []
    traj_coe_list = []
    traj_dur = []
    traj_coe = []
    piece_num = 0
    new_traj = True

    for i, line in enumerate(lines):
        if "PieceNum" in line:
            traj_dur = []
            traj_coe = []
            info = line.strip().split(" ")
            piece_num = int(info[-1])
            new_traj = True
            # print("test")

        if "Duration:" in line:
            info = line.strip().split(" ")
            traj_dur.append(float(info[-1]))        
            # print("test")

        if "Received Mats:" in line:
            info = lines[i+1].strip().split(" ")[1:]
            assert len(info) % 18 == 0
            mat_num = len(info) // 18
            for mat_id in range(mat_num):
                coef_mat = np.zeros(shape=(3, 6))
                for element_id in range(18):
                    coef_mat[element_id // 6, element_id % 6] = float(info[mat_id*18+element_id])
                traj_coe.append(coef_mat)
            # print("test")

        if (len(traj_dur) == len(traj_coe)) and (len(traj_dur)==piece_num) and (len(traj_dur)>0) and new_traj:
            traj_dur_list.append(traj_dur)
            traj_coe_list.append(traj_coe)
            new_traj = False

    #region print out trajectories
    # traj_num = len(traj_dur_list)
    # print(traj_num)
    # for traj_id in range(traj_num):
    #     traj_dur = traj_dur_list[traj_id]
    #     traj_coe = traj_coe_list[traj_id]
    #     piece_num = len(traj_dur)
    #     print("+++++++++++++++++++++++++++++")
    #     for piece_id in range(piece_num):
    #         print("Piece ID: {}".format(piece_id))
    #         print("Duration: {}".format(traj_dur[piece_id]))
    #         print("Coef Mat: {}".format(traj_coe[piece_id]))
    #     print("+++++++++++++++++++++++++++++")
    #endregion print out trajectories
    return traj_dur_list, traj_coe_list


class TrajWrapperWrapper(TrajWrapper):
    def __init__(self, traj_dur, traj_coef, scale=None):
        if scale is None:
            config = get_config()
            scale = config.get_trajectory_scale_factor()
        
        self.traj = Trajectory(durations=traj_dur, coeff_mats=traj_coef)
        self.traj.scale_duration(scale)
        self.space_converter = JointEuclidean()


if __name__ == "__main__":
    traj_id = 0 # 
    traj_durations, traj_coef_mats = load_traj_buf()
    assert traj_id < len(traj_durations), "trajectory id exceeds trajectories number"

    # Load scale factor from configuration
    config = get_config()
    scale_factor = config.get_trajectory_scale_factor()
    print(f"Using scale factor: {scale_factor} (from configuration)")
    traj_wrapper = TrajWrapperWrapper(traj_dur=traj_durations[traj_id], traj_coef=traj_coef_mats[traj_id])

    duration = traj_wrapper.get_total_duration()
    print("Total Duration:", duration)

    # Store position and velocity data
    time_points = []
    euc_positions = []
    euc_velocities = []
    joint_positions = []
    joint_velocities = []
    motor_positions = []
    motor_velocities = []

    # Define the desired frequency and time step
    frequency = 20  # Hz
    time_step = 1.0 / frequency # seconds

    # Generate time points with a fixed time step
    t = 0.0
    while t <= duration:
        # Get the expected position and velocity at time t.#####
        euc_pos, euc_vel = traj_wrapper.get_euclidean_state(t) #
        joint_pos, joint_vel = traj_wrapper.get_joint_state(t) #
        motor_pos, motor_vel = traj_wrapper.get_motor_state(t) #
        # Get the expected position and velocity at time t.#####

        time_points.append(t)
        euc_positions.append(euc_pos)
        euc_velocities.append(euc_vel)
        joint_positions.append(joint_pos)
        joint_velocities.append(joint_vel)
        motor_positions.append(motor_pos)
        motor_velocities.append(motor_vel)

        # Print information periodically (adjust the condition as needed)
        if len(time_points) % (frequency * 2) == 0: # Print every 2 seconds of data
             print(f"===== Expected Position and Velocity at Time: {t:.2f} =====")
             print(f"t: {t:.2f}, eucld_pos: {euc_pos}, eucld_vel: {euc_vel}")
             print(f"t: {t:.2f}, joint_pos: {joint_pos}, joint_vel: {joint_vel}")
             print(f"t: {t:.2f}, motor_pos: {motor_pos}, motor_vel: {motor_vel}")


        t += time_step

    # Ensure the last point is included if it's exactly the duration
    if time_points and time_points[-1] < duration: # Check if time_points is not empty before accessing last element
         t = duration
         euc_pos, euc_vel = traj_wrapper.get_euclidean_state(t)
         joint_pos, joint_vel = traj_wrapper.get_joint_state(t)
         motor_pos, motor_vel = traj_wrapper.get_motor_state(t)
         time_points.append(t)
         euc_positions.append(euc_pos)
         euc_velocities.append(euc_vel)
         joint_positions.append(joint_pos)
         joint_velocities.append(joint_vel)
         motor_positions.append(motor_pos)
         motor_velocities.append(motor_vel)

    # Automatically drop the last row from all data arrays
    print(f"Original data length: {len(time_points)} points")
    if len(time_points) > 1:  # Only drop if we have more than 1 point
        time_points = time_points[:-1]
        euc_positions = euc_positions[:-1]
        euc_velocities = euc_velocities[:-1]
        joint_positions = joint_positions[:-1]
        joint_velocities = joint_velocities[:-1]
        motor_positions = motor_positions[:-1]
        motor_velocities = motor_velocities[:-1]
        print(f"After dropping last row: {len(time_points)} points")
    else:
        print("Warning: Only 1 data point available, cannot drop last row")

    # Save data to CSV files with 2 decimal places
    # Euclidean Space
    df_euc_pos = pd.DataFrame(euc_positions, columns=['euc_pos_x', 'euc_pos_y', 'euc_pos_z'])
    df_euc_vel = pd.DataFrame(euc_velocities, columns=['euc_vel_x', 'euc_vel_y', 'euc_vel_z'])
    df_euc = pd.concat([pd.Series(time_points, name='time'), df_euc_pos, df_euc_vel], axis=1)
    # Use float_format='%.4f' to format floats to 2 decimal places
    df_euc.to_csv('euclidean_state_vs_time_uniform_{}.csv'.format(traj_id), index=False, float_format='%.4f')

    # Joint Space
    df_joint_pos = pd.DataFrame(joint_positions, columns=['joint_pos_1', 'joint_pos_2', 'joint_pos_3'])
    df_joint_vel = pd.DataFrame(joint_velocities, columns=['joint_vel_1', 'joint_vel_2', 'joint_vel_3'])
    df_joint = pd.concat([pd.Series(time_points, name='time'), df_joint_pos, df_joint_vel], axis=1)
    # Use float_format='%.4f' to format floats to 2 decimal places
    df_joint.to_csv('joint_state_vs_time_uniform_{}.csv'.format(traj_id), index=False, float_format='%.4f')

    # Motor Space
    df_motor_pos = pd.DataFrame(motor_positions, columns=['motor_pos_1', 'motor_pos_2', 'motor_pos_3'])
    df_motor_vel = pd.DataFrame(motor_velocities, columns=['motor_vel_1', 'motor_vel_2', 'motor_vel_3'])
    df_motor = pd.concat([pd.Series(time_points, name='time'), df_motor_pos, df_motor_vel], axis=1)
    # Use float_format='%.4f' to format floats to 2 decimal places
    df_motor.to_csv('motor_state_vs_time_uniform_{}.csv'.format(traj_id), index=False, float_format='%.4f')

    print("\nExpected position and velocity data saved to:")
    print("  euclidean_state_vs_time_uniform.csv")
    print("  joint_state_vs_time_uniform.csv")
    print("  motor_state_vs_time_uniform.csv")


    # region plot the motor velocities/position alongside time (Optional: comment out if you only need CSV files)
    fig = plt.figure(figsize=(20, 16))
    # create 3 sub plots in fig
    ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)

    for i in range(len(time_points)):
        if i%100 == 0:
            t = time_points[i]
            ax1.scatter(t, motor_positions[i][0], c='b', marker='o', s=6)
            ax2.scatter(t, motor_positions[i][1], c='b', marker='o', s=6)
            ax3.scatter(t, motor_positions[i][2], c='b', marker='o', s=6)

    ax1.set_title('Rotation Motor Position vs Time')
    ax1.set_ylabel('Position (rad)')  # Adjust units
    ax1.grid(True)
    ax2.set_title('Trolley Motor Position vs Time')
    ax2.set_ylabel('Position (rad)')  # Adjust units
    ax2.grid(True)
    ax3.set_title('Lift Motor Position vs Time')
    ax3.set_ylabel('Position (rad)')  # Adjust units
    ax3.set_xlabel('Time (s)')  # Adjust units
    ax3.grid(True)

    # plt.savefig("frame_trans/data/pos_vs_t_uniform.png") # Added _uniform to the filename
    plt.show() # Uncomment this line to display the plot
    # endregion plot the motor velocities alongside time

    # region plot the pos of shape (N, 3) on a 3D canvas (Optional: comment out if you only need CSV files)
    fig = plt.figure(figsize=(20, 16))
    ax = fig.add_subplot(111, projection='3d')
    if euc_positions: # Check if euc_positions is not empty before plotting
        euc_positions_np = np.array(euc_positions) # Convert list to numpy array for plotting
        ax.scatter(euc_positions_np[:, 0], euc_positions_np[:, 1], euc_positions_np[:, 2], marker='o', s=6, c='g', label='Position')

    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('Trajectory in Euclidean Space (Uniform Time Steps)') # Added description
    plt.show()
    # endregion
