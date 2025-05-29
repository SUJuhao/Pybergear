import os
import sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from mpl_toolkits.mplot3d import Axes3D
from joint_euclidean import JointEuclidean
from poly_nominal_traj import Trajectory
from config_loader import get_config
import numpy as np
from matplotlib import pyplot as plt
import pandas as pd # Import pandas library for handling CSV files

#region example trajectory parameters
durations = [1.07487, 3.48842, 0.423896, 1.2739]

coeff_mats = [
    np.array([
        [-0.0520747,   0.249244,  -0.36718, 0, 0,      0],
        [-0.0480715,   0.223214, -0.317587, 0, 0, -0.425],
        [0.00468929, -0.0212191, 0.0276983, 0, 0,    0.7]
    ]),
    np.array([
        [  0.00381382, -0.0306233,    0.102798,    -0.10292, -0.382119, -0.197998],
        [  0.00427368, -0.0351395,   0.0867233,  -0.0737358, -0.312815, -0.590415],
        [-0.000674803,  0.0039828, -0.00935518, 0.000457865, 0.0218969,  0.712801]
    ]),
    np.array([
        [ -0.223676,   0.0358976,   0.139596,  0.355943,   0.27663, -0.984288],
        [-0.0703898,   0.0394024,   0.116465, 0.0823683, -0.463666,  -1.89341],
        [ 0.0633645, -0.00778718, -0.0358977, -0.093104, -0.139793,  0.638828]
    ]),
    np.array([
        [  0.224185, -0.438179, -0.201454,   0.401797,  0.628474, -0.794337],
        [ 0.0306002, -0.109787, 0.0567934,   0.219341, -0.330412,  -2.06598],
        [-0.0667743,  0.126513, 0.0647566, -0.0988862,  -0.23022,  0.560722]
    ])
]
#endregion example trajectory parameters

class TrajWrapper:
    def __init__(self, scale=None):
        # Load scale factor from configuration if not provided
        if scale is None:
            config = get_config()
            scale = config.get_trajectory_scale_factor()
        
        self.traj = Trajectory(durations=durations, coeff_mats=coeff_mats)
        self.traj.scale_duration(scale)   # scale the duration of the trajectory
        self.space_converter = JointEuclidean()

    def get_total_duration(self):
        return self.traj.get_total_duration()

    def get_euclidean_state(self, t):
        """ Get the expected Euclidean position and velocity at time t."""
        euc_pos = self.traj.get_pos(t)
        euc_vel = self.traj.get_vel(t)
        return euc_pos, euc_vel

    def get_joint_state(self, t):
        """ Get the expected Joint position and velocity at time t."""
        euc_pos, euc_vel = self.get_euclidean_state(t)
        joint_pos = self.space_converter.pos_euclidean_to_joint(euc_pos)
        joint_vel = self.space_converter.vel_euclidean_to_joint(euc_pos, euc_vel)
        return joint_pos, joint_vel

    def get_motor_state(self, t):
        """ Get the expected Motor position and velocity at time t."""
        joint_pos, joint_vel = self.get_joint_state(t)
        motor_pos, motor_vel = self.space_converter.joint_to_motor(joint_pos, joint_vel)
        return motor_pos, motor_vel


if __name__ == "__main__":
    # Load scale factor from configuration
    config = get_config()
    scale_factor = config.get_trajectory_scale_factor()
    print(f"Using scale factor: {scale_factor} (from configuration)")
    
    traj_wrapper = TrajWrapper(scale=scale_factor)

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
    df_euc.to_csv('euclidean_state_vs_time_uniform.csv', index=False, float_format='%.4f')

    # Joint Space
    df_joint_pos = pd.DataFrame(joint_positions, columns=['joint_pos_1', 'joint_pos_2', 'joint_pos_3'])
    df_joint_vel = pd.DataFrame(joint_velocities, columns=['joint_vel_1', 'joint_vel_2', 'joint_vel_3'])
    df_joint = pd.concat([pd.Series(time_points, name='time'), df_joint_pos, df_joint_vel], axis=1)
    # Use float_format='%.4f' to format floats to 2 decimal places
    df_joint.to_csv('joint_state_vs_time_uniform.csv', index=False, float_format='%.4f')

    # Motor Space
    df_motor_pos = pd.DataFrame(motor_positions, columns=['motor_pos_1', 'motor_pos_2', 'motor_pos_3'])
    df_motor_vel = pd.DataFrame(motor_velocities, columns=['motor_vel_1', 'motor_vel_2', 'motor_vel_3'])
    df_motor = pd.concat([pd.Series(time_points, name='time'), df_motor_pos, df_motor_vel], axis=1)
    # Use float_format='%.4f' to format floats to 2 decimal places
    df_motor.to_csv('motor_state_vs_time_uniform.csv', index=False, float_format='%.4f')

    print("\nExpected position and velocity data saved to:")
    print("  euclidean_state_vs_time_uniform.csv")
    print("  joint_state_vs_time_uniform.csv")
    print("  motor_state_vs_time_uniform.csv")


    # region plot the motor velocities/position alongside time (Optional: comment out if you only need CSV files)
    # fig = plt.figure(figsize=(20, 16))
    # # create 3 sub plots in fig
    # ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)

    # for i in range(len(time_points)):
    #     t = time_points[i]

    #     ax1.scatter(t, motor_positions[i][0], c='b', marker='o', s=6)
    #     ax2.scatter(t, motor_positions[i][1], c='b', marker='o', s=6)
    #     ax3.scatter(t, motor_positions[i][2], c='b', marker='o', s=6)

    # ax1.set_title('Rotation Motor Position vs Time')
    # ax1.set_ylabel('Position (rad)')  # Adjust units
    # ax1.grid(True)
    # ax2.set_title('Trolley Motor Position vs Time')
    # ax2.set_ylabel('Position (rad)')  # Adjust units
    # ax2.grid(True)
    # ax3.set_title('Lift Motor Position vs Time')
    # ax3.set_ylabel('Position (rad)')  # Adjust units
    # ax3.set_xlabel('Time (s)')  # Adjust units
    # ax3.grid(True)

    # plt.savefig("frame_trans/data/pos_vs_t_uniform.png") # Added _uniform to the filename
    # # plt.show() # Uncomment this line to display the plot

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
    # plt.show()
    # endregion
