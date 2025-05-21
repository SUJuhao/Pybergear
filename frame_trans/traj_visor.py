import os
import sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from joint_euclidean import JointEuclidean
from poly_nominal_traj import Trajectory
from traj_scripts import TrajWrapper

from mpl_toolkits.mplot3d import Axes3D
import numpy as np
from matplotlib import pyplot as plt


def visualize_traj_in_euc():
    traj_wrapper = TrajWrapper(scale=50.)
    duration = traj_wrapper.get_total_duration()
    points_num = 100

    time_points     = np.zeros(points_num, )
    euc_positions   = np.zeros(shape=(points_num, 3))
    euc_velocities  = np.zeros(shape=(points_num, 3))
    joint_positions = np.zeros(shape=(points_num, 3))
    joint_velocities = np.zeros(shape=(points_num, 3))
    motor_positions  = np.zeros(shape=(points_num, 3))
    motor_velocities = np.zeros(shape=(points_num, 3))

    for i in range(points_num):
        t = i / (points_num-1) * duration
        # Get the expected position and velocity at time t.#####
        euc_pos, euc_vel = traj_wrapper.get_euclidean_state(t) #
        joint_pos, joint_vel = traj_wrapper.get_joint_state(t) #
        motor_pos, motor_vel = traj_wrapper.get_motor_state(t) #
        # Get the expected position and velocity at time t.#####
        
        time_points[i] = t
        euc_positions[i] = euc_pos
        euc_velocities[i] = euc_vel
        joint_positions[i] = joint_pos
        joint_velocities[i] = joint_vel
        motor_positions[i] = motor_pos
        motor_velocities[i] = motor_vel

    # region create a 3D plot in euclidean space
    fig = plt.figure(figsize=(20, 16))
    ax = fig.add_subplot(111, projection='3d')
    ax.scatter(euc_positions[:, 0], euc_positions[:, 1], euc_positions[:, 2], label='Trajectory', color='b')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    plt.title('3D Trajectory')
    plt.savefig("frame_trans/data/euc_pos_trajectory.png") # Added _uniform to the filename
    plt.show()
    # endregion create a 3D plot in euclidean space

    # region create a 2D plot in joint space to show the position
    fig = plt.figure(figsize=(20, 16))
    # create 3 sub plots in fig
    ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)
    ax1.scatter(time_points, joint_positions[:, 0], c='b', marker='o', s=6)
    ax2.scatter(time_points, joint_positions[:, 1], c='b', marker='o', s=6)
    ax3.scatter(time_points, joint_positions[:, 2], c='b', marker='o', s=6)
    ax1.set_title('Rotation Joint Position vs Time')
    ax1.set_ylabel('Position (rad)')  # Adjust units
    ax1.grid(True)
    ax2.set_title('Trolley Joint Position vs Time')
    ax2.set_ylabel('Position (m)')  # Adjust units
    ax2.grid(True)
    ax3.set_title('Lift Joint Position vs Time')
    ax3.set_ylabel('Position (m)')  # Adjust units
    ax3.set_xlabel('Time (s)')  # Adjust units
    ax3.grid(True)
    plt.savefig("frame_trans/data/joint_pos_vs_t_uniform.png") # Added _uniform to the filename
    plt.show() # Uncomment this line to display the plot
    # endregion create a 2D plot in joint space to show the position


    # region plot the motor velocities alongside time
    fig = plt.figure(figsize=(20, 16))
    # create 3 sub plots in fig
    ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)
    ax1.scatter(time_points, motor_velocities[:, 0], c='b', marker='o', s=6)
    ax2.scatter(time_points, motor_velocities[:, 1], c='b', marker='o', s=6)
    ax3.scatter(time_points, motor_velocities[:, 2], c='b', marker='o', s=6)
    ax1.set_title('Rotation Motor Velocity vs Time')
    ax1.set_ylabel('Velocity (rad)')  # Adjust units
    ax1.grid(True)
    ax2.set_title('Trolley Motor Velocity vs Time')
    ax2.set_ylabel('Velocity (rad)')  # Adjust units
    ax2.grid(True)
    ax3.set_title('Lift Motor Velocity vs Time')
    ax3.set_ylabel('Velocity (rad)')  # Adjust units
    ax3.set_xlabel('Time (s)')  # Adjust units
    ax3.grid(True)
    plt.savefig("frame_trans/data/motor_vel_vs_t_uniform.png") # Added _uniform to the filename
    plt.show()
    # create a 2D plot in motor space to show the velocities

    # region plot the motor velocities alongside time
    fig = plt.figure(figsize=(20, 16))
    # create 3 sub plots in fig
    ax1, ax2, ax3 = fig.subplots(3, 1, sharex=True)
    ax1.scatter(time_points, motor_positions[:, 0], c='b', marker='o', s=6)
    ax2.scatter(time_points, motor_positions[:, 1], c='b', marker='o', s=6)
    ax3.scatter(time_points, motor_positions[:, 2], c='b', marker='o', s=6)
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
    plt.savefig("frame_trans/data/motor_pos_vs_t_uniform.png") # Added _uniform to the filename
    plt.show()
    # create a 2D plot in motor space to show the velocities


if __name__ == "__main__":
    visualize_traj_in_euc()
