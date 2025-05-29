import numpy as np
import os
import sys

# Add parent directory to path for config_loader import
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from config_loader import get_config


class JointEuclidean:
    def __init__(self):
        """ euclidean space <==> joint space <==> motor space """
        # Load parameters from configuration
        config = get_config()
        self.joint_start = config.get_joint_start()
        self.gear_ratio = config.get_gear_ratio()

    def pos_euclidean_to_joint(self, euc_pos: np.ndarray) -> np.ndarray:
        """
        Convert Euclidean position to joint angles.
        :param euc_pos: A 3D numpy array representing the Euclidean position.
        :return: A numpy array of joint angles.
        """
        # Calculate the joint angles based on the Euclidean position
        joint_pos = np.zeros(3)
        joint_pos[0] = np.arctan2(euc_pos[1], euc_pos[0]) - self.joint_start[0]
        joint_pos[1] = np.sqrt(euc_pos[0]**2 + euc_pos[1]**2) - self.joint_start[1]
        joint_pos[2] = self.joint_start[2] - euc_pos[2] # in case of sigularity
        return joint_pos

    def pos_joint_to_euclidean(self, joint_pos: np.ndarray) -> np.ndarray:
        """
        Convert joint angles to Euclidean position.
        :param joint_pos: A numpy array of joint angles.
        :return: A 3D numpy array representing the Euclidean position.
        """
        # Calculate the Euclidean position based on the joint angles
        euc_pos = np.zeros(3)
        euc_pos[0] = (joint_pos[1] + self.joint_start[1]) * np.cos(joint_pos[0] + self.joint_start[0])
        euc_pos[1] = (joint_pos[1] + self.joint_start[1]) * np.sin(joint_pos[0] + self.joint_start[0])
        euc_pos[2] = self.joint_start[2] - joint_pos[2]
        return euc_pos

    def vel_joint_to_euclidean(self, joint_pos:np.ndarray, joint_vel: np.ndarray) -> np.ndarray:
        """
        Convert joint velocities to Euclidean velocity.
        :param joint_vel: A numpy array of joint velocities.
        :return: A 3D numpy array representing the Euclidean velocity.
        """
        # Calculate the Euclidean velocity based on the joint velocities
        euc_vel = np.zeros(3)
        
        euc_vel[0] = joint_vel[1] * np.cos(joint_pos[0]+self.joint_start[0]) \
                   - joint_vel[0] * np.sin(joint_pos[0]+self.joint_start[0]) * (joint_pos[1] + self.joint_start[1])
        
        euc_vel[1] = joint_vel[1] * np.sin(joint_pos[0]+self.joint_start[0]) \
                   + joint_vel[0] * np.cos(joint_pos[0]+self.joint_start[0]) * (joint_pos[1] + self.joint_start[1])
        
        euc_vel[2] = -joint_vel[2]
        
        return euc_vel

    def vel_euclidean_to_joint(self, euc_pos: np.ndarray, euc_vel: np.ndarray) -> np.ndarray:
        """
        Convert Euclidean velocity to joint velocities.
        :param euc_vel: A 3D numpy array representing the Euclidean velocity.
        :return: A numpy array of joint velocities.
        """
        joint_pos = self.pos_euclidean_to_joint(euc_pos)
        # Calculate the joint velocities based on the Euclidean velocity
        joint_vel = np.zeros(3)
        joint_vel[0] = (euc_vel[1]* np.cos(joint_pos[0] + self.joint_start[0]) - euc_vel[0] * np.sin(joint_pos[0] + self.joint_start[0])) / (joint_pos[1] + self.joint_start[1])
        joint_vel[1] = euc_vel[0] * np.cos(joint_pos[0] + self.joint_start[0]) + euc_vel[1] * np.sin(joint_pos[0] + self.joint_start[0])
        joint_vel[2] = -euc_vel[2]
        return joint_vel

    def joint_to_motor(self, joint_pos: np.ndarray, joint_vel: np.ndarray) -> np.ndarray:
        """
        Convert joint angles to motor angles.
        :param joint_pos: A numpy array of joint angles.
        :param joint_vel: A numpy array of joint velocities.
        :return: A numpy array of motor angles and velociies.
        """
        # Convert joint angles to motor angles
        motor_pos = joint_pos / self.gear_ratio
        motor_vel = joint_vel / self.gear_ratio
        return motor_pos, motor_vel

    def motor_to_joint(self, motor_pos: np.ndarray, motor_vel: np.ndarray) -> np.ndarray: 
        """
        Convert motor angles to joint angles.
        :param motor_pos: A numpy array of motor angles.
        :param motor_vel: A numpy array of motor velocities.
        :return: A numpy array of joint angles and velocities.
        """
        # Convert motor angles to joint angles
        joint_pos = motor_pos * self.gear_ratio
        joint_vel = motor_vel * self.gear_ratio
        return joint_pos, joint_vel


if __name__ == "__main__":
    joint_euclidean = JointEuclidean()
    #------------------------------------
    joint_pos = np.array([0.0, 1.0, 0.0])
    joint_vel = np.array([1.2, 0.5, 0.0])
    print("Joint Position:", joint_pos)
    print("Joint Velocity:", joint_vel)
    #------------------------------------
    euc_pos = joint_euclidean.pos_joint_to_euclidean(joint_pos)
    euc_vel = joint_euclidean.vel_joint_to_euclidean(joint_pos, joint_vel)
    print("Euclidean Position:", euc_pos)
    print("Euclidean Velocity:", euc_vel)
    #------------------------------------
    joint_pos = joint_euclidean.pos_euclidean_to_joint(euc_pos)
    joint_vel = joint_euclidean.vel_euclidean_to_joint(euc_pos, euc_vel)
    print("Joint Position:", joint_pos)
    print("Joint Velocity:", joint_vel)
