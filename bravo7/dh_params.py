import numpy as np

#DH table values
A = np.array([0.0460, 0.2896, 0.0408, 0.0408, 0.040708, 0.000144])   # a_i, link length (m)
ALPHA = np.radians([-90.0, 0.0, -90.0, -90.0, -90.0, 0.0])           # alpha_i, link twist (rad)
D = np.array([0.1427, 0.0, -0.00205, 0.1997, -0.00045, 0.3436])      # d_i, link offset (m)
DELTA = np.radians([90.0, -91.03, -88.97, 180.0, 180.0, 0.0])        # delta_i = theta_i at q = 0 (rad)

#Not counting with the gripper joint
N_JOINTS = 6

# Names of J1 to J6 in the simulator (it numbers the joints from the gripper, joint1, to the base, joint7)
SIM_JOINT_NAMES = ("joint7", "joint6", "joint5", "joint4", "joint3", "joint2")
SIM_GRIPPER_NAME = "joint1"

# Limits of q_i in the simulator (rad)
Q_MIN = np.radians([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
Q_MAX = np.radians([350.0, 180.0, 180.0, 350.0, 180.0, 360.0])
