import numpy as np

from bravo7.dh_params import A, ALPHA, D, DELTA, N_JOINTS

#Homogeneous transformation A_i from frame i to frame i-1.
def dh_matrix(a, alpha, d, theta):
    cos_theta = np.cos(theta)
    sin_theta = np.sin(theta)
    cos_alpha = np.cos(alpha)
    sin_alpha = np.sin(alpha)
    return np.array([
        [cos_theta, -sin_theta * cos_alpha,  sin_theta * sin_alpha, a * cos_theta],
        [sin_theta,  cos_theta * cos_alpha, -cos_theta * sin_alpha, a * sin_theta],
        [0.0,      sin_alpha,       cos_alpha,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])

#Poses T_i^0 of all frames, i = 0 ... 6, for the joint angles q (6 values, J1 ... J6, rad).
#Returns a list of 7 matrices 4x4: [T_0^0 = I, T_1^0, ..., T_6^0].
def fk_frames(q):

    q = np.asarray(q, dtype=float)
    #Needs exactly 6 joint angles
    if q.shape != (N_JOINTS,):
        raise ValueError(f"q must have {N_JOINTS} values, got shape {q.shape}")
    #The DH zero does not coincide with the simulator zero 
    # Example: q1 = 30 deg. q is sent to the simulator, which moves the joint 30 deg from its own zero.
    # The FK receives the same q and converts it internally: theta_1 = 90 + 30 = 120 deg.
    theta = DELTA + q
    frames = [np.eye(4)]
    #Do the Homogeneous transformation A_i for each joint and
    #Multiply them to obtain the tool frame in frame 0
    for i in range(N_JOINTS):
        frames.append(frames[-1] @ dh_matrix(A[i], ALPHA[i], D[i], theta[i]))
    return frames


def fk(q):
    #Return the Tool frame in frame 0
    return fk_frames(q)[-1]
