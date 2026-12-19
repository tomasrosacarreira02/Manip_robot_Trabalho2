import numpy as np

from bravo7.dh_params import A, D, DELTA, N_JOINTS, Q_MAX, Q_MIN
from bravo7.fk import fk, fk_frames
from bravo7.jacobian import jacobian

#L_3 is the distance from o_2 to W
#sqrt(a_3² + d_4²)
L3 = np.sqrt(A[2]**2 + D[3]**2)
#theta_3' is the constant angle between a_3 and L_3
THETA3_P = np.arccos(A[2] / L3)

#Numerical refinement (Section 4.3)
#lambda: damping constant of the DLS step
DLS_LAMBDA = 0.01
#Tolerances: eps_p for the position error (m), eps_o for the orientation error (rad)
EPS_P = 1e-5
EPS_O = 1e-5
#N_max: maximum number of iterations
N_MAX = 100

#Singular configurations (Section 4.2): a solution is near a singularity if the smallest singular value of J
#is below this value
SIGMA_MIN_SINGULAR = 1e-3
#Rounding margin on the joint limits (rad)
LIMIT_TOL = 1e-6


#Wrist centre W from the desired pose of the tool T_d.
def wrist_centre(T_d):
    # p_d is the 4th column of T_d, without the last row
    p_d = T_d[:3, 3]
    # z_d and x_d are the 3rd and 1st columns of R_d
    z_d = T_d[:3, 2]
    x_d = T_d[:3, 0]
    # Move back from the TCP. d_6 along z_6 and a_6 along x_6
    #p_d − d_6 z_d − a_6 x_d,
    return p_d - D[5] * z_d - A[5] * x_d


#theta_1, theta_2, theta_3 (rad) of the ideal arm that place the wrist centre at W.
#Returns None if W is too close to the axis z_0 (Table 5).
def position_angles(W):
    x_c, y_c, z_c = W
    a1, a2 = A[0], A[1]
    d1, d3 = D[0], D[2]

    # Joint J1
    # distance from z_0 to W in the top view
    #sqrt(x_c² + y_c²)
    d = np.sqrt(x_c**2 + y_c**2)
    # UNREACHABLE. W too close to the axis z_0. 
    if d < abs(d3):
        return None
    #angle between x_0 and the line from z_0 to W
    theta = np.arctan2(y_c, x_c)
    # theta_1'
    theta1_p = np.arcsin(abs(d3) / d)
    #The value for theta1
    theta1 = theta + theta1_p

    # Joint J2 
    # horizontal distance from z_0 to W, in the plane of the arm
    r = np.sqrt(d**2 - d3**2)
    # distance from o_1 to W (D in the report)
    D_w = np.sqrt((r - a1)**2 + (z_c - d1)**2)
    #angle of that line with x_1
    gamma = np.arctan2(z_c - d1, r - a1)
    # W out of reach of the ideal arm (D > a_2 + L_3 or D < |a_2 - L_3|) is not rejected: the real arm can reach
    # farther, because of the wrist offsets a_4 and a_5. The clip then gives the ideal arm stretched (or folded)
    # towards W, used as initial guess of the refinement, which decides if the pose is reachable (Section 4.2)
    #law of cosines in the triangle o_1, o_2, W
    theta2_p = np.arccos(np.clip((a2**2 + D_w**2 - L3**2) / (2 * a2 * D_w), -1.0, 1.0))
    #-theta_2 = gamma + theta_2'
    theta2 = -(gamma + theta2_p)

    # Joint J3
    #interior angle at o_2 of the triangle o_1, o_2, W
    beta = np.arccos(np.clip((a2**2 + L3**2 - D_w**2) / (2 * a2 * L3), -1.0, 1.0))
    # theta_3 + theta_3' + beta = pi
    theta3 = np.pi - beta - THETA3_P

    return np.array([theta1, theta2, theta3])


#theta_4, theta_5, theta_6 (rad) of the wrist, for the desired orientation R_d (3x3) of the tool,
#once theta_1, theta_2, theta_3 are known.
def wrist_angles(theta123, R_d):
    # R_3^0: rotation part of T_3^0 = A_1 A_2 A_3, computed with the FK
    # q = theta - delta for J1 J2 J3. q_4, q_5, q_6 do not change T_3^0
    q = np.zeros(N_JOINTS)
    q[:3] = theta123 - DELTA[:3]
    #Compute FK for the angles 1, 2 and 3
    f_k=fk_frames(q)
    #R_3^0
    R3 = f_k[3][:3, :3]
    # R_6^3 = (R_3^0)^-1 R_d = (R_3^0)^T R_d
    R = R3.T @ R_d
    #The necessary elements r_ij
    r13, r23, r33 = R[0, 2], R[1, 2], R[2, 2]
    r31, r32 = R[2, 0], R[2, 1]

    # Angle theta_5, Section 4.1 of the report
    theta5 = np.arctan2(-np.sqrt(r13**2 + r23**2), -r33)
    # Angle theta_4, Section 4.1 of the report
    theta4 = np.arctan2(r23, r13)
    # Angle theta_6, Section 4.1 of the report
    theta6 = np.arctan2(-r32, r31)

    return np.array([theta4, theta5, theta6])



#Joint angles q (rad) brought into [0, 360) deg, adding 2*pi when needed.
def wrap_angles(q):
    q = np.mod(q, 2 * np.pi)
    # A value just below 360 deg is the same position as 0 (rounding)
    q[q > 2 * np.pi - 1e-9] = 0.0
    return q


#Joint angles q (6 values, rad) of the ideal arm that place the wrist centre at W with the tool orientation R_d
#(equations of J1 ... J6, Section 4.1). Returns None if W is too close to the axis z_0 (Table 5).
def ideal_arm_angles(W, R_d):
    # theta_1, theta_2, theta_3
    theta123 = position_angles(W)
    if theta123 is None:
        return None
    # theta_4, theta_5, theta_6
    theta456 = wrist_angles(theta123, R_d)
    #Join all together
    theta = np.concatenate([theta123, theta456])
    # q_i = theta_i - delta_i
    q = theta - DELTA
    q=wrap_angles(q)
    return q


#Approximate closed-form solution q_0 (6 values, rad) of Section 4.1 for the desired pose of the tool T_d (4x4),
#with one correction of the wrist centre for the wrist offsets a_4 and a_5.
#Returns None if the pose cannot be reached (Table 5).
def ik_closed_form(T_d):
    # Wrist centre W from the desired pose, R_d is the rotation part of T_d
    W = wrist_centre(T_d)
    R_d=T_d[:3, :3]
    # First solution of the ideal arm
    q = ideal_arm_angles(W, R_d)
    if q is None:
        return None
    # Correction of W. Offset Delta between the real wrist centre o_5 and the point o_3 + d_4 z_3
    # that the ideal arm places at W, computed with the FK of the real arm for this q
    f_k = fk_frames(q)
    #Extract the ideal values
    o3, z3 = f_k[3][:3, 3], f_k[3][:3, 2]
    o5 = f_k[5][:3, 3]
    #Calculate the difference between the real wrist and the ideal one to improve the initial guess
    Delta = o5 - (o3 + D[3] * z3)
    # Second solution of the ideal arm, for W' = W - Delta, so that the real o_5 falls on W
    q_corrected = ideal_arm_angles(W - Delta, R_d)
    if q_corrected is None:
        return q
    return q_corrected


#Pose error e = [e_p; e_o] (6 values: m and rad) between the desired pose T_d and the pose of the tool
#for the joint angles q, with the forward kinematics of the real arm (Section 4.3).
def pose_error_vector(T_d, q):
    # Pose of the tool for the current joint angles q (q_0 first, then the q of each iteration)
    T = fk(q)
    #Positions are in the fourth column excluding the last row
    #p_d the position desired
    p_d=T_d[:3, 3]
    #p_q the current position
    p_q=T[:3, 3]
    # Position error. e_p = p_d - p(q)
    e_p = p_d - p_q
    #R_d the rotation matrix of the desired pose
    R_d=T_d[:3, :3]
    #R_q the rotation matrix of the current pose
    R_q=T[:3, :3]
    # Rotation still missing. R_e = R_d R(q)^T
    R_e = R_d @ R_q.T
    # Orientation error e_o = r sin(vartheta), read from the elements of R_e outside the diagonal
    e_o = 0.5 * np.array([R_e[2, 1] - R_e[1, 2],
                          R_e[0, 2] - R_e[2, 0],
                          R_e[1, 0] - R_e[0, 1]])
    # Same order as the rows of the Jacobian
    return np.concatenate([e_p, e_o])


#Numerical refinement of Section 4.3 (damped least squares), starting from q0 (6 values, rad).
#Returns (q, converged, number of iterations). Converged is False if the error is still above the tolerances
#after N_MAX iterations.
def ik_refine(T_d, q0):
    # Step 1. Start from q = q_0, the closed-form solution
    q = np.array(q0, dtype=float)
    I = np.eye(N_JOINTS)
    for n in range(N_MAX):
        # Step 2. Pose error e = [e_p; e_o]
        e = pose_error_vector(T_d, q)
        e_p, e_o = e[:3], e[3:]
        #Verify if the "good" stop condition is satisfied, errors below the threshold
        if np.linalg.norm(e_p) < EPS_P and np.linalg.norm(e_o) < EPS_O:
            # Step 5. Bring each q_i into [0, 360) deg (the joint limits are checked in ik)
            return wrap_angles(q), True, n
        # Step 3. DLS step, delta_q = (J^T J + lambda^2 I)^-1 J^T e, and update q
        J = jacobian(q)
        delta_q = np.linalg.inv(J.T @ J + DLS_LAMBDA**2 * I) @ J.T @ e
        q = q + delta_q
    # Step 4. Bad stop condition. UNREACHABLE. N_MAX iterations without reaching the tolerances. 
    return wrap_angles(q), False, N_MAX


#Inverse kinematics of the Bravo 7 for the desired pose of the tool T_d (4x4): closed-form solution
#(Section 4.1), numerical refinement (Section 4.3), joint limits and singular configurations (Section 4.2).
#Returns (q, status, sigma_min):
#  q          joint angles (6 values, rad), None if there is no solution
#  status     "ok", "near singular", "unreachable" or "outside joint limits"
#  sigma_min  smallest singular value of J(q), None if there is no solution
def ik(T_d):
    # Closed-form solution q_0 of the ideal arm (None only if W is too close to the axis z_0)
    q0 = ik_closed_form(T_d)
    if q0 is None:
        return None, "unreachable", None
    # Numerical refinement with the real arm. UNREACHABLE if it does not converge
    q, converged, n = ik_refine(T_d, q0)
    if not converged:
        return None, "unreachable", None
    # Joint limits (Table 5)
    if np.any(q < Q_MIN - LIMIT_TOL) or np.any(q > Q_MAX + LIMIT_TOL):
        return None, "outside joint limits", None
    # Singular configurations: smallest singular value of J (Section 4.2)
    sigma_min = np.linalg.svd(jacobian(q), compute_uv=False)[-1]
    if sigma_min < SIGMA_MIN_SINGULAR:
        return q, "near singular", sigma_min
    return q, "ok", sigma_min
