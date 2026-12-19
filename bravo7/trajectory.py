import time

import numpy as np

from bravo7.dh_params import N_JOINTS, Q_MAX, Q_MIN
from bravo7.fk import fk
from bravo7.ik import DLS_LAMBDA, ik, pose_error_vector
from bravo7.jacobian import jacobian

#Parameters of the trajectories (Section 5), chosen by the user
#V_nom: nominal speed of the TCP (m/s)
V_NOM = 0.05
#K_n: gain of the correction of the deviation from the path (1/s)
K_N = 1.0
#K_o: gain of the correction of the orientation error (1/s)
K_O = 1.0
#Delta_t: control period (s)
DT = 0.05
#P_f,thresh: the trajectory ends when the TCP is closer than this to P_f (m)
PF_THRESH = 0.002
#Final phase (Section 5.1.4): the orientation error must also be below 0.1 deg, and it lasts at most this time (s)
ORIENT_THRESH = np.radians(0.1)
FINAL_TIME_MAX = 3.0
#Circle: largest distance (m) from P_i to the plane of the circle accepted as u_ci . n = 0 (Section 5.2.1)
PLANE_TOL = 1e-3
#Joint-space motion (Section 6.1): speed of the joint that moves the most (rad/s), and the motion ends when no
#measured joint angle changes by more than SETTLE_TOL (rad) during SETTLE_TIME (s), or after JOINT_TIMEOUT (s)
Q_DOT_MAX = np.radians(30.0)
SETTLE_TOL = np.radians(0.05)
SETTLE_TIME = 0.5
JOINT_TIMEOUT = 15.0


#Matrix R(angle, r) 3X3 of a rotation of an angle about the unit axis r = [r_x, r_y, r_z].
#Rodrigues' rotation formula in matrix form, with c = cos(angle) and s = sin(angle):
#      | c + (1-c) r_x^2           (1-c) r_x r_y - s r_z     (1-c) r_x r_z + s r_y |
#  R = | (1-c) r_x r_y + s r_z     c + (1-c) r_y^2           (1-c) r_y r_z - s r_x |
#      | (1-c) r_x r_z - s r_y     (1-c) r_y r_z + s r_x     c + (1-c) r_z^2       |
def rotation_matrix(angle, r):
    rx, ry, rz = r
    c = np.cos(angle)
    s = np.sin(angle)
    return np.array([
        [c + (1 - c) * rx**2,          (1 - c) * rx * ry - s * rz,   (1 - c) * rx * rz + s * ry],
        [(1 - c) * rx * ry + s * rz,   c + (1 - c) * ry**2,          (1 - c) * ry * rz - s * rx],
        [(1 - c) * rx * rz - s * ry,   (1 - c) * ry * rz + s * rx,   c + (1 - c) * rz**2],
    ])


#Angle vartheta (rad) and axis r of a rotation matrix R.
def angle_axis(R):
    # vartheta = arccos((R(1,1) + R(2,2) + R(3,3) - 1) / 2) (clip only removes rounding errors)
    vartheta = np.arccos(np.clip((R[0, 0] + R[1, 1] + R[2, 2] - 1.0) / 2.0, -1.0, 1.0))
    if np.sin(vartheta) < 1e-9:
        #For a null rotation the axis is arbitrary (sin(vartheta) = 0) and z is returned.
        return 0.0, np.array([0.0, 0.0, 1.0])
    # r = 1 / (2 sin(vartheta)) [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)]
    r = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * np.sin(vartheta))
    return vartheta, r


#Linear velocity v (m/s) of the TCP along the line from P_i to P_f (Section 5.1.1).
#Also returns u_n, the deviation from the TCP P_r to the line for the performance, and |u_in|, the length travelled along the line
def line_velocity(P_r, P_i, P_f, v_nom=V_NOM, k_n=K_N):
    # u_if = P_f - P_i
    u_if = P_f - P_i
    # u_ir = P_r - P_i, vector from P_i to the TCP
    u_ir = P_r - P_i
    # u_in = (u_if/|u_if| . u_ir) u_if/|u_if|, projection of u_ir onto the line, and P_n = P_i + u_in
    u_in = ((u_if / np.linalg.norm(u_if)) @ u_ir) * (u_if / np.linalg.norm(u_if))
    P_n = P_i + u_in
    # u_n = P_n - P_r, deviation from the TCP to the line
    u_n = P_n - P_r
    # v = u_if/|u_if| V_nom + K_n u_n
    v = (u_if / np.linalg.norm(u_if)) * v_nom + k_n * u_n
    return v, u_n, ((u_if / np.linalg.norm(u_if)) @ u_ir)


#Linear velocity v (m/s) of the TCP along the circle of centre C, unit normal n and radius R (Section 5.2.2).
#Also returns u_n, the deviation from the TCP P_r to the circle (u_n for performance evaluation), and u_r.
def circle_velocity(P_r, C, n, R, v_nom=V_NOM, k_n=K_N):
    # u_cr = P_r - C, vector from the centre to the TCP
    u_cr = P_r - C
    # u_cr' = u_cr - (u_cr . n) n, projection onto the plane of the circle
    u_cr_p = u_cr - (u_cr @ n) * n
    # u_r = u_cr' / |u_cr'|
    u_r = u_cr_p / np.linalg.norm(u_cr_p)
    # u_t = n x u_r, tangent at P_n in the direction of increasing alpha
    u_t = np.cross(n, u_r)
    # P_n = C + R u_r, closest point of the circle, and u_n = P_n - P_r
    P_n = C + R * u_r
    u_n = P_n - P_r
    # v = V_nom u_t + K_n u_n
    v = v_nom * u_t + k_n * u_n
    return v, u_n, u_r


#Angle phi (rad) from u_ci to u_r, measured counter-clockwise about n, between -180 and 180 deg (Section 5.2.3).
#Calculates the angle of the arc already done at the moment
def swept_angle(u_ci, u_r, n):
    # u_ci . u_r = R cos(phi)
    R_cos = u_ci @ u_r
    # (u_ci x u_r) . n = R sin(phi)
    R_sin = np.cross(u_ci, u_r) @ n
    # phi = atan2(R sin(phi), R cos(phi))
    return np.arctan2(R_sin, R_cos)


#Angular velocity omega (rad/s) of the tool: nominal term omega_nom plus K_o e_o, with e_o the orientation error
#of Section 4.3 between R_d and the current orientation R(q) (Section 5.1.2).
#omega_nom = vartheta (ds/dt) r, the rotation from R_i to R_f made at the rate at which the path is travelled.
#Only ds/dt depends on the path, so omega_nom is computed by each trajectory and passed here:
#  line   (Section 5.1.2): s = |u_in| / |u_if|, ds/dt = V_nom / |u_if|,     omega_nom = vartheta V_nom / |u_if| r
#  circle (Section 5.2.3): s = phi / alpha,     ds/dt = V_nom / (R alpha), omega_nom = vartheta V_nom / (R alpha) r
#In the final phase (Section 5.1.4) there is no nominal term and omega_nom = 0 (the default).
def angular_velocity(R_d, q, k_o=K_O, omega_nom=np.zeros(3)):
    # Orientation error e_o, computed with R_d as the desired orientation
    T_d = np.eye(4)
    T_d[:3, :3] = R_d
    #error in orientation as done in the IK (T_d desired and q the real)
    e_o = pose_error_vector(T_d, q)[3:]
    # omega = omega_nom + K_o e_o
    return omega_nom + k_o * e_o


#Joint velocities q_dot (rad/s) 
def joint_velocities(q, v, omega):
    J = jacobian(q)
    I = np.eye(N_JOINTS)
    # q_dot = (J^T J + lambda^2 I)^-1 J^T [v; omega]
    return np.linalg.inv(J.T @ J + DLS_LAMBDA**2 * I) @ J.T @ np.concatenate([v, omega])


#Moves the TCP along the straight line from P_i to P_f (3 values, m), while the orientation of the tool goes from its
#current orientation R_i to R_f (3x3); with R_f = None, R_f = R_i (Section 5.1). With P_i = None, P_i is the current
#position of the TCP; when P_i is given, the TCP may start away from the line and K_n u_n brings it to the line.
#Returns a log with, for each control period, the time (s), the TCP position P_r (m), the deviation |u_n| from the
#line (m) and the measured joint angles q (rad); the final distance to P_f (m); and the reason why it ended:
#"reached", "not settled" (final phase too long), "timeout", "stopped", "joint limits" (the command would leave
#them) or the IK status if the final pose cannot be reached.
def follow_line(arm, P_f, R_f=None, P_i=None, v_nom=V_NOM, k_n=K_N, k_o=K_O, dt=DT, pf_thresh=PF_THRESH,
                stop_event=None):
    P_f = np.asarray(P_f, dtype=float)
    log = {"t": [], "P_r": [], "e": [], "q": [], "final_error": None, "end": None}

    # Initial pose
    # P_i and R_i from the FK with the measured joint angles read from the arm
    #Initial joint values
    q = arm.read_q()
    #FK to extract initial pose
    T_i = fk(q)
    # P_i: given, or the current position of the TCP
    P_i = T_i[:3, 3] if P_i is None else np.asarray(P_i, dtype=float)
    R_i = T_i[:3, :3]
    if R_f is None:
        R_f = R_i

    # Final pose T_f, checked first with the IK 
    T_f = np.eye(4)
    T_f[:3, :3] = R_f
    T_f[:3, 3] = P_f
    q_f, status, sigma_min = ik(T_f)
    #Verify if it is reachable if not return the info through the log and finish
    if q_f is None:
        log["end"] = status
        return log

    # Length of the line, |u_if| (Section 5.1.1)
    u_if_norm = np.linalg.norm(P_f - P_i)
    # Rotation from R_i all the way to R_f
    R_if = R_f @ R_i.T
    #Extract the angle e axis of the rotation
    vartheta, r = angle_axis(R_if)
    # omega_nom = vartheta V_nom / |u_if| r (Section 5.1.2)
    omega_nom = vartheta * v_nom / u_if_norm * r

    # The commanded joint angles start at the measured ones (Section 5.1.3)
    q_cmd = q.copy()
    # Time limit: three times the nominal duration of the motion, plus 5 s
    # (the distance from the TCP to P_i is added, for a TCP that starts away from the line)
    timeout = 3.0 * (u_if_norm + np.linalg.norm(T_i[:3, 3] - P_i)) / v_nom + 5.0
    #Verify if we are entering the final fase
    final_phase = False
    #Current time
    t0 = time.monotonic()
    #The instant where the the next step should start
    t_next = t0
    while True:
        # Measured joint angles and position of the TCP,  TO OBTAIN P_r
        q = arm.read_q()
        P_r = fk(q)[:3, 3]

        #Measure the time  since the beginning
        t = time.monotonic() - t0

        # Linear velocity, deviation u_n and length travelled |u_in| (Section 5.1.1)
        v, u_n, u_in_length = line_velocity(P_r, P_i, P_f, v_nom, k_n)

        #Registers into the log for later usage
        log["t"].append(t)
        log["P_r"].append(P_r)
        log["e"].append(np.linalg.norm(u_n))
        log["q"].append(q)

        # Safety. Time limit and stop button (NOT IN THE REPORT SINCE IT IS COMPLEMENTARY)
        if t > timeout:
            log["end"] = "timeout"
            break
        if stop_event is not None and stop_event.is_set():
            log["end"] = "stopped"
            break

        #The TCP is closer than P_f,thresh to P_f, or P_n reaches P_f so it enters in the final phase
        if not final_phase and (np.linalg.norm(P_f - P_r) < pf_thresh or u_in_length >= u_if_norm):
            final_phase = True
            t_final = t

        if not final_phase:
            # Along the line (Section 5.1.2): s = |u_in| / |u_if|, R_d(s) = R(s vartheta, r) R_i,
            # omega = omega_nom + K_o e_o
            s = np.clip(u_in_length / u_if_norm, 0.0, 1.0)      # s = |u_in| / |u_if|
            #Desired orientation of the tool at the current moment
            R_d = rotation_matrix(s * vartheta, r) @ R_i        # R_d(s) = R(s vartheta, r) R_i
            omega = angular_velocity(R_d, q, k_o, omega_nom)    # omega = omega_nom + K_o e_o
        else:
            # Final phase (Section 5.1.4). Stop when the TCP is at P_f and the orientation error is below 0.1 deg
            e_o = pose_error_vector(T_f, q)[3:]
            if np.linalg.norm(P_f - P_r) < pf_thresh and np.linalg.norm(e_o) < ORIENT_THRESH: #The trajectory completely and successfully done
                log["end"] = "reached"
                break
            if t - t_final > FINAL_TIME_MAX: #Took too long
                log["end"] = "not settled"
                break
            # v = K_n (P_f - P_r) and omega = K_o e_o, with e_o between R_f and R(q)
            v = k_n * (P_f - P_r)
            #Angular correction
            omega = angular_velocity(R_f, q, k_o)

        # Joint velocities with the DLS, integrated into the commanded joint angles (Section 5.1.3)
        q_dot = joint_velocities(q, v, omega)
        #Update the joint comands
        q_next = q_cmd + q_dot * dt
        # The command cannot leave the joint limits. The motion stops at the last valid command (Section 5.1.4)
        if np.any(q_next < Q_MIN) or np.any(q_next > Q_MAX):
            log["end"] = "joint limits"
            break
        #Refresh only if the next command is in the joint limit
        q_cmd = q_next
        #Send the command
        arm.send_q(q_cmd)

        # Wait for the next control period
        t_next += dt
        time.sleep(max(0.0, t_next - time.monotonic()))

    #Write all the information in the log
    log["final_error"] = np.linalg.norm(P_f - P_r)
    for key in ("t", "P_r", "e", "q"):
        log[key] = np.array(log[key])
    return log


#Moves the TCP along an arc of the circle with centre C (3 values, m) and unit normal n, from P_i, rotating the angle
#alpha (rad) counter-clockwise about n, while the orientation of the tool goes from its current orientation R_i to
#R_f (3x3); with R_f = None, R_f = R_i (Section 5.2). With P_i = None, P_i is the current position of the TCP; when
#P_i is given, the TCP may start away from the circle and K_n u_n brings it to the circle. P_i must be in the plane
#of the circle. arm is a Bravo7ROS (bravo7/ros_io.py).
#Returns the same log as follow_line, with |u_n| the deviation from the circle, or "P_i not in the plane" as end.
def follow_circle(arm, C, n, alpha, R_f=None, P_i=None, v_nom=V_NOM, k_n=K_N, k_o=K_O, dt=DT, pf_thresh=PF_THRESH,
                  stop_event=None):
    C = np.asarray(C, dtype=float)
    n = np.asarray(n, dtype=float) / np.linalg.norm(n)
    log = {"t": [], "P_r": [], "e": [], "q": [], "final_error": None, "end": None}

    # Initial pose
    # P_i and R_i from the FK with the measured joint angles read from the arm
    #Initial joint values
    q = arm.read_q()
    #FK to extract initial pose
    T_i = fk(q)
    # P_i: given, or the current position of the TCP
    P_i = T_i[:3, 3] if P_i is None else np.asarray(P_i, dtype=float)
    R_i = T_i[:3, :3]
    if R_f is None:
        R_f = R_i

    #u_ci = P_i - C, in the plane of the circle (u_ci . n = 0), and R = |u_ci|
    u_ci = P_i - C
    #Verify if P_i is in the plane of the circle, if not return the info through the log and finish
    if abs(u_ci @ n) > PLANE_TOL:
        log["end"] = "P_i not in the plane"
        return log
    #Radius is the norm of the vector from C to I
    R = np.linalg.norm(u_ci)
    # u_cf = R(alpha, n) u_ci and P_f = C + u_cf
    #Obtain u_cf by rotating the u_ci by the angle using the axis n
    u_cf = rotation_matrix(alpha, n) @ u_ci
    #The final point is from the center and adding the vector u_cf
    P_f = C + u_cf

    # Final pose T_f, checked first with the IK
    T_f = np.eye(4)
    T_f[:3, :3] = R_f
    T_f[:3, 3] = P_f
    q_f, status, sigma_min = ik(T_f)
    #Verify if it is reachable, if not return the info through the log and finish
    if q_f is None:
        log["end"] = status
        return log

    # Rotation from R_i all the way to R_f
    R_if = R_f @ R_i.T
    #Extract the angle and axis of the rotation
    vartheta, r = angle_axis(R_if)
    # omega_nom = vartheta V_nom / (R alpha) r (Section 5.2.3)
    omega_nom = vartheta * v_nom / (R * alpha) * r

    # The commanded joint angles start at the measured ones (Section 5.1.3)
    q_cmd = q.copy()
    # Angle phi swept along the arc (Section 5.2.3), starting at 0 in P_i
    phi = 0.0
    # Time limit: three times the nominal duration of the motion, plus 5 s
    # (the distance from the TCP to P_i is added, for a TCP that starts away from the circle)
    timeout = 3.0 * (R * alpha + np.linalg.norm(T_i[:3, 3] - P_i)) / v_nom + 5.0
    #Verify if we are entering the final phase
    final_phase = False
    #Start time of the motion
    t0 = time.monotonic()
    #The instant where the next step should start
    t_next = t0
    while True:
        # Measured joint angles and position of the TCP, to obtain P_r
        q = arm.read_q()
        P_r = fk(q)[:3, 3]

        #Measure the time since the beginning
        t = time.monotonic() - t0

        # Linear velocity, deviation u_n and u_r (Section 5.2.2)
        v, u_n, u_r = circle_velocity(P_r, C, n, R, v_nom, k_n)

        #Registers into the log for later usage
        log["t"].append(t)
        log["P_r"].append(P_r)
        log["e"].append(np.linalg.norm(u_n))
        log["q"].append(q)

        # Angle phi from u_ci to u_r (Section 5.2.3). atan2 gives it between -180 and 180 deg, so phi is followed
        # continuously: the change since the last period, brought between -180 and 180 deg, is added to phi
        phi_now = swept_angle(u_ci, u_r, n)
        phi = phi + (phi_now - phi + np.pi) % (2 * np.pi) - np.pi

        # Safety. Time limit and stop button (safety only, not in the report)
        if t > timeout:
            log["end"] = "timeout"
            break
        if stop_event is not None and stop_event.is_set():
            log["end"] = "stopped"
            break

        #phi reaches alpha so it enters in the final phase (Section 5.2.4)
        if not final_phase and phi >= alpha:
            final_phase = True
            t_final = t

        if not final_phase:
            # Along the arc (Section 5.2.3): s = phi / alpha, R_d(s) = R(s vartheta, r) R_i,
            # omega = omega_nom + K_o e_o
            s = np.clip(phi / alpha, 0.0, 1.0)  # s = phi / alpha
            #Desired orientation of the tool at the current moment
            R_d = rotation_matrix(s * vartheta, r) @ R_i  # R_d(s) = R(s vartheta, r) R_i
            omega = angular_velocity(R_d, q, k_o, omega_nom)  # omega = omega_nom + K_o e_o
        else:
            # Final phase (Section 5.1.4). Stop when the TCP is at P_f and the orientation error is below 0.1 deg
            e_o = pose_error_vector(T_f, q)[3:]
            if np.linalg.norm(P_f - P_r) < pf_thresh and np.linalg.norm(e_o) < ORIENT_THRESH:  #Trajectory completed successfully
                log["end"] = "reached"
                break
            if t - t_final > FINAL_TIME_MAX:  #Took too long
                log["end"] = "not settled"
                break
            # v = K_n (P_f - P_r) and omega = K_o e_o, with e_o between R_f and R(q)
            v = k_n * (P_f - P_r)
            #Angular correction
            omega = angular_velocity(R_f, q, k_o)

        # Joint velocities with the DLS, integrated into the commanded joint angles (Section 5.1.3)
        q_dot = joint_velocities(q, v, omega)
        #Update the joint commands
        q_next = q_cmd + q_dot * dt
        # The command cannot leave the joint limits. The motion stops at the last valid command (Section 5.1.4)
        if np.any(q_next < Q_MIN) or np.any(q_next > Q_MAX):
            log["end"] = "joint limits"
            break
        #Refresh only if the next command is in the joint limit
        q_cmd = q_next
        #Send the command
        arm.send_q(q_cmd)

        # Wait for the next control period
        t_next += dt
        time.sleep(max(0.0, t_next - time.monotonic()))

    #Write all the information in the log
    log["final_error"] = np.linalg.norm(P_f - P_r)
    for key in ("t", "P_r", "e", "q"):
        log[key] = np.array(log[key])
    return log


#Moves the arm in joint space from its current joint angles q_0 to q_f (6 values, rad), with a linear ramp in which
#all joints arrive together (Section 6.1): q_i(t) = q_i,0 + t/T (q_i,f - q_i,0), T = max_i |q_i,f - q_i,0| / q_dot_max.
#A large jump commanded at once could saturate a joint drive (seen on J2 near the horizontal).
#Returns (q_measured, settled): settled is False if the arm did not stop within JOINT_TIMEOUT or stop_event is set.
def follow_joints(arm, q_f, q_dot_max=Q_DOT_MAX, dt=DT, stop_event=None):
    q_f = np.asarray(q_f, dtype=float)
    # Current joint angles q_0 (kept inside the limits, the measure can be slightly out by rounding)
    q_0 = np.clip(arm.read_q(), Q_MIN, Q_MAX)
    # Duration T: the joint that moves the most does it at q_dot_max
    T = np.abs(q_f - q_0).max() / q_dot_max

    # Ramp: a command every control period dt
    t0 = time.monotonic()
    while time.monotonic() - t0 < T:
        if stop_event is not None and stop_event.is_set():
            # Hold the arm where it is
            q_now = np.clip(arm.read_q(), Q_MIN, Q_MAX)
            arm.send_q(q_now)
            return q_now, False
        t = time.monotonic() - t0
        # q(t) = q_0 + t/T (q_f - q_0)
        arm.send_q(q_0 + t / T * (q_f - q_0))
        time.sleep(dt)

    # End of the ramp: command q_f and wait until no measured joint angle changes by more than SETTLE_TOL during
    # SETTLE_TIME. q_f is re-sent every 0.5 s meanwhile (a message sent right after start-up can be lost)
    arm.send_q(q_f)
    start = last_send = time.monotonic()
    samples = []
    while True:
        q_meas = arm.read_q()
        now = time.monotonic()
        # Keep only the measures of the last SETTLE_TIME seconds
        samples.append((now, q_meas))
        samples = [(t, q_s) for t, q_s in samples if now - t <= SETTLE_TIME]
        window_full = now - start >= SETTLE_TIME and samples[0][0] <= now - 0.9 * SETTLE_TIME
        if window_full and np.ptp(np.array([q_s for t, q_s in samples]), axis=0).max() < SETTLE_TOL:
            return q_meas, True
        if now - start > JOINT_TIMEOUT or (stop_event is not None and stop_event.is_set()):
            return q_meas, False
        if now - last_send > 0.5:
            arm.send_q(q_f)
            last_send = now
