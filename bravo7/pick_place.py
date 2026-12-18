import time

import numpy as np

from bravo7.fk import fk
from bravo7.ik import ik
from bravo7.ros_io import GRIPPER_CLOSED, GRIPPER_OPEN
from bravo7.trajectory import follow_joints, follow_line

#Parameters of the task (Section 6.1), chosen by the user
#Distance from the pre-grasp point to the grasp, along the approach vector (m)
D_A = 0.05
#Time given to the gripper to open or close (s)
GRIPPER_TIME = 1.5
#Tube of the pick scene (simulator/add_tube.py), in base_link: centre P_g (m), approach vector a (5 deg sideways
#from vertical, as straight down puts J4 at its limit) and axis of the tube t
SCENE_P_G = (0.449, 0.001, -0.229)
SCENE_A = (0.0, 0.087, -0.996)
SCENE_T = (1.0, 0.0, 0.0)


#Orientation R_g (3x3) of the tool for the grasp, from the approach vector a and the axis of the tube t
#(Section 6.1). The columns of R_g are the axes x_6, y_6, z_6 of the tool written in frame 0.
def grasp_orientation(a, t):
    # z_6: direction in which the tool points, z_g = a
    z_g = np.asarray(a, dtype=float) / np.linalg.norm(a)
    # x_6: along the axis of the tube, x_g = t (t must be perpendicular to a)
    x_g = np.asarray(t, dtype=float) / np.linalg.norm(t)
    # y_6: direction along which the fingers open, across the tube, y_g = z_g x x_g
    y_g = np.cross(z_g, x_g)
    # R_g = [x_g y_g z_g]
    return np.column_stack([x_g, y_g, z_g])


#Pick-and-place of a tube (Section 6.1) grasp at the centre of the tube P_g (3 values, m), with the approach vector
#a and the axis of the tube t, and carry it to the final pose of the TCP (P_end, R_end). By default (both None) the
#arm returns to its initial joint angles; if only one is given, the other is the one of the initial pose. The tube
#is not released. The arm must start at an initial pose away from singular configurations.
#Returns a dict with the log of each motion (see follow_line. For the joint-space motions, only "end") and the end of
#the task: "done", or the step that failed and why.
def pick_and_place(arm, P_g, a, t, d_a=D_A, P_end=None, R_end=None, stop_event=None):
    P_g = np.asarray(P_g, dtype=float)
    a = np.asarray(a, dtype=float) / np.linalg.norm(a)
    result = {"logs": {}, "end": None}

    # Initial joint angles, to return to at the end
    q_0 = arm.read_q()
    # Joint angles of the final pose: q_0, or from the inverse kinematics of (P_end, R_end) (Section 4), checked
    # before moving so that the task does not stop with the tube in the gripper
    if P_end is None and R_end is None:
        q_end = q_0
    else:
        T_0 = fk(q_0)
        T_end = np.eye(4)
        #The missing one is the one of the initial pose
        T_end[:3, :3] = T_0[:3, :3] if R_end is None else R_end
        T_end[:3, 3] = T_0[:3, 3] if P_end is None else P_end
        q_end, status, sigma_min = ik(T_end)
        if q_end is None:
            result["end"] = "final pose: " + status
            return result
    # Grasp orientation R_g and pre-grasp point P_pre = P_g - d_a a
    R_g = grasp_orientation(a, t)
    P_pre = P_g - d_a * a
    # Joint angles of the pre-grasp pose (P_pre, R_g), from the inverse kinematics (Section 4)
    T_pre = np.eye(4)
    #Compact everything into the desired T_pre
    T_pre[:3, :3] = R_g
    T_pre[:3, 3] = P_pre
    #IK for the pre-grasp
    q_pre, status, sigma_min = ik(T_pre)
    if q_pre is None:
        result["end"] = "pre-grasp: " + status
        return result

    # Step 1: open the gripper
    arm.send_gripper(GRIPPER_OPEN)
    time.sleep(GRIPPER_TIME)

    # Step 2: joint-space motion to the pre-grasp pose
    q_meas, settled = follow_joints(arm, q_pre, stop_event=stop_event)
    result["logs"]["pre-grasp"] = {"end": "reached" if settled else "not settled"}
    #Each step starts only if the previous motion ended at its final pose
    if not settled:
        result["end"] = "pre-grasp: not settled"
        return result

    # Step 3: approach in a straight line from P_pre to P_g, keeping R_g
    log = follow_line(arm, P_g, R_f=R_g, stop_event=stop_event)
    result["logs"]["approach"] = log
    if log["end"] != "reached":
        result["end"] = "approach: " + log["end"]
        return result

    # Step 4: close the gripper
    arm.send_gripper(GRIPPER_CLOSED)
    time.sleep(GRIPPER_TIME)

    # Step 5: retreat in a straight line from P_g to P_pre
    log = follow_line(arm, P_pre, R_f=R_g, stop_event=stop_event)
    result["logs"]["retreat"] = log
    if log["end"] != "reached":
        result["end"] = "retreat: " + log["end"]
        return result

    # Step 6: joint-space motion to the final pose (the initial joint angles by default), holding the tube
    q_meas, settled = follow_joints(arm, q_end, stop_event=stop_event)
    result["logs"]["return"] = {"end": "reached" if settled else "not settled"}
    if not settled:
        result["end"] = "return: not settled"
        return result

    result["end"] = "done"
    return result
