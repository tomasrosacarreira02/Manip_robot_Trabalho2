"""ROS 2 interface to the course simulator: send joint angles q, read the measured q and the TCP pose.

Topics (ROS domain 42):
    /course/bravo7/joint_commands   sensor_msgs/JointState (rad), input of the simulator
    /course/bravo7/joint_states     sensor_msgs/JointState (rad), output of the simulator
    /tf                             tf2_msgs/TFMessage, pose base_link -> tcp of the dummy tool (m)
    /course/bravo7/trail            std_msgs/Bool, true: the simulator clears the red trail of the TCP and starts
                                    drawing it, false: stops drawing (simulator/open_and_play.py)
The simulator names the joints joint7 ... joint2 (J1 ... J6) and joint1 (gripper); this module converts
between those names and the order J1 ... J6 used by the kinematics.

The messages are received in a background thread, so the latest values are always available.
Needs ROS 2 Jazzy in the terminal:  source /opt/ros/jazzy/setup.bash

Example:
    from bravo7.ros_io import Bravo7ROS
    arm = Bravo7ROS()
    arm.send_q([0.5, 0.3, 0.2, 0.0, 0.4, 0.0])         # small changes only: large motions with trajectory.py
    T_tcp = arm.read_tcp()
    arm.close()
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from bravo7.dh_params import N_JOINTS, Q_MAX, Q_MIN, SIM_GRIPPER_NAME, SIM_JOINT_NAMES

DOMAIN_ID = 42                                   # ROS domain of the course simulator
COMMAND_TOPIC = "/course/bravo7/joint_commands"
STATE_TOPIC = "/course/bravo7/joint_states"
TF_TOPIC = "/tf"
TRAIL_TOPIC = "/course/bravo7/trail"
RESET_SERVICE = "/reset_simulation"              # simulation_interfaces/ResetSimulation (Isaac Sim sim_control)
BASE_FRAME = "base_link"
TCP_FRAME = "tcp"
GRIPPER_MIN = np.radians(0.0)                    # gripper joint limits in the simulator (rad)
GRIPPER_MAX = np.radians(50.0)
GRIPPER_OPEN = GRIPPER_MIN                       # 0 deg = jaws open, 50 deg = jaws closed (seen in the simulator)
GRIPPER_CLOSED = GRIPPER_MAX
LIMIT_TOL = 1e-6                                 # rad, rounding margin on the joint limits


def q_from_msg(msg):
    """Joint angles q (J1 ... J6, rad) from a JointState message of the simulator."""
    index = {name: k for k, name in enumerate(msg.name)}
    missing = [name for name in SIM_JOINT_NAMES if name not in index]
    if missing:
        raise ValueError(f"joint_states has no {missing}")
    return np.array([msg.position[index[name]] for name in SIM_JOINT_NAMES])


def matrix_from_transform(t):
    """Homogeneous transformation 4x4 from a geometry_msgs/Transform (translation + quaternion x, y, z, w)."""
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return T


class Bravo7ROS:
    """Sends q to the simulator and reads the measured q and the pose of the dummy tool (TCP)."""

    def __init__(self, node_name="bravo7_course", domain_id=DOMAIN_ID):
        # Own context on the given domain, so the terminal's ROS_DOMAIN_ID does not matter
        self._context = rclpy.Context()
        rclpy.init(context=self._context, domain_id=domain_id)
        self._node = rclpy.create_node(node_name, context=self._context)
        self._pub = self._node.create_publisher(JointState, COMMAND_TOPIC, 10)
        self._trail_pub = self._node.create_publisher(Bool, TRAIL_TOPIC, 10)
        self._node.create_subscription(JointState, STATE_TOPIC, self._on_state, 10)
        self._node.create_subscription(TFMessage, TF_TOPIC, self._on_tf, 10)

        self._cond = threading.Condition()
        self._q, self._q_count, self._q_time = None, 0, 0.0
        self._tcp, self._tcp_count, self._tcp_time = None, 0, 0.0
        self._reset_client = None

        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    # --- reception (background thread) ---

    def _spin(self):
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def _on_state(self, msg):
        try:
            q = q_from_msg(msg)
        except ValueError:
            return
        with self._cond:
            self._q, self._q_time = q, time.monotonic()
            self._q_count += 1
            self._cond.notify_all()

    def _on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == TCP_FRAME and t.header.frame_id == BASE_FRAME:
                with self._cond:
                    self._tcp, self._tcp_time = matrix_from_transform(t.transform), time.monotonic()
                    self._tcp_count += 1
                    self._cond.notify_all()

    def _wait_new(self, count_attr, value_attr, timeout, topic):
        with self._cond:
            start = getattr(self, count_attr)
            if not self._cond.wait_for(lambda: getattr(self, count_attr) > start, timeout):
                raise TimeoutError(f"no message on {topic} in {timeout} s (is the simulator playing?)")
            return getattr(self, value_attr).copy()

    # --- reading ---

    def read_q(self, timeout=2.0):
        """Measured joint angles q (J1 ... J6, rad), from the next joint_states message received."""
        return self._wait_new("_q_count", "_q", timeout, STATE_TOPIC)

    def read_tcp(self, timeout=2.0):
        """Pose T (4x4, m) of the dummy tool (TCP) in base_link, from the next TF message received."""
        return self._wait_new("_tcp_count", "_tcp", timeout, TF_TOPIC)

    def latest(self, max_age=1.0):
        """Latest (q, T_tcp) without waiting; each is None if nothing arrived in the last max_age seconds."""
        now = time.monotonic()
        with self._cond:
            q = self._q.copy() if self._q is not None and now - self._q_time < max_age else None
            T = self._tcp.copy() if self._tcp is not None and now - self._tcp_time < max_age else None
        return q, T

    # --- commands ---

    def _publish(self, names, positions):
        msg = JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = [float(p) for p in positions]
        self._pub.publish(msg)

    @staticmethod
    def _check_q(q):
        q = np.asarray(q, dtype=float)
        if q.shape != (N_JOINTS,):
            raise ValueError(f"q must have {N_JOINTS} values, got shape {q.shape}")
        if np.any(q < Q_MIN - LIMIT_TOL) or np.any(q > Q_MAX + LIMIT_TOL):
            raise ValueError(f"q outside the joint limits: {np.degrees(q)} deg")
        return q

    def send_q(self, q):
        """Command the joint angles q (J1 ... J6, rad) at once. Raises ValueError outside the joint limits."""
        self._publish(SIM_JOINT_NAMES, self._check_q(q))

    def send_gripper(self, angle):
        """Command the gripper joint angle (rad), between GRIPPER_MIN and GRIPPER_MAX."""
        if not GRIPPER_MIN - LIMIT_TOL <= angle <= GRIPPER_MAX + LIMIT_TOL:
            raise ValueError(f"gripper angle outside [0, 50] deg: {np.degrees(angle):.1f} deg")
        self._publish([SIM_GRIPPER_NAME], [angle])

    def set_trail(self, on):
        """Draw the trail of the TCP in the simulator: on = True clears the old trail and starts a new one,
        on = False stops it (the trail stays visible)."""
        self._trail_pub.publish(Bool(data=bool(on)))

    def clear_trail(self):
        """Erase the trail of the TCP in the simulator without drawing a new one (start, then stop at once)."""
        self.set_trail(True)
        self.set_trail(False)

    def reset_simulation(self, timeout=10.0):
        """Put the scene of the simulator back to its initial state (stop and play): objects at their initial
        poses, arm at q = 0. Needs the package ros-jazzy-simulation-interfaces. Raises RuntimeError on failure."""
        try:
            from simulation_interfaces.msg import Result
            from simulation_interfaces.srv import ResetSimulation
        except ImportError:
            raise RuntimeError("simulation_interfaces is not installed: "
                               "sudo apt install ros-jazzy-simulation-interfaces")
        if self._reset_client is None:
            self._reset_client = self._node.create_client(ResetSimulation, RESET_SERVICE)
        if not self._reset_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"no {RESET_SERVICE} service (simulator not running, or started before the "
                               "simulation control was enabled in open_and_play.py)")
        future = self._reset_client.call_async(ResetSimulation.Request())
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError(f"{RESET_SERVICE}: no answer in {timeout} s")
            time.sleep(0.05)
        result = future.result().result
        if result.result != Result.RESULT_OK:
            raise RuntimeError(f"{RESET_SERVICE} failed: {result.error_message}")

    def close(self):
        self._executor.shutdown()
        self._node.destroy_node()
        rclpy.shutdown(context=self._context)
        self._thread.join(timeout=2.0)
