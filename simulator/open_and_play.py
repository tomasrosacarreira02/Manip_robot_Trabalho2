"""Run inside Isaac Sim (isaac-sim.sh --exec "open_and_play.py <scene.usd>"): open the scene and press Play.

Also enables:
  - the ROS 2 simulation control (service /reset_simulation, used by the GUI to put the scene back to its initial
    state);
  - the red trail of the TCP: on /course/bravo7/trail (std_msgs/Bool), true clears the old trail and starts drawing
    the position of the TCP (from /tf, base_link -> tcp), false stops drawing. The trail is drawn with debug_draw:
    it is not part of the scene and has no physics. The GUI turns it on only for the lines and arcs of the Path tab.
"""
import asyncio
import sys

import carb
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Usd, UsdGeom

USD = sys.argv[1]
BASE_PRIM = "/World/bravo7/base_link"
TRAIL_TOPIC = "/course/bravo7/trail"
TF_TOPIC = "/tf"
BASE_FRAME, TCP_FRAME = "base_link", "tcp"
TRAIL_STEP = 0.001                  # m, a new segment when the TCP has moved at least this much
TRAIL_COLOR = (1.0, 0.0, 0.0, 1.0)  # red
TRAIL_WIDTH = 3                     # pixels


class Trail:
    """Draws the trail of the TCP while it is on (ROS 2 topic TRAIL_TOPIC)."""

    def __init__(self, T_world_base):
        import rclpy
        from isaacsim.util.debug_draw import _debug_draw
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Bool
        from tf2_msgs.msg import TFMessage

        self.T_world_base = T_world_base
        self.on = False
        self.last = None
        self.draw = _debug_draw.acquire_debug_draw_interface()
        # Own context (ROS_DOMAIN_ID from run_sim.sh), spun from the update loop of the app
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("course_trail", context=self.context)
        self.node.create_subscription(Bool, TRAIL_TOPIC, self.on_trail, 10)
        self.node.create_subscription(TFMessage, TF_TOPIC, self.on_tf, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.update_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self.on_update, name="course_trail")

    def on_update(self, _event):
        self.executor.spin_once(timeout_sec=0.0)

    def on_trail(self, msg):
        if msg.data:
            self.draw.clear_lines()
            self.last = None
        self.on = msg.data

    def on_tf(self, msg):
        if not self.on:
            return
        for t in msg.transforms:
            if t.child_frame_id == TCP_FRAME and t.header.frame_id == BASE_FRAME:
                p = t.transform.translation
                point = (self.T_world_base @ np.array([p.x, p.y, p.z, 1.0]))[:3]
                if self.last is None:
                    self.last = point
                elif np.linalg.norm(point - self.last) >= TRAIL_STEP:
                    self.draw.draw_lines([tuple(self.last)], [tuple(point)], [TRAIL_COLOR], [TRAIL_WIDTH])
                    self.last = point


async def open_and_play():
    app = omni.kit.app.get_app()
    manager = app.get_extension_manager()
    manager.set_extension_enabled_immediate("isaacsim.ros2.sim_control", True)
    manager.set_extension_enabled_immediate("isaacsim.util.debug_draw", True)
    for _ in range(10):
        await app.next_update_async()
    ok, err = await omni.usd.get_context().open_stage_async(USD)
    if not ok:
        carb.log_error(f"could not open {USD}: {err}")
        return
    for _ in range(30):
        await app.next_update_async()
    # Pose of base_link in the world (the base is fixed), to draw the TCP given in base_link
    stage = omni.usd.get_context().get_stage()
    M = UsdGeom.Xformable(stage.GetPrimAtPath(BASE_PRIM)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    T_world_base = np.array(M).T            # Gf matrices are row-major with the translation in the last row
    try:
        global trail
        trail = Trail(T_world_base)
        carb.log_warn(f"trail of the TCP ready (topic {TRAIL_TOPIC}), base_link at {T_world_base[:3, 3]}")
    except Exception as e:                  # the simulator still runs without the trail
        carb.log_error(f"trail of the TCP not available: {e}")
    omni.timeline.get_timeline_interface().play()
    carb.log_info(f"playing {USD}")


trail = None
asyncio.ensure_future(open_and_play())
