"""Add a dummy tool frame at the TCP and publish its pose through ROS 2 (TF), to validate the FK in the simulator.

Edits simulator/course_scene.usda in place and can be run again (it replaces what it created before):
  - /World/bravo7/link21/tcp: Xform with no mass, collision or mesh, at the TCP and oriented like the
    DH tool frame 6 (z6 = approach, y6 = finger opening), i.e. link21 rotated by +90 deg about z;
  - /Graphs/Position_Controller/ros2_publish_tcp_tf: publishes the pose base_link -> tcp on /tf
    (tf2_msgs/TFMessage, ROS domain 42, simulation time), every simulation step.

Run with the USD library bundled with Isaac Sim, e.g.:
    E=~/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
    PYTHONPATH=$E LD_LIBRARY_PATH=$E/bin ~/isaacsim/python.sh add_tcp_frame.py
"""
import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "course_scene.usda")

BASE_PATH = "/World/bravo7/base_link"
TCP_PATH = "/World/bravo7/link21/tcp"
TCP_POS = (0.0, 0.000144, 0.26299)        # m, in link21: finger pivots' centre line + 136 mm finger
TCP_ROT_Z_DEG = 90.0                      # tool frame 6 = link21 rotated about z (opening along y6)

GRAPH = "/Graphs/Position_Controller"
TF_NODE = f"{GRAPH}/ros2_publish_tcp_tf"
TF_TOPIC = "tf"


def add_tcp(stage):
    stage.RemovePrim(TCP_PATH)
    tcp = UsdGeom.Xform.Define(stage, TCP_PATH)
    half = math.radians(TCP_ROT_Z_DEG) / 2.0
    tcp.AddTranslateOp().Set(Gf.Vec3d(*TCP_POS))
    tcp.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))


def add_input(node, name, type_name, value=None, connect=None):
    attr = node.CreateAttribute(f"inputs:{name}", type_name, custom=True)
    if value is not None:
        attr.Set(value)
    if connect is not None:
        attr.AddConnection(Sdf.Path(connect))
    return attr


def add_target_rel(node, name, targets):
    rel = node.CreateRelationship(f"inputs:{name}", custom=True)
    rel.SetCustomDataByKey("omni:graph:relType", "target")
    rel.SetTargets([Sdf.Path(t) for t in targets])


def add_tf_publisher(stage):
    stage.RemovePrim(TF_NODE)
    node = stage.DefinePrim(TF_NODE, "OmniGraphNode")
    node.ApplyAPI("NodeGraphNodeAPI")
    node.CreateAttribute("node:type", Sdf.ValueTypeNames.Token, custom=False).Set("isaacsim.ros2.bridge.ROS2PublishTransformTree")
    node.CreateAttribute("node:typeVersion", Sdf.ValueTypeNames.Int, custom=False).Set(1)

    exec_in = add_input(node, "execIn", Sdf.ValueTypeNames.UInt, connect=f"{GRAPH}/OnPlaybackTick.outputs:tick")
    exec_in.SetCustomDataByKey("isExecution", True)
    add_input(node, "context", Sdf.ValueTypeNames.UInt64, connect=f"{GRAPH}/ros2_context.outputs:context")
    add_input(node, "timeStamp", Sdf.ValueTypeNames.Double,
              connect=f"{GRAPH}/isaac_read_simulation_time.outputs:simulationTime")
    add_input(node, "topicName", Sdf.ValueTypeNames.String, TF_TOPIC)
    add_input(node, "nodeNamespace", Sdf.ValueTypeNames.String, "")
    add_input(node, "qosProfile", Sdf.ValueTypeNames.String, "")
    add_input(node, "queueSize", Sdf.ValueTypeNames.UInt64, 10)
    add_input(node, "staticPublisher", Sdf.ValueTypeNames.Bool, False)
    add_target_rel(node, "parentPrim", [BASE_PATH])
    add_target_rel(node, "targetPrims", [TCP_PATH])
    node.CreateAttribute("ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2, variability=Sdf.VariabilityUniform) \
        .Set(Gf.Vec2f(-229.0, 560.0))


def main():
    stage = Usd.Stage.Open(SCENE)
    add_tcp(stage)
    add_tf_publisher(stage)
    stage.GetRootLayer().Save()
    print(f"added {TCP_PATH} at {TCP_POS} m, rotated {TCP_ROT_Z_DEG} deg about z")
    print(f"added {TF_NODE}: base_link -> tcp on /{TF_TOPIC}")


if __name__ == "__main__":
    main()
