"""Export the joint chain of the arm, as Isaac Sim models it, from course_scene.usda to isaac_joint_chain.json.

The JSON holds, for each arm joint (joint7 ... joint2), the parent and child links, the joint frame in each
of them (position + quaternion) and the rotation axis. It is used to check the DH forward kinematics against
the simulator model without opening the simulator (scripts/test_fk_offline.py).
DEBUG ONLY - not needed to run the project; it only serves scripts/test_fk_offline.py.

Only reads the scene. Run with the USD library bundled with Isaac Sim, e.g.:
    E=~/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
    PYTHONPATH=$E LD_LIBRARY_PATH=$E/bin ~/isaacsim/python.sh export_joint_chain.py
"""
import json
import os

from pxr import Usd, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "course_scene.usda")
OUTPUT = os.path.join(HERE, "isaac_joint_chain.json")

ARM_JOINTS = ("joint7", "joint6", "joint5", "joint4", "joint3", "joint2")   # J1 ... J6
GRIPPER_JOINT = "joint1"        # finger pivot, in the last link of the arm
FINGER_LENGTH = 0.136           # m, from the finger pivot to the fingertip (TCP), along the approach axis


def quat_wxyz(q):
    return [q.GetReal(), *q.GetImaginary()]


def main():
    stage = Usd.Stage.Open(SCENE)
    joints = {p.GetName(): UsdPhysics.RevoluteJoint(p) for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}

    chain = []
    for name in ARM_JOINTS:
        j = joints[name]
        chain.append({
            "name": name,
            "parent": j.GetBody0Rel().GetTargets()[0].name,
            "child": j.GetBody1Rel().GetTargets()[0].name,
            "axis": j.GetAxisAttr().Get(),
            "pos0": list(j.GetLocalPos0Attr().Get()),
            "quat0_wxyz": quat_wxyz(j.GetLocalRot0Attr().Get()),
            "pos1": list(j.GetLocalPos1Attr().Get()),
            "quat1_wxyz": quat_wxyz(j.GetLocalRot1Attr().Get()),
            "limits_deg": [j.GetLowerLimitAttr().Get(), j.GetUpperLimitAttr().Get()],
        })

    # TCP: in the last link, at the finger pivots' centre line, FINGER_LENGTH ahead of the pivots
    pivot = joints[GRIPPER_JOINT].GetLocalPos0Attr().Get()
    tcp = [0.0, pivot[1], pivot[2] + FINGER_LENGTH]

    data = {"scene": os.path.basename(SCENE), "base_link": chain[0]["parent"], "joints": chain,
            "tcp": {"link": chain[-1]["child"], "pos": tcp}}
    with open(OUTPUT, "w") as f:
        json.dump(data, f, indent=2)
    print(f"wrote {OUTPUT}: {len(chain)} joints, TCP in {chain[-1]['child']} at {tcp}")


if __name__ == "__main__":
    main()
