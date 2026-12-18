"""Add the tube for the pick-and-place (Section 6) to course_scene.usda, and the gripper physics needed to hold it.

  - tube: assets/objects/Simple_Tube_Largest.usd (diameter 40 mm, length 377 mm, 0.5 kg, rigid body), lying on the
    table with its axis along world x, centre at (TUBE_X, TUBE_Y) m
  - gripper: joint1_mimic as a hard constraint (one motor moves both fingers, neither can yield alone), friction
    JAW_FRICTION on the jaws, PHYSICS_STEPS_PER_S physics steps per second (at 60 the closed gripper dragged the arm)

Run once with the USD library of Isaac Sim (back up course_scene.usda first):
    L=$(ls -d ~/isaacsim-6.2/extscache/omni.usd.libs-*)
    PYTHONPATH=$L LD_LIBRARY_PATH=$L/bin ~/isaacsim-6.2/python.sh add_tube.py
"""
import os

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "course_scene.usda")
TUBE_ASSET = "./assets/objects/Simple_Tube_Largest.usd"
ROBOT = "/World/bravo7"

TABLE_TOP = 0.75                # world height of the table top (m)
TUBE_X, TUBE_Y = 0.45, 0.0      # centre of the tube on the table, world (m); base_link is at (0, 0, 1)
TUBE_LOWEST = 0.0207            # distance from the origin of the tube (its centre) to its lowest point (m)
GRIPPER_MAX_FORCE = 10.0
JAW_FRICTION = 1.0
PHYSICS_STEPS_PER_S = 240

# Orientation of the tube lying with its axis along world y (rows: object axes -> world x, y, z), as in the tube
# scene of the GQI work, then turned -90 deg about z so that the axis is along world x
R_ALONG_Y = np.array([[0.031886, 0.067929, -0.99718],
                      [0.162388, 0.98408, 0.072229],
                      [0.986212, -0.164233, 0.020347]])
R_Z = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def quat_from_matrix(R):
    w = np.sqrt(max(0.0, 1.0 + np.trace(R))) / 2.0
    x = (R[2, 1] - R[1, 2]) / (4.0 * w)
    y = (R[0, 2] - R[2, 0]) / (4.0 * w)
    z = (R[1, 0] - R[0, 1]) / (4.0 * w)
    return Gf.Quatd(w, x, y, z)


stage = Usd.Stage.Open(SCENE)

# Tube
tube = stage.DefinePrim("/World/Tube", "Xform")
tube.GetReferences().AddReference(TUBE_ASSET)
xform = UsdGeom.Xformable(tube)
xform.ClearXformOpOrder()
xform.AddTranslateOp().Set(Gf.Vec3d(TUBE_X, TUBE_Y, TABLE_TOP + TUBE_LOWEST + 0.001))
xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_from_matrix(R_Z @ R_ALONG_Y))

# Gripper
stage.GetPrimAtPath(f"{ROBOT}/joints/joint1").GetAttribute("drive:angular:physics:maxForce").Set(GRIPPER_MAX_FORCE)
# PhysX: a mimic joint with naturalFrequency <= 0 is a hard constraint
stage.GetPrimAtPath(f"{ROBOT}/joints/joint1_mimic").GetAttribute(
    "physxMimicJoint:rotZ:naturalFrequency").Set(0.0)
stage.GetPrimAtPath("/physicsScene").CreateAttribute(
    "physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(PHYSICS_STEPS_PER_S)
friction = UsdShade.Material.Define(stage, "/World/Looks/JawFriction")
api = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
api.CreateStaticFrictionAttr(JAW_FRICTION)
api.CreateDynamicFrictionAttr(JAW_FRICTION)
api.CreateRestitutionAttr(0.0)
colliders = [p for jaw in ("jaw_inside", "jaw_outside") for p in Usd.PrimRange(stage.GetPrimAtPath(f"{ROBOT}/{jaw}"))
             if p.HasAPI(UsdPhysics.CollisionAPI)]
for prim in colliders:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(friction, UsdShade.Tokens.strongerThanDescendants, "physics")

stage.GetRootLayer().Save()
print(f"tube at ({TUBE_X}, {TUBE_Y}, {TABLE_TOP + TUBE_LOWEST + 0.001:.4f}) m (world), "
      f"jaw friction on {len(colliders)} colliders, {PHYSICS_STEPS_PER_S} steps/s, rigid mimic")
