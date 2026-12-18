"""Dress the course scene: room around the arm and a large table in front of it.

Edits simulator/course_scene.usda in place and can be run again (it replaces what it created before).
Run with the USD library bundled with Isaac Sim, e.g.:
    E=~/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
    PYTHONPATH=$E LD_LIBRARY_PATH=$E/bin ~/isaacsim/python.sh setup_scene.py
"""
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, "course_scene.usda")

ROOM_ASSET = "./assets/environments/Isaac/Environments/Simple_Room/simple_room.usd"
ROOM_OFFSET = (0.0, -2.2, 0.77)       # m; the room's floor is at z = -0.77 in the asset
ROOM_HIDE = ["table_low_327"]         # the room's own coffee table

# Table in front of the arm (arm base_link at (0, 0, 1) m, reach ~0.85 m)
TABLE_CENTRE_XY = (0.50, 0.0)         # m
TABLE_SIZE_XY = (0.70, 1.40)          # m, along world X (away from the arm) and Y
TABLE_TOP = 0.75                      # m, world height of the table top
TABLE_COLOR = (0.45, 0.33, 0.22)      # wood brown


def material(stage, path, color):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def main():
    stage = Usd.Stage.Open(SCENE)
    for path in ("/World/Room", "/World/Table", "/World/Looks"):
        stage.RemovePrim(path)

    room = UsdGeom.Xform.Define(stage, "/World/Room")
    room.GetPrim().GetReferences().AddReference(ROOM_ASSET)
    room.AddTranslateOp().Set(Gf.Vec3d(*ROOM_OFFSET))
    for name in ROOM_HIDE:
        stage.OverridePrim(f"/World/Room/{name}").SetActive(False)

    # The room has its own floor: hide the ground plane's visual mesh, keep its collision
    for child in stage.GetPrimAtPath("/World/GroundPlane").GetChildren():
        if child.IsA(UsdGeom.Imageable) and not child.GetName().lower().startswith("collision"):
            UsdGeom.Imageable(child).MakeInvisible()

    (cx, cy), (sx, sy) = TABLE_CENTRE_XY, TABLE_SIZE_XY
    table = UsdGeom.Cube.Define(stage, "/World/Table")
    table.CreateSizeAttr(1.0)
    table.AddTranslateOp().Set(Gf.Vec3d(cx, cy, TABLE_TOP / 2.0))
    table.AddScaleOp().Set(Gf.Vec3f(sx, sy, TABLE_TOP))
    UsdPhysics.CollisionAPI.Apply(table.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(table.GetPrim()).Bind(material(stage, "/World/Looks/Table", TABLE_COLOR))

    stage.GetRootLayer().Save()
    print(f"room at {ROOM_OFFSET}; table {sx} x {sy} m at ({cx}, {cy}) m, top at {TABLE_TOP} m")


if __name__ == "__main__":
    main()
