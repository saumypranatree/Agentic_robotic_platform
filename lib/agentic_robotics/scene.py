"""Builds the environment a robot gets onboarded into.

Deliberately minimal for now: a ground plane, a light, and an optional static
table so an arm has something at a reachable height to interact with. Loading
a full pre-built scene (e.g. the existing LV-panel digital twin) is a one-line
extension -- pass its USD path to `reference_usd` -- but generating or
downloading environments from asset libraries (Sketchfab, NVIDIA's asset
packs, etc.) is out of scope here; that is the separate, later-stage
environment-generation agent the user described.
"""


TABLE_PATH = "/World/Table"
TABLE_W, TABLE_D, TABLE_H = 0.6, 0.6, 0.4
TABLE_X = 0.55  # centre; offset forward so a floor-mounted arm at the origin doesn't overlap it


def table_mount_position() -> list[float]:
    """World base position that puts an arm on the tabletop, at its back
    edge, reaching forward (+X) over the surface."""
    return [TABLE_X - TABLE_W / 2 + 0.08, 0.0, TABLE_H]


def build_environment(world, add_table: bool = True, reference_usd: str | None = None,
                       reference_prim: str = "/World/Environment") -> dict:
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
    from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage

    world.scene.add_default_ground_plane()
    stage = get_current_stage()

    light = UsdLux.DistantLight.Define(stage, "/World/DistantLight")
    light.CreateIntensityAttr(1000)

    report = {"ground_plane": True, "light": True, "table": False, "reference_usd": None}

    if add_table:
        table = UsdGeom.Cube.Define(stage, TABLE_PATH)
        table.CreateSizeAttr(1.0)
        xform = UsdGeom.Xformable(table.GetPrim())
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(TABLE_X, 0.0, TABLE_H / 2.0))
        xform.AddScaleOp().Set(Gf.Vec3f(TABLE_W, TABLE_D, TABLE_H))
        UsdPhysics.CollisionAPI.Apply(table.GetPrim())
        report["table"] = True
        report["table_path"] = TABLE_PATH
        report["table_top_z"] = TABLE_H
        report["table_center_xy"] = [TABLE_X, 0.0]

    if reference_usd:
        add_reference_to_stage(reference_usd, reference_prim)
        report["reference_usd"] = reference_prim

    return report
