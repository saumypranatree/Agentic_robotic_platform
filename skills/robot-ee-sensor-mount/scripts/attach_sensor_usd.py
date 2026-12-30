#!/usr/bin/env python3
"""Non-destructively attach a camera or LiDAR USD onto a robot arm's end effector.

Creates a .usda overlay sublayering the base robot USD, aligns the sensor's rear
face flush against the flange center (via `mount_back` anchor or bounding-box
fallback), places a UsdGeom.Camera outside the front lens aligned to the flange
normal, and enforces single-ArticulationRootAPI physics rules.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "lib"))
from agentic_robotics import placement  # noqa: E402
from agentic_robotics.camera_view import lens_axes, tool_face  # noqa: E402
from agentic_robotics.physics_check import _own_range, mesh_range  # noqa: E402

AXES = ("+X", "+Y", "+Z", "-X", "-Y", "-Z")


def find_mount_prim(stage: Usd.Stage, mount_link: str) -> Usd.Prim | None:
    """Resolve mount link by exact prim path, prim name, or displayName metadata."""
    exact = stage.GetPrimAtPath(mount_link)
    if exact and exact.IsValid():
        return exact

    for prim in stage.Traverse():
        if prim.GetName() == mount_link or prim.GetDisplayName() == mount_link:
            return prim
    return None


def find_named_child(root_prim: Usd.Prim, target_name: str) -> Usd.Prim | None:
    for prim in Usd.PrimRange(root_prim):
        if prim.GetName() == target_name or prim.GetDisplayName() == target_name:
            return prim
    return None


def strip_subordinate_articulation_roots(root_prim: Usd.Prim) -> list[str]:
    removed = []
    for prim in Usd.PrimRange(root_prim):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            removed.append(str(prim.GetPath()))
    return removed


def strip_rigid_bodies(root_prim: Usd.Prim) -> list[str]:
    removed = []
    for prim in Usd.PrimRange(root_prim):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
            removed.append(str(prim.GetPath()))
    return removed


def solve_mount(base_stage, ee_prim, stage, mount_prim, housing_prim, flange_axis, clearance):
    """Back of the sensor on the link's outer face, lens looking away from the link: the same measured placement
    build_robot uses (lib/agentic_robotics/placement.py). Everything is in the mount link's frame.

    Returns (align matrix, lens camera matrix, info). The face is measured from the link's own geometry unless
    `flange_axis` is given (+Z when the link has no geometry); a sensor whose lens direction cannot be read is not
    turned and `lens_from` is null."""
    mpu = UsdGeom.GetStageMetersPerUnit(base_stage) or 1.0
    boxed = lambda r: (tuple(v * mpu for v in r.GetMin()), tuple(v * mpu for v in r.GetMax()))  # noqa: E731
    bodies = {str(p.GetPath()) for p in base_stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    own = _own_range(ee_prim, bodies, UsdGeom, Usd, Gf, ee_prim)
    link_box = boxed(own) if own is not None else ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    tool = tool_face(base_stage, ee_prim)
    middle = None if tool is None else tuple(v * mpu for v in tool[1])
    face = ("XYZ".index(flange_axis[1]), 1 if flange_axis[0] == "+" else -1) if flange_axis else (tool[0] if tool else placement.outward_face(link_box)) or (2, 1)
    out = [float(face[1]) if i == face[0] else 0.0 for i in range(3)]

    sensor = mesh_range(housing_prim, mount_prim) if housing_prim else Gf.Range3d()
    sensor_box = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) if sensor.IsEmpty() else boxed(sensor)
    lens = lens_axes(stage, housing_prim, mount_prim) if housing_prim else None
    world_up = UsdGeom.XformCache().GetLocalToWorldTransform(ee_prim).GetInverse().TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
    look = lens["lens"] if lens else out
    any_up = [1.0 if i == (face[0] + 1) % 3 else 0.0 for i in range(3)]
    pose = placement.mount_pose(link_box, sensor_box, look, lens["up"] if lens else any_up, list(world_up), face, middle)
    rot = pose["rotation"] if lens else [[1.0 if r == c else 0.0 for c in range(3)] for r in range(3)]
    if not lens:
        pose = placement.place_on_outer_face(link_box, sensor_box, face, middle)
    shift = Gf.Vec3d(*[(d + clearance * o) / mpu for d, o in zip(pose["delta"], out)])

    align = Gf.Matrix4d(1.0)
    align.SetRotateOnly(Gf.Matrix3d(*[rot[r][c] for c in range(3) for r in range(3)]))  # USD matrices act on rows
    align.SetTranslateOnly(shift)

    up = placement.apply(rot, lens["up"]) if lens else any_up
    right = Gf.Cross(Gf.Vec3d(*out), Gf.Vec3d(*up)).GetNormalized()
    up = Gf.Cross(right, Gf.Vec3d(*out))
    front = placement.rotated_box(sensor_box, rot)
    centre, half = placement.centre(front), placement.size(front)[face[0]] / 2.0
    eye = Gf.Vec3d(*[(centre[i] + pose["delta"][i] + out[i] * (half + 2.0 * clearance)) / mpu for i in range(3)])
    camera = Gf.Matrix4d(1.0)
    camera.SetRotateOnly(Gf.Matrix3d(*right, *up, *[-v for v in out]))
    camera.SetTranslateOnly(eye)
    return align, camera, {"face": pose["face"], "lens_from": lens["source"] if lens else None}


def attach_sensor(args: argparse.Namespace) -> int:
    robot_usd = str(Path(args.robot_usd).resolve())
    sensor_usd = str(Path(args.sensor_usd).resolve()) if args.sensor_usd else None
    out_path = Path(args.output).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    base_stage = Usd.Stage.Open(robot_usd)
    if base_stage is None:
        print(f"Error: failed to open robot USD: {robot_usd}", file=sys.stderr)
        return 1

    meters_per_unit = UsdGeom.GetStageMetersPerUnit(base_stage) or 1.0
    scale = 1.0 / meters_per_unit

    ee_prim = find_mount_prim(base_stage, args.mount_link)
    if ee_prim is None:
        print(f"Error: mount link '{args.mount_link}' not found in {robot_usd}", file=sys.stderr)
        return 1
    ee_path = str(ee_prim.GetPath())

    overlay_layer = Sdf.Layer.CreateNew(str(out_path))
    overlay_layer.subLayerPaths.append(robot_usd)
    stage = Usd.Stage.Open(overlay_layer)
    stage.SetEditTarget(overlay_layer)
    # The overlay must be loadable as a robot on its own (a reference needs a default prim), so it repeats the
    # base robot's default prim, up axis and units; otherwise Isaac Sim loads an empty prim.
    base_default = base_stage.GetDefaultPrim()
    if base_default:
        stage.SetDefaultPrim(stage.GetPrimAtPath(base_default.GetPath()))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(base_stage))
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)

    mount_root_path = f"{ee_path}/{args.sensor_name}_mount"
    mount_xform = UsdGeom.Xform.Define(stage, mount_root_path)
    mount_prim = mount_xform.GetPrim()

    housing_prim = None
    alignment_source = "default_origin"
    stripped_roots: list[str] = []
    collider_box_m = None

    if sensor_usd:
        # The alignment goes on its own parent Xform: the camera USD's root usually carries translate/orient/scale
        # ops of its own, and adding another translate op to it raises an error.
        align_xform = UsdGeom.Xform.Define(stage, f"{mount_root_path}/housing_align")
        housing_xform = UsdGeom.Xform.Define(stage, f"{mount_root_path}/housing_align/housing")
        housing_prim = housing_xform.GetPrim()
        housing_prim.GetReferences().AddReference(sensor_usd)

        stripped_roots = strip_subordinate_articulation_roots(housing_prim)
        strip_rigid_bodies(housing_prim)  # the camera is part of the flange link, never a body of its own

    align, lens_pose, solved = solve_mount(base_stage, ee_prim, stage, mount_prim, housing_prim, args.flange_axis, args.clearance_m)

    if sensor_usd:
        mount_back = find_named_child(housing_prim, "mount_back")
        lens_anchor = find_named_child(housing_prim, "lens_optical")

        if mount_back is not None:
            xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            rel_mat = xform_cache.GetLocalToWorldTransform(mount_back) * xform_cache.GetLocalToWorldTransform(
                housing_prim
            ).GetInverse()
            inv_mat = rel_mat.GetInverse()
            align_xform.AddTransformOp().Set(inv_mat)
            alignment_source = "mount_back_anchor"
            if lens_anchor is not None:
                lens_mat = xform_cache.GetLocalToWorldTransform(lens_anchor) * xform_cache.GetLocalToWorldTransform(
                    mount_back
                ).GetInverse()
                lens_pose = Gf.Matrix4d(lens_pose)
                lens_pose.SetTranslateOnly(lens_mat.ExtractTranslation())
        else:
            align_xform.AddTransformOp().Set(align)
            alignment_source = "bbox_rear_flush"

    if args.attachment_mode == "collider":
        # The camera is part of the flange link, not a body of its own (a RigidBodyAPI inside the link, or a
        # fixed joint to such a prim, makes PhysX throw the arm around). A box collider with a mass adds the
        # camera's shape and weight to the link, the same way build_robot does for a camera USD.
        box = mesh_range(stage.GetPrimAtPath(f"{mount_root_path}/housing_align/housing"), stage.GetPrimAtPath(mount_root_path)) if sensor_usd else Gf.Range3d()
        if not box.IsEmpty():
            collider = UsdGeom.Cube.Define(stage, f"{mount_root_path}/collider")
            collider.CreateSizeAttr(1.0)
            common = UsdGeom.XformCommonAPI(collider)
            centre, size = (box.GetMin() + box.GetMax()) * 0.5, box.GetSize()
            common.SetTranslate(Gf.Vec3d(centre[0], centre[1], centre[2]))
            common.SetScale(Gf.Vec3f(size[0], size[1], size[2]))
            collider.CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
            if args.mass_kg > 0.0:
                UsdPhysics.MassAPI.Apply(collider.GetPrim()).CreateMassAttr(args.mass_kg)
            collider_box_m = [round(v * meters_per_unit, 4) for v in size]

    sensor_prim_path = f"{mount_root_path}/{args.sensor_name}"
    if args.sensor_kind in ("rgb_camera", "rgbd_camera"):
        cam = UsdGeom.Camera.Define(stage, sensor_prim_path)
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(args.clip_near_m * scale, args.clip_far_m * scale))
        cam_xform = UsdGeom.Xformable(cam)
        cam_xform.AddTransformOp().Set(lens_pose)
    elif args.sensor_kind == "rtx_lidar":
        lidar = stage.DefinePrim(sensor_prim_path, "OmniLidar")
        lidar_xform = UsdGeom.Xformable(lidar)
        lidar_xform.AddTranslateOp().Set(lens_pose.ExtractTranslation())
        if args.lidar_profile:
            lidar.CreateAttribute("omni:sensor:Core:profile", Sdf.ValueTypeNames.String).Set(args.lidar_profile)

    overlay_layer.Save()

    print(
        json.dumps(
            {
                "output_usda": str(out_path),
                "ee_prim_path": ee_path,
                "sensor_prim_path": sensor_prim_path,
                "attachment_mode": args.attachment_mode,
                "alignment_source": alignment_source,
                "lens_local_pos": list(lens_pose.ExtractTranslation()),
                **solved,
                "stripped_articulation_roots": stripped_roots,
                "collider_box_m": collider_box_m,
                "meters_per_unit": meters_per_unit,
            },
            indent=2,
        )
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Attach a camera/LiDAR USD onto a robot arm end effector.")
    parser.add_argument("--robot-usd", required=True, help="Path to base arm_only.usd")
    parser.add_argument("--sensor-usd", default=None, help="Optional path to sensor housing camera.usd")
    parser.add_argument("--mount-link", required=True, help="Target end-effector link/prim name or path")
    parser.add_argument("--flange-axis", default=None, choices=AXES, help="outward axis of the link (default: measured from its geometry)")
    parser.add_argument(
        "--sensor-kind",
        default="rgb_camera",
        choices=("rgb_camera", "rgbd_camera", "rtx_lidar", "generic_mount"),
    )
    parser.add_argument("--sensor-name", default="ee_camera")
    parser.add_argument("--attachment-mode", default="passive", choices=("passive", "collider"))
    parser.add_argument("--mass-kg", type=float, default=0.1, help="Camera mass in collider mode (kg)")
    parser.add_argument("--clearance-m", type=float, default=0.001, help="Rear-face clearance in meters")
    parser.add_argument("--clip-near-m", type=float, default=0.02)
    parser.add_argument("--clip-far-m", type=float, default=10.0)
    parser.add_argument("--lidar-profile", default=None)
    parser.add_argument("--output", required=True, help="Output .usda overlay path")
    args = parser.parse_args()
    return attach_sensor(args)


if __name__ == "__main__":
    raise SystemExit(main())
