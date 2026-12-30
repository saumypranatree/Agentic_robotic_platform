#!/usr/bin/env python3
"""Tier-1 static validator for pruned URDFs and mounted OpenUSD overlays."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def validate_urdf(urdf_path: Path) -> list[str]:
    errors: list[str] = []
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    links = {el.attrib["name"] for el in root.findall("link") if "name" in el.attrib}

    for joint in root.findall("joint"):
        jname = joint.attrib.get("name", "<unnamed>")
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or parent.attrib.get("link") not in links:
            errors.append(f"URDF joint '{jname}' references missing parent link")
        if child is None or child.attrib.get("link") not in links:
            errors.append(f"URDF joint '{jname}' references missing child link")

    if shutil.which("check_urdf"):
        proc = subprocess.run(["check_urdf", str(urdf_path)], capture_output=True, text=True)
        if proc.returncode != 0:
            errors.append(f"check_urdf failed: {proc.stderr.strip() or proc.stdout.strip()}")

    return errors


def validate_usd(usd_path: Path) -> list[str]:
    errors: list[str] = []
    try:
        from pxr import Usd, UsdPhysics
    except ImportError:
        return ["pxr (usd-core) is not installed in this Python environment"]

    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        return [f"Failed to open USD stage: {usd_path}"]

    articulation_roots = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            articulation_roots.append(str(prim.GetPath()))

        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            ancestor = prim.GetParent()
            while ancestor and ancestor.IsValid() and ancestor != stage.GetPseudoRoot():
                if ancestor.HasAPI(UsdPhysics.RigidBodyAPI):
                    errors.append(
                        f"Nested RigidBodyAPI: {prim.GetPath()} is inside {ancestor.GetPath()}"
                    )
                    break
                ancestor = ancestor.GetParent()

        if prim.IsA(UsdPhysics.FixedJoint):
            joint = UsdPhysics.FixedJoint(prim)
            body1_targets = joint.GetBody1Rel().GetTargets()
            if not body1_targets:
                errors.append(f"FixedJoint {prim.GetPath()} has no body1 target")
            else:
                target_prim = stage.GetPrimAtPath(body1_targets[0])
                if not target_prim.IsValid() or not target_prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    errors.append(
                        f"FixedJoint {prim.GetPath()} body1 ({body1_targets[0]}) lacks RigidBodyAPI"
                    )

    if len(articulation_roots) > 1:
        errors.append(f"Multiple ArticulationRootAPI prims found: {articulation_roots}")

    if shutil.which("usdchecker"):
        proc = subprocess.run(["usdchecker", str(usd_path)], capture_output=True, text=True)
        if proc.returncode != 0:
            errors.append(f"usdchecker failed: {proc.stderr.strip() or proc.stdout.strip()}")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description="Tier-1 static validation for URDF and OpenUSD mounts.")
    parser.add_argument("--urdf", default=None, help="Optional pruned URDF path")
    parser.add_argument("--usd", default=None, help="Optional mounted USD/USDA overlay path")
    args = parser.parse_args()

    report: dict[str, object] = {"status": "ok", "urdf_errors": [], "usd_errors": []}
    if args.urdf:
        report["urdf_errors"] = validate_urdf(Path(args.urdf))
    if args.usd:
        report["usd_errors"] = validate_usd(Path(args.usd))

    if report["urdf_errors"] or report["usd_errors"]:
        report["status"] = "failed"

    print(json.dumps(report, indent=2))
    return 0 if report["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
