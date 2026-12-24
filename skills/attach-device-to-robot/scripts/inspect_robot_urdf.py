#!/usr/bin/env python3
"""Inspect any URDF before attaching a device. Robot-agnostic, stdlib only.

Usage: inspect_robot_urdf.py robot.urdf [--json]
Prints: root, link/joint counts, kinematic tree, movable joints with limits,
leaf links, mimic joints, fixed-to-world root, floating base, total mass,
mesh path styles and scale, links that look like existing sensors/tools, warnings.
"""
import json, re, sys, xml.etree.ElementTree as ET
from pathlib import Path

SENSOR_RE = re.compile(r"cam|lidar|laser|imu|gps|depth|rgb|optical|stereo|sensor|tcp|tool0|flange|ee_|end_?eff|gripper|hand|finger", re.I)

def f3(s, d="0 0 0"):
    return [float(v) for v in (s or d).split()]

def main(path, as_json=False):
    root = ET.parse(path).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    children, parent_of, jinfo = {}, {}, {}
    for j in joints:
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        children.setdefault(p, []).append((j.get("name"), c))
        parent_of[c] = (j.get("name"), p)
        lim = j.find("limit")
        mim = j.find("mimic")
        jinfo[j.get("name")] = dict(
            type=j.get("type"), parent=p, child=c,
            xyz=f3(j.find("origin").get("xyz") if j.find("origin") is not None else None),
            rpy=f3(j.find("origin").get("rpy") if j.find("origin") is not None else None),
            axis=f3(j.find("axis").get("xyz") if j.find("axis") is not None else None, "1 0 0"),
            lower=lim.get("lower") if lim is not None else None,
            upper=lim.get("upper") if lim is not None else None,
            effort=lim.get("effort") if lim is not None else None,
            mimic=mim.get("joint") if mim is not None else None)
    roots = [n for n in links if n not in parent_of]
    leaves = [n for n in links if n not in children]
    mass, no_inertial, mesh_styles, scales = 0.0, [], set(), set()
    for n, l in links.items():
        m = l.find("inertial/mass")
        if m is None: no_inertial.append(n)
        else: mass += float(m.get("value"))
        for mesh in l.iter("mesh"):
            fn = mesh.get("filename", "")
            mesh_styles.add("package://" if fn.startswith("package://") else
                            "file://" if fn.startswith("file://") else
                            "absolute" if fn.startswith("/") else "relative")
            if mesh.get("scale"): scales.add(mesh.get("scale"))
    movable = {k: v for k, v in jinfo.items() if v["type"] in ("revolute", "continuous", "prismatic", "floating", "planar")}
    sensorish = [n for n in links if SENSOR_RE.search(n)]
    warn = []
    if len(roots) != 1: warn.append(f"{len(roots)} root links {roots}: expected 1")
    if "floating" in {v["type"] for v in jinfo.values()}: warn.append("floating joint present: base is free (humanoid/rover/drone style)")
    if any(v["mimic"] for v in jinfo.values()): warn.append("mimic joints present: removing one of a pair breaks the other")
    if no_inertial: warn.append(f"{len(no_inertial)} links without <inertial> (massless frames): {no_inertial[:6]}")
    if "package://" in mesh_styles: warn.append("package:// mesh paths need the package root when rebasing")
    if scales: warn.append(f"mesh scale used {sorted(scales)}: check units (mm vs m)")
    if len(leaves) > 3: warn.append(f"{len(leaves)} leaf links: 'the end effector' is ambiguous, ask the user which link")
    out = dict(file=str(path), robot=root.get("name"), roots=roots, n_links=len(links), n_joints=len(joints),
               movable_joints=movable, leaf_links=leaves, sensor_or_tool_like_links=sensorish,
               total_mass_kg=round(mass, 4), mesh_path_styles=sorted(mesh_styles), warnings=warn)
    if as_json:
        print(json.dumps(out, indent=1)); return
    print(f"robot {out['robot']}  links {len(links)}  joints {len(joints)}  mass {mass:.4f} kg")
    def walk(n, d=0):
        for jn, c in children.get(n, []):
            j = jinfo[jn]
            lim = f" [{j['lower']},{j['upper']}]" if j["lower"] is not None else ""
            print("  " * d + f"- {c}  <- {jn} ({j['type']}{lim}) xyz={j['xyz']}")
            walk(c, d + 1)
    for r in roots:
        print(r); walk(r, 1)
    print("leaf links:", leaves)
    print("sensor/tool-like links:", sensorish)
    for w in warn: print("WARNING:", w)

if __name__ == "__main__":
    if len(sys.argv) < 2: sys.exit(__doc__)
    main(Path(sys.argv[1]), "--json" in sys.argv)
