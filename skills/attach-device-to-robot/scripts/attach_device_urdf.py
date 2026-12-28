#!/usr/bin/env python3
"""Attach a device (camera, lidar, IMU, tool, anything) to ANY URDF robot. Stdlib only.

The base URDF is never edited: the output is regenerated from base + device every run
(idempotent), so "remove the device" = use the base file again.

  attach_device_urdf.py --base robot.urdf --device device.urdf --parent LINK \
      --xyz "0 0 0.05" --rpy "0 0 0" --prefix oak_ --out robot_oak.urdf \
      [--device-root LINK] [--remove-subtree LINK ...] [--optical LINK:rgb|none]

--parent        link of the robot the device is fixed to (ask the user; never guess)
--device-root   root link of the device (default: the single link that is nobody's child)
--prefix        added to every device link / joint / material name (use a different prefix per device,
                e.g. lidar_front_ / lidar_rear_ for identical devices)
--remove-subtree  delete this link and everything below it (e.g. a gripper being replaced);
                  refuses if a mimic joint or another device still refers to a removed joint
--optical       add a child frame LINK_optical with the camera optical convention
                (z forward, x right, y down) from a body frame (x forward, y left, z up)
Mesh paths of both files are rewritten relative to the output file; package:// paths are
reported, not guessed. Prints a summary and runs checks; exit code 1 on any failure.
"""
import argparse, copy, math, os, sys, xml.etree.ElementTree as ET
from pathlib import Path

def rebase(root, src_dir, out_dir, problems):
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename", "")
        if fn.startswith("package://") or fn.startswith("file://"):
            problems.append(f"unresolved {fn}: set paths by hand or pass a package root"); continue
        absp = Path(fn) if os.path.isabs(fn) else (src_dir / fn)
        absp = Path(os.path.normpath(absp))
        if not absp.exists(): problems.append(f"mesh not found: {absp}")
        mesh.set("filename", os.path.relpath(absp, out_dir))

def subtree(root, link):
    kids = {}
    for j in root.findall("joint"):
        kids.setdefault(j.find("parent").get("link"), []).append(j)
    links, joints, stack = set(), set(), [link]
    while stack:
        n = stack.pop(); links.add(n)
        for j in kids.get(n, []):
            joints.add(j.get("name")); stack.append(j.find("child").get("link"))
    return links, joints

def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--base", required=True); a.add_argument("--device", required=True)
    a.add_argument("--parent", required=True); a.add_argument("--out", required=True)
    a.add_argument("--xyz", default="0 0 0"); a.add_argument("--rpy", default="0 0 0")
    a.add_argument("--prefix", default="dev_"); a.add_argument("--device-root")
    a.add_argument("--remove-subtree", action="append", default=[])
    a.add_argument("--optical", help="LINK:rgb  add optical frame under this device link")
    a.add_argument("--joint-name")
    A = a.parse_args()
    base_p, dev_p, out_p = Path(A.base).resolve(), Path(A.device).resolve(), Path(A.out).resolve()
    base, dev = ET.parse(base_p).getroot(), ET.parse(dev_p).getroot()
    problems = []

    # 1. remove subtrees (e.g. the gripper)
    removed_joints = set()
    for rm in A.remove_subtree:
        if rm == A.parent: sys.exit(f"cannot remove the parent link {rm}")
        links, joints = subtree(base, rm)
        if not links - {rm} and rm not in {l.get("name") for l in base.findall("link")}:
            sys.exit(f"link {rm} not found")
        joints |= {j.get("name") for j in base.findall("joint") if j.find("child").get("link") == rm}
        removed_joints |= joints
        for e in list(base):
            if (e.tag == "link" and e.get("name") in links) or (e.tag == "joint" and e.get("name") in joints):
                base.remove(e)
        if A.parent in links: sys.exit(f"parent {A.parent} is inside the removed subtree")
        print(f"removed {len(links)} links, {len(joints)} joints below {rm}")

    # After ALL removals: a joint that is still there must not mimic a removed one.
    # (Checking per removal flagged a mimic pair removed together, e.g. both gripper fingers.)
    for j in base.findall("joint"):
        m = j.find("mimic")
        if m is not None and m.get("joint") in removed_joints:
            problems.append(f"mimic joint {j.get('name')} -> {m.get('joint')} refers to a removed joint")

    base_links = {l.get("name") for l in base.findall("link")}
    if A.parent not in base_links: sys.exit(f"parent link {A.parent} not in base (after removals). Links: {sorted(base_links)}")

    # 2. prefix device names
    dev_links = {l.get("name") for l in dev.findall("link")}
    dev_joints = {j.get("name") for j in dev.findall("joint")}
    child_links = {j.find("child").get("link") for j in dev.findall("joint")}
    roots = [n for n in dev_links if n not in child_links]
    root = A.device_root or (roots[0] if len(roots) == 1 else None)
    if root is None: sys.exit(f"device has roots {roots}: pass --device-root")
    dev_mats = {m.get("name") for m in dev.findall("material") if m.get("name")}
    for l in dev.findall("link"): l.set("name", A.prefix + l.get("name"))
    for j in dev.findall("joint"):
        j.set("name", A.prefix + j.get("name"))
        for t in ("parent", "child"): j.find(t).set("link", A.prefix + j.find(t).get("link"))
        m = j.find("mimic")
        if m is not None: m.set("joint", A.prefix + m.get("joint"))
    for m in dev.iter("material"):
        if m.get("name") in dev_mats: m.set("name", A.prefix + m.get("name"))
    clash = {l.get("name") for l in dev.findall("link")} & base_links
    clash |= {j.get("name") for j in dev.findall("joint")} & {j.get("name") for j in base.findall("joint")}
    if clash: sys.exit(f"name clash after prefix: {sorted(clash)}; use another --prefix")

    # 3. rebase meshes
    rebase(base, base_p.parent, out_p.parent, problems)
    rebase(dev, dev_p.parent, out_p.parent, problems)

    # 4. mount joint
    jn = A.joint_name or f"{A.prefix}mount_joint"
    if jn in {j.get("name") for j in base.findall("joint")}: sys.exit(f"joint {jn} already exists")
    mj = ET.Element("joint", name=jn, type="fixed")
    ET.SubElement(mj, "parent", link=A.parent); ET.SubElement(mj, "child", link=A.prefix + root)
    ET.SubElement(mj, "origin", xyz=A.xyz, rpy=A.rpy)
    base.append(mj)
    for e in dev:
        if e.tag in ("link", "joint"): base.append(copy.deepcopy(e))
        elif e.tag == "material" and e.get("name") not in {m.get("name") for m in base.findall("material")}:
            base.append(copy.deepcopy(e))

    # 5. optional optical frame
    if A.optical:
        ln, kind = (A.optical.split(":") + ["rgb"])[:2]
        full = A.prefix + ln
        if full not in {l.get("name") for l in base.findall("link")}: sys.exit(f"--optical link {full} not found")
        ET.SubElement(base, "link", name=full + "_optical")
        oj = ET.SubElement(base, "joint", name=full + "_optical_joint", type="fixed")
        ET.SubElement(oj, "parent", link=full); ET.SubElement(oj, "child", link=full + "_optical")
        ET.SubElement(oj, "origin", xyz="0 0 0", rpy=f"{-math.pi/2:.10f} 0 {-math.pi/2:.10f}")

    # 6. checks
    names = [l.get("name") for l in base.findall("link")]
    jn_all = [j.get("name") for j in base.findall("joint")]
    child_all = [j.find("child").get("link") for j in base.findall("joint")]
    if len(set(names)) != len(names): problems.append("duplicate link names")
    if len(set(jn_all)) != len(jn_all): problems.append("duplicate joint names")
    if len(set(child_all)) != len(child_all): problems.append("a link has two parents")
    for j in base.findall("joint"):
        for t in ("parent", "child"):
            if j.find(t).get("link") not in names: problems.append(f"joint {j.get('name')} {t} link missing")
    top = [n for n in names if n not in child_all]
    if len(top) != 1: problems.append(f"{len(top)} root links {top}")
    if problems:  # never leave a broken variant on disk for something else to pick up
        for p in problems: print("PROBLEM:", p)
        sys.exit(1)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(base)
    ET.ElementTree(base).write(out_p, encoding="utf-8", xml_declaration=True)
    print(f"wrote {out_p}\n  links {len(names)}  joints {len(jn_all)}  mount {A.parent} -> {A.prefix}{root} xyz={A.xyz} rpy={A.rpy}")

main()
