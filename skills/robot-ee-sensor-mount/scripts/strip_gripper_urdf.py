#!/usr/bin/env python3
"""Inspect a URDF kinematic tree and strip a downstream gripper subtree cleanly.

Uses only the Python standard library so it works in lightweight CPU environments.
"""

from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

PREFERRED_FLANGE_NAMES = (
    "flange",
    "ee_link",
    "wrist_3_link",
    "wrist_2_link",
    "link_6",
    "link_7",
    "panda_link8",
    "tool0",
)

GRIPPER_KEYWORDS = (
    "gripper",
    "finger",
    "hand",
    "robotiq",
    "knuckle",
    "pad",
    "claw",
    "jaw",
    "suction",
    "vacuum",
)


def parse_urdf(urdf_path: Path):
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    links = [el.attrib["name"] for el in root.findall("link") if "name" in el.attrib]
    children_by_link: dict[str, list[tuple[str, str, str]]] = defaultdict(list)
    parent_by_link: dict[str, tuple[str, str]] = {}

    for joint in root.findall("joint"):
        jname = joint.attrib.get("name", "")
        jtype = joint.attrib.get("type", "fixed")
        parent_el = joint.find("parent")
        child_el = joint.find("child")
        if parent_el is None or child_el is None:
            continue
        parent = parent_el.attrib["link"]
        child = child_el.attrib["link"]
        children_by_link[parent].append((child, jname, jtype))
        parent_by_link[child] = (parent, jname)

    return tree, root, links, children_by_link, parent_by_link


def is_gripper_name(name: str) -> bool:
    low = name.lower()
    return any(kw in low for kw in GRIPPER_KEYWORDS)


def rank_mount_candidates(
    links: list[str],
    children_by_link: dict[str, list[tuple[str, str, str]]],
) -> list[dict]:
    candidates = []
    for link in links:
        score = 0
        reasons = []
        low = link.lower()
        children = children_by_link.get(link, [])

        for idx, pref in enumerate(PREFERRED_FLANGE_NAMES):
            if low == pref or low.endswith(f"_{pref}"):
                score += 100 - idx * 5
                reasons.append(f"matches preferred name '{pref}'")
                break

        if low == "tool0" or low.endswith("_tool0"):
            score -= 10
            reasons.append("REP-199 prefers mounting on 'flange' rather than modifying 'tool0'")

        if is_gripper_name(link):
            score -= 60
            reasons.append("looks like a gripper/finger link")

        if children and all(is_gripper_name(c) or is_gripper_name(j) for c, j, _ in children):
            score += 45
            reasons.append("direct parent of gripper subtree")

        if len(children) >= 2 and not is_gripper_name(link):
            score += 20
            reasons.append("pre-branching wrist candidate")

        if not children and not is_gripper_name(link):
            score += 15
            reasons.append("terminal non-gripper leaf link")

        if score > 0:
            candidates.append(
                {
                    "link": link,
                    "score": score,
                    "children": [c for c, _, _ in children],
                    "reasons": reasons,
                }
            )

    candidates.sort(key=lambda item: item["score"], reverse=True)
    return candidates


def collect_downstream(
    start_link: str,
    children_by_link: dict[str, list[tuple[str, str, str]]],
) -> tuple[set[str], set[str]]:
    links_to_remove: set[str] = set()
    joints_to_remove: set[str] = set()
    stack = [start_link]

    while stack:
        current = stack.pop()
        for child, jname, _ in children_by_link.get(current, []):
            joints_to_remove.add(jname)
            if child not in links_to_remove:
                links_to_remove.add(child)
                stack.append(child)

    return links_to_remove, joints_to_remove


def cmd_inspect(args: argparse.Namespace) -> int:
    urdf_path = Path(args.urdf)
    _, root, links, children_by_link, parent_by_link = parse_urdf(urdf_path)
    roots = [l for l in links if l not in parent_by_link]
    leaves = [l for l in links if not children_by_link.get(l)]
    candidates = rank_mount_candidates(links, children_by_link)

    payload = {
        "robot_name": root.attrib.get("name", "unknown"),
        "link_count": len(links),
        "root_links": roots,
        "leaf_links": leaves,
        "mount_candidates": candidates[:8],
    }
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        print(f"Robot: {payload['robot_name']} ({payload['link_count']} links)")
        print(f"Root links: {', '.join(roots)}")
        print("Top mount candidates:")
        for c in payload["mount_candidates"]:
            print(f"  - {c['link']} (score={c['score']}): {', '.join(c['reasons'])}")
    return 0


def cmd_strip(args: argparse.Namespace) -> int:
    urdf_path = Path(args.urdf)
    tree, root, links, children_by_link, _ = parse_urdf(urdf_path)

    if args.keep_link not in links:
        print(f"Error: link '{args.keep_link}' not found in {urdf_path}", file=sys.stderr)
        return 1

    links_to_remove, joints_to_remove = collect_downstream(args.keep_link, children_by_link)

    for el in list(root):
        if el.tag == "link" and el.attrib.get("name") in links_to_remove:
            root.remove(el)
        elif el.tag == "joint" and el.attrib.get("name") in joints_to_remove:
            root.remove(el)
        elif el.tag == "gazebo" and el.attrib.get("reference") in (links_to_remove | joints_to_remove):
            root.remove(el)
        elif el.tag == "transmission":
            joint_el = el.find("joint")
            if joint_el is not None and joint_el.attrib.get("name") in joints_to_remove:
                root.remove(el)

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    print(
        json.dumps(
            {
                "output": str(out_path),
                "kept_tip_link": args.keep_link,
                "removed_links": sorted(links_to_remove),
                "removed_joints": sorted(joints_to_remove),
            },
            indent=2,
        )
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Inspect URDF and strip downstream gripper subtree.")
    sub = parser.add_subparsers(dest="command", required=True)

    p_inspect = sub.add_parser("inspect", help="Inspect kinematic tree and rank mount candidates.")
    p_inspect.add_argument("urdf", help="Path to input .urdf file")
    p_inspect.add_argument("--json", action="store_true", help="Output JSON")
    p_inspect.set_defaults(func=cmd_inspect)

    p_strip = sub.add_parser("strip", help="Remove all links/joints downstream of --keep-link.")
    p_strip.add_argument("urdf", help="Path to input .urdf file")
    p_strip.add_argument("--keep-link", required=True, help="Wrist/flange link to keep as new tip")
    p_strip.add_argument("--output", required=True, help="Path to write arm-only .urdf")
    p_strip.set_defaults(func=cmd_strip)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
