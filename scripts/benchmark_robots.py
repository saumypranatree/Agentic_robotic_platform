"""Benchmark every registered robot: onboarding, controller tracking, physics audit.

Orchestrator (plain Python, no Isaac needed): runs one fresh Isaac Sim process
per robot x repeat (--worker mode, below), aggregates the results into
runs/benchmark_<timestamp>.json and prints a table. With --baseline <file> it
also prints the change in each metric's mean against an earlier benchmark.

    python3 scripts/benchmark_robots.py --repeats 3 [--robot so101] [--baseline runs/benchmark_X.json]

Worker (needs Isaac's Python; the orchestrator calls it for you):
    ./python.sh scripts/benchmark_robots.py --worker --robot so101 --out result.json
"""
import argparse
import json
import statistics
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

from agentic_robotics.robot_registry import ROBOTS  # noqa: E402

# Metrics where a higher number is worse; used to label deltas.
METRICS = ("onboard_s", "move_s", "max_error", "home1_error", "move_error", "home2_error", "saturated_joints", "physics_issues", "dof_match", "physics_ok")


def worker(robot: str, out: Path) -> None:
    from agentic_robotics.isaac_app import launch_app

    app = launch_app(headless=True)

    from isaacsim.core.api import World
    from isaacsim.core.utils.stage import get_current_stage

    from agentic_robotics.controller import ArmController
    from agentic_robotics.onboarding import onboard_robot
    from agentic_robotics.physics_check import check_robot_physics
    from agentic_robotics.robot_registry import get_robot
    from agentic_robotics.scene import TABLE_PATH, build_environment, table_mount_position

    world = World(stage_units_in_meters=1.0)
    build_environment(world, add_table=True)
    spec = get_robot(robot)

    t0 = time.perf_counter()
    onboard_report, articulation = onboard_robot(world, spec, position=table_mount_position(), rest_on=TABLE_PATH)
    onboard_s = time.perf_counter() - t0

    controller = ArmController(articulation, spec, world)
    # Same gentle demo move as run_controller_demo.py: 25% toward each upper limit.
    target = [spec.home_position[i] + 0.25 * (j.upper - spec.home_position[i]) for i, j in enumerate(spec.joints)]
    t0 = time.perf_counter()
    moves = [controller.home(duration_s=1.5), controller.move_to(target, duration_s=2.5), controller.home(duration_s=1.5)]
    move_s = time.perf_counter() - t0

    physics = check_robot_physics(get_current_stage(), spec.mount_prim, support_prim_path=TABLE_PATH)

    result = {
        "onboard_s": onboard_s,
        "move_s": move_s,
        "max_error": max(m["max_error"] for m in moves),
        "home1_error": moves[0]["max_error"],
        "move_error": moves[1]["max_error"],
        "home2_error": moves[2]["max_error"],
        "saturated_joints": len({i for m in moves for i, s in enumerate(m["effort_saturated"]) if s}),
        "physics_issues": len(physics.get("issues", [])),
        "dof_match": int(bool(onboard_report.get("dof_match_expected"))),
        "physics_ok": int(bool(physics.get("ok"))),
    }
    # Written before app.close(): Kit can tear the process down before buffered output flushes.
    out.write_text(json.dumps(result))
    app.close()


def summarize(values: list[float]) -> dict:
    return {"mean": statistics.fmean(values), "min": min(values), "max": max(values)}


def run_workers(robots: list[str], repeats: int, isaac_dir: Path) -> dict:
    results: dict = {}
    for robot in robots:
        runs = []
        for i in range(repeats):
            with tempfile.TemporaryDirectory() as tmp:
                out = Path(tmp) / "result.json"
                print(f"[{robot}] run {i + 1}/{repeats} ...", flush=True)
                cmd = [str(isaac_dir / "python.sh"), str(Path(__file__).resolve()), "--worker", "--robot", robot, "--out", str(out)]
                proc = subprocess.run(cmd, cwd=isaac_dir, capture_output=True, text=True)
                if not out.exists():
                    print(f"[{robot}] run {i + 1} produced no result (exit {proc.returncode}); last output:\n"
                          + "\n".join(proc.stdout.splitlines()[-5:] + proc.stderr.splitlines()[-5:]), file=sys.stderr)
                    continue
                runs.append(json.loads(out.read_text()))
        results[robot] = {"runs": len(runs), "requested": repeats,
                          "metrics": {m: summarize([r[m] for r in runs]) for m in METRICS} if runs else {}}
    return results


def print_table(results: dict, baseline: dict | None) -> None:
    for robot, data in results.items():
        print(f"\n{robot}  ({data['runs']}/{data['requested']} runs ok)")
        print(f"  {'metric':<18}{'mean':>10}{'min':>10}{'max':>10}" + ("   vs baseline" if baseline else ""))
        for metric, s in data["metrics"].items():
            line = f"  {metric:<18}{s['mean']:>10.4f}{s['min']:>10.4f}{s['max']:>10.4f}"
            base = (baseline or {}).get(robot, {}).get("metrics", {}).get(metric)
            if base:
                line += f"   {s['mean'] - base['mean']:+.4f}"
            print(line)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=sorted(ROBOTS), help="benchmark one robot (default: all)")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--isaac-dir", type=Path, default=Path("/home/saumy/isaacsim"))
    ap.add_argument("--baseline", type=Path, help="an earlier runs/benchmark_*.json to compare against")
    ap.add_argument("--worker", action="store_true", help="internal: run one benchmark inside Isaac Sim")
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()

    if args.worker:
        worker(args.robot, args.out)
        return

    robots = [args.robot] if args.robot else sorted(ROBOTS)
    results = run_workers(robots, args.repeats, args.isaac_dir)
    baseline = json.loads(args.baseline.read_text())["results"] if args.baseline else None
    print_table(results, baseline)

    out = ROOT / "runs" / f"benchmark_{datetime.now():%Y%m%d_%H%M%S}.json"
    out.write_text(json.dumps({"repeats": args.repeats, "results": results}, indent=2))
    print(f"\nSaved {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
