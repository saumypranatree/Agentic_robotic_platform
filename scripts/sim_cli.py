#!/usr/bin/env python3
"""Call one action on the running Isaac Sim bridge and print the JSON reply.

    python3 scripts/sim_cli.py inspect_upload '{"upload_id": "u1abc"}'
    python3 scripts/sim_cli.py list_robots
    python3 scripts/sim_cli.py wait            # block until a restarting sim answers again (at most 100 s)

This is how the orchestrator's agents reach the sim: plain HTTP from the host, standard library
only, so it works without the MCP server (and from any agent runtime that can run a shell command).
Exit code 1 if the sim is unreachable or the reply carries an error message.
"""
import json
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

BRIDGE = "http://127.0.0.1:8765"
CONTAINER_REPO = "/workspace/agentic_robotics"  # the repo as the sim container sees it
HOST_REPO = str(Path(__file__).resolve().parents[1])


def call(action: str, args: dict | None = None, timeout: float = 600) -> dict:
    request = urllib.request.Request(BRIDGE, data=json.dumps({"action": action, "args": args or {}}).encode(),
                                     method="POST")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as reply:
            return json.loads(reply.read())
    except (urllib.error.URLError, OSError) as exc:
        return {"error": f"Isaac Sim is not reachable at {BRIDGE}: {exc}"}


def wait(limit_s: float = 100, every_s: float = 5) -> dict:
    """Poll until the sim answers. The limit stays under a shell tool's usual two minutes: call it again if needed."""
    end = time.monotonic() + limit_s
    while True:
        reply = call("list_robots", timeout=10)
        if not reply.get("error") or time.monotonic() >= end:
            return reply
        time.sleep(every_s)


def main(argv: list[str]) -> int:
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 2
    try:
        args = json.loads(argv[1]) if len(argv) > 1 else {}
    except json.JSONDecodeError as exc:
        print(json.dumps({"error": f"arguments must be a JSON object: {exc}"}))
        return 2
    if not isinstance(args, dict):
        print(json.dumps({"error": "arguments must be a JSON object"}))
        return 2
    result = wait() if argv[0] == "wait" else call(argv[0], args)
    # Paths come back as the container sees them; agents run on the host.
    print(json.dumps(result, indent=1).replace(CONTAINER_REPO, HOST_REPO))
    return 1 if isinstance(result.get("error"), str) else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
