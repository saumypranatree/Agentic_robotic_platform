"""Writes a run's report to disk and stdout.

Kit's process shutdown can tear down before Python's normal stdout buffer
flush happens, so printing JSON isn't reliable on its own (observed: a
report printed right before app.close() never made it into a redirected log
file). Writing the file first makes the result durable regardless.
"""
import json
import sys
from pathlib import Path

RUNS_DIR = Path(__file__).resolve().parents[2] / "runs"


def write_report(name: str, report: dict) -> Path:
    RUNS_DIR.mkdir(parents=True, exist_ok=True)
    out_path = RUNS_DIR / f"{name}.json"
    out_path.write_text(json.dumps(report, indent=2))

    print("REPORT_JSON_START", flush=True)
    print(json.dumps(report, indent=2), flush=True)
    print("REPORT_JSON_END", flush=True)
    sys.stdout.flush()

    return out_path
