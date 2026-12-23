"""Append-only log of the steps the session takes to perform an action.

Library code calls step("...") at each meaningful stage; the bridge records
the start/end of every action itself and serves the log at GET /steps, so
the dashboard can show what is happening while a long action runs. Thread
safe: steps are written on the main thread and read by HTTP threads.
"""
import threading
import time

_MAX = 500
_lock = threading.Lock()
_steps: list[dict] = []
_next_id = 1


def step(message: str, status: str = "info") -> None:
    """status: info | start | ok | error"""
    global _next_id
    with _lock:
        _steps.append({"id": _next_id, "t": round(time.time(), 3), "status": status, "message": message})
        _next_id += 1
        del _steps[:-_MAX]


def since(last_id: int = 0) -> list[dict]:
    with _lock:
        return [s for s in _steps if s["id"] > last_id]
