"""`sim_cli.py wait` returns as soon as the sim answers, and gives up at its limit."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location("sim_cli", Path(__file__).resolve().parents[1] / "scripts" / "sim_cli.py")
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)


def test_wait_returns_when_the_sim_answers_and_gives_up_at_the_limit():
    replies = [{"error": "down"}, {"error": "down"}, {"known": []}]
    C.call = lambda *a, **k: replies.pop(0)
    assert C.wait(limit_s=5, every_s=0) == {"known": []} and not replies
    C.call = lambda *a, **k: {"error": "down"}
    assert C.wait(limit_s=0, every_s=0) == {"error": "down"}
