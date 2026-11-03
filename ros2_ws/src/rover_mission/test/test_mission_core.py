"""Unit tests of the mission state machine with a fake IO (Stage 7, rule 4: the executive logic on its own)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_mission_core.mission_core import Config, Mission, Point, State  # noqa: E402

POINTS = [Point(f"IP-0{i}", f"ASSET-{i}", i, 0, 0, -90, -10) for i in range(1, 6)]
GOOD = {"result": {"severity_grade": "moderate", "corroded_area_ratio": 0.15, "confidence": 0.7}}


class FakeIO:
    """Scriptable IO: nav_fail / percep_fail map point -> number of failures before success; delay adds sim seconds."""

    def __init__(self, nav_fail=None, percep_fail=None, delay=None, soc=None, home_ok=True, bad_record=None):
        self.t, self.nav_fail, self.percep_fail = 0.0, dict(nav_fail or {}), dict(percep_fail or {})
        self.delay, self.soc, self.home_ok, self.bad = dict(delay or {}), soc, home_ok, set(bad_record or ())
        self.current, self.log_ev, self.calls = None, [], []

    def now(self):
        return self.t

    def battery_soc(self):
        return self.soc(self) if callable(self.soc) else self.soc

    def navigate(self, p):
        self.t += 30
        self.current = p.point_id
        self.calls.append(("nav", p.point_id))
        if self.nav_fail.get(p.point_id, 0) > 0:
            self.nav_fail[p.point_id] -= 1
            return False
        return True

    def aim(self, pan, tilt):
        self.t += 2
        return True

    def inspect(self, pid, aid, timeout_s):
        self.t += 1 + self.delay.get(pid, 0)
        self.calls.append(("inspect", pid))
        if self.percep_fail.get(pid, 0) > 0:
            self.percep_fail[pid] -= 1
            return False, None, "injected failure"
        if pid in self.bad:
            return True, {"result": {"severity_grade": "purple"}}, "bad record"
        return True, dict(GOOD, point_id=pid), "ok"

    def go_home(self):
        self.t += 30
        return self.home_ok

    def dock(self):
        self.t += 10
        return {"ok": True}

    def log(self, ev):
        self.log_ev.append(ev)


def status(rep):
    return [p["status"] for p in rep["points"]]


def test_nominal_mission_inspects_all_and_docks():
    rep = Mission(POINTS, FakeIO(soc=0.9)).run()
    assert status(rep) == ["inspected"] * 5
    assert rep["home_reached"] and rep["dock"]["ok"] and rep["aborted"] is None
    states = [e["state"] for e in rep["events"]]
    for s in ("IDLE", "NAVIGATE", "ALIGN", "SCAN", "ANALYSE", "LOG", "NEXT", "RETURN_HOME", "DOCK", "DONE"):
        assert s in states
    assert states[0] == "IDLE" and states[-1] == "DONE"


def test_navigation_fails_twice_marks_inaccessible_and_continues():
    io = FakeIO(nav_fail={"IP-02": 2})
    rep = Mission(POINTS, io).run()
    assert status(rep) == ["inspected", "inaccessible", "inspected", "inspected", "inspected"]
    assert rep["points"][1]["nav_attempts"] == 2
    assert ("inspect", "IP-02") not in io.calls


def test_navigation_retry_succeeds_on_second_attempt():
    rep = Mission(POINTS, FakeIO(nav_fail={"IP-03": 1})).run()
    assert status(rep)[2] == "inspected" and rep["points"][2]["nav_attempts"] == 2


def test_perception_retries_once():
    rep = Mission(POINTS, FakeIO(percep_fail={"IP-04": 1})).run()
    assert status(rep)[3] == "inspected" and rep["points"][3]["perception_attempts"] == 2


def test_perception_fails_twice_gives_up():
    rep = Mission(POINTS, FakeIO(percep_fail={"IP-04": 5})).run()
    assert status(rep)[3] == "perception_failed" and rep["points"][3]["perception_attempts"] == 2
    assert status(rep)[4] == "inspected"


def test_invalid_record_counts_as_perception_failure():
    rep = Mission(POINTS, FakeIO(bad_record={"IP-01"})).run()
    assert status(rep)[0] == "perception_failed"


def test_low_battery_aborts_remaining_and_docks():
    soc = lambda io: 0.9 if len([c for c in io.calls if c[0] == "nav"]) < 2 else 0.2  # noqa: E731
    rep = Mission(POINTS, FakeIO(soc=soc)).run()
    assert status(rep) == ["inspected", "inspected", "skipped_low_battery", "skipped_low_battery", "skipped_low_battery"]
    assert "low battery" in rep["aborted"] and rep["home_reached"] and rep["dock"]["ok"]


def test_inspection_timeout_moves_on():
    rep = Mission(POINTS, FakeIO(delay={"IP-05": 500}), Config(inspection_timeout_s=60)).run()
    assert status(rep)[4] == "inspection_timeout"
    assert status(rep)[:4] == ["inspected"] * 4
    nexts = [e["point"] for e in rep["events"] if e["state"] == State.NEXT.value]
    assert sorted(nexts) == sorted(p.point_id for p in POINTS)        # one NEXT per point (the 2026-10-22 faults run logged two)


def test_unknown_battery_does_not_abort():
    rep = Mission(POINTS, FakeIO(soc=None)).run()
    assert rep["aborted"] is None and status(rep) == ["inspected"] * 5


def test_home_unreachable_skips_dock():
    rep = Mission(POINTS, FakeIO(home_ok=False)).run()
    assert rep["home_reached"] is False and rep["dock"] is None
    assert rep["events"][-1]["state"] == State.DONE.value


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
