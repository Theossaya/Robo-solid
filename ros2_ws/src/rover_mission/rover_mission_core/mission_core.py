"""Inspection mission state machine (Stage 7). Pure logic: no ROS imports, so it is unit-tested with a fake IO.

States: IDLE -> NAVIGATE -> ALIGN -> SCAN -> ANALYSE -> LOG -> NEXT -> ... -> RETURN_HOME -> DOCK -> DONE
Faults (docs/PROJECT_PLAN.md, Stage 7):
  navigation fails `nav_attempts` times (2)           -> point "inaccessible", continue with the next point
  perception (aim or inspect) fails                   -> retry once (`perception_attempts` = 2), then "perception_failed"
  battery state of charge < `battery_abort_soc`       -> abort: remaining points "skipped_low_battery", return and dock
  ALIGN..LOG of one point exceeds `inspection_timeout_s` (sim) -> "inspection_timeout", continue
The IO object provides: now(), battery_soc(), navigate(point), aim(pan, tilt), inspect(point_id, asset_id, timeout_s),
go_home(), dock(), log(event). Every state change is passed to io.log() and kept in the report.
"""
from dataclasses import asdict, dataclass, field
from enum import Enum

GRADES = ("none", "mild", "moderate", "severe")


class State(str, Enum):
    IDLE = "IDLE"
    NAVIGATE = "NAVIGATE"
    ALIGN = "ALIGN"
    SCAN = "SCAN"
    ANALYSE = "ANALYSE"
    LOG = "LOG"
    NEXT = "NEXT"
    RETURN_HOME = "RETURN_HOME"
    DOCK = "DOCK"
    DONE = "DONE"


@dataclass
class Config:
    nav_attempts: int = 2
    perception_attempts: int = 2
    battery_abort_soc: float = 0.25          # A: leaves margin for the return leg (~1-2 % SoC per mission leg here)
    inspection_timeout_s: float = 120.0      # sim seconds for ALIGN..LOG of one point


@dataclass
class Point:
    point_id: str
    asset_id: str
    x: float
    y: float
    yaw: float
    pan: float
    tilt: float


@dataclass
class PointResult:
    point_id: str
    asset_id: str
    status: str = "pending"
    nav_attempts: int = 0
    perception_attempts: int = 0
    record: dict = None
    faults: list = field(default_factory=list)
    t_start: float = None
    t_end: float = None


def valid_record(rec):
    """A perception record is usable if it has a result with a known grade and ratios in [0, 1]."""
    try:
        r = rec["result"]
        return (r["severity_grade"] in GRADES and 0.0 <= r["corroded_area_ratio"] <= 1.0
                and 0.0 <= r["confidence"] <= 1.0)
    except (KeyError, TypeError):
        return False


class Mission:
    def __init__(self, points, io, cfg=None):
        self.points, self.io, self.cfg = list(points), io, cfg or Config()
        self.state = State.IDLE
        self.events = []
        self.results = [PointResult(p.point_id, p.asset_id) for p in self.points]
        self.abort_reason = None

    def _to(self, state, point=None, **detail):
        self.state = state
        ev = {"t": round(self.io.now(), 2), "state": state.value, "point": point, **detail}
        self.events.append(ev)
        self.io.log(ev)

    def _battery_low(self):
        soc = self.io.battery_soc()
        return soc is not None and soc < self.cfg.battery_abort_soc, soc

    def _inspect_point(self, p, res):
        t0 = self.io.now()
        for attempt in range(1, self.cfg.perception_attempts + 1):
            res.perception_attempts = attempt
            left = self.cfg.inspection_timeout_s - (self.io.now() - t0)
            if left <= 0:
                res.status = "inspection_timeout"
                return
            self._to(State.ALIGN, p.point_id, attempt=attempt, pan=p.pan, tilt=p.tilt)
            if not self.io.aim(p.pan, p.tilt):
                res.faults.append(f"aim failed (attempt {attempt})")
                continue
            self._to(State.SCAN, p.point_id, attempt=attempt)
            left = self.cfg.inspection_timeout_s - (self.io.now() - t0)
            ok, rec, msg = self.io.inspect(p.point_id, p.asset_id, max(left, 0.0))
            if self.io.now() - t0 > self.cfg.inspection_timeout_s:
                res.status = "inspection_timeout"
                res.faults.append(f"inspection exceeded {self.cfg.inspection_timeout_s} s ({msg})")
                return
            self._to(State.ANALYSE, p.point_id, attempt=attempt, ok=bool(ok))
            if ok and valid_record(rec):
                res.record = rec
                res.status = "inspected"
                self._to(State.LOG, p.point_id, grade=rec["result"]["severity_grade"],
                         corroded_area_ratio=rec["result"]["corroded_area_ratio"])
                return
            res.faults.append(f"perception failed (attempt {attempt}): {msg}")
        res.status = "perception_failed"

    def run(self):
        self._to(State.IDLE, detail="mission start", points=[p.point_id for p in self.points])
        for i, (p, res) in enumerate(zip(self.points, self.results)):
            low, soc = self._battery_low()
            if low:
                self.abort_reason = f"low battery (SoC {soc:.3f} < {self.cfg.battery_abort_soc})"
                for r in self.results[i:]:
                    r.status = "skipped_low_battery"
                self._to(State.RETURN_HOME, None, reason=self.abort_reason)
                break
            res.t_start = self.io.now()
            for attempt in range(1, self.cfg.nav_attempts + 1):
                res.nav_attempts = attempt
                self._to(State.NAVIGATE, p.point_id, attempt=attempt)
                if self.io.navigate(p):
                    break
                res.faults.append(f"navigation failed (attempt {attempt})")
            else:
                res.status = "inaccessible"
                res.t_end = self.io.now()
                self._to(State.NEXT, p.point_id, outcome=res.status)
                continue
            self._inspect_point(p, res)
            res.t_end = self.io.now()
            self._to(State.NEXT, p.point_id, outcome=res.status)
        if self.state != State.RETURN_HOME:
            self._to(State.RETURN_HOME, None)
        home_ok = False
        for attempt in range(1, self.cfg.nav_attempts + 1):
            if self.io.go_home():
                home_ok = True
                break
        dock = None
        if home_ok:
            self._to(State.DOCK, None)
            dock = self.io.dock()
        self._to(State.DONE, None, home_reached=home_ok, docked=bool(dock and dock.get("ok")))
        return self.report(home_ok, dock)

    def report(self, home_ok, dock):
        counts = {}
        for r in self.results:
            counts[r.status] = counts.get(r.status, 0) + 1
        return {"config": asdict(self.cfg), "points": [asdict(r) for r in self.results], "status_counts": counts,
                "aborted": self.abort_reason, "home_reached": home_ok, "dock": dock, "events": self.events}
