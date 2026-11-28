"""BCD-RAP: coverage sweeping with reactive local obstacle avoidance.

This is a dependency-free reference implementation of the final pseudocode.
It models a horizontal sweep over static/dynamic circular obstacles. Replace
``SimulatedVehicle``, ``ObstacleMap``, ``CommsLink``, and ``MIMORadar`` with
flight-controller, RTAB-SLAM, ground-station, and radar adapters in production.
Confirmed detections are published in ``controller.triage_records`` with a
3-D location, UTC timestamp, map-region reference, risk flags, and score.

Run this file directly to execute a small demonstration.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from math import ceil, cos, dist, hypot, inf, sin
from time import sleep, time
from typing import Callable, Deque, Iterable, Optional

Point = tuple[float, float]


@dataclass(frozen=True)
class Obstacle:
    center: Point
    radius: float


@dataclass
class Sensor:
    """A sensor's usable range, threshold, and confirmation delay."""
    name: str
    range_m: float
    threshold: float
    confirmation_s: float
    read: Callable[[Point], float] = lambda _position: 0.0
    target_range: Callable[[Point], Optional[float]] = lambda _position: None
    healthy: Callable[[], bool] = lambda: True


@dataclass
class MIMORadar:
    """Adapter for Doppler-based structural-motion checks."""
    motion_at: Callable[[Point], bool] = lambda _position: False
    healthy: Callable[[], bool] = lambda: True


class CommsLink:
    """Replace these fields/methods with the ground-station transport."""
    def __init__(self) -> None:
        self.last_heartbeat = time()
        self.override_requested = False
        self.resume_autonomous_requested = False
        self.sent_records: list[dict] = []

    def send(self, record: dict) -> bool:
        self.sent_records.append(record)
        return True


@dataclass
class Waypoint:
    point: Point
    status: str = "pending"  # pending | credited


@dataclass
class CoverageRecord:
    total: int
    visited: int = 0
    standoff: int = 0
    credited: int = 0

    @property
    def percentage(self) -> float:
        # Standoff waypoints were not reached and must not count as covered.
        # Count only directly visited or opportunistically credited waypoints.
        covered = max(0, self.visited + self.credited)
        return min(100.0, 100.0 * covered / self.total) if self.total else 100.0


@dataclass
class FlightConfig:
    sensor_spacing: float
    safety_radius: float
    max_attempts: int = 8
    standoff_distance: float = 0.75
    persistence_limit: int = 3
    return_reserve: float = 4.0
    energy_margin: float = 1.0
    energy_per_metre: float = 1.0
    energy_per_hover_second: float = 0.02
    execution_step: float = 0.2
    planner_resolution: float = 0.25
    expected_max_depth_m: float = 10.0
    max_structural_flags: int = 5
    map_export_radius_m: float = 1.0
    comms_short_timeout_s: float = 3.0
    comms_long_timeout_s: float = 10.0
    comms_lost_abort_s: float = 30.0
    sweep_altitude_m: float = 2.0
    takeoff_settle_s: float = 0.5
    monitor_interval_s: float = 0.1
    manual_poll_interval_s: float = 0.2
    surface_change_threshold_m: float = 0.10
    min_point_density: float = 0.60
    slope_threshold_deg: float = 60.0
    deformation_threshold_m: float = 0.10


class ObstacleMap:
    """Local map.  Subclass or update ``obstacles`` in ``update`` for SLAM."""
    def __init__(self, obstacles: Iterable[Obstacle] = ()) -> None:
        self.obstacles = list(obstacles)

    def update(self, _position: Point) -> "ObstacleMap":
        return self

    def location_safe(self, point: Point, clearance: float) -> bool:
        return all(dist(point, obstacle.center) > obstacle.radius + clearance for obstacle in self.obstacles)

    def path_clear(self, start: Point, end: Point, clearance: float) -> bool:
        return all(_point_segment_distance(obstacle.center, start, end) > obstacle.radius + clearance
                    for obstacle in self.obstacles)

    # RTAB-SLAM adapter hooks. The defaults are deliberately safe for the demo.
    def vertical_path_clear(self, _altitude_m: float, _clearance: float) -> bool: return True
    def point_density(self, _point: Point) -> float: return 1.0
    def max_slope_deg(self, _point: Point) -> float: return 0.0
    def has_overhang(self, _point: Point) -> bool: return False
    def displacement_since_snapshot(self, _point: Point) -> Optional[float]: return None
    def boundary_change_since_snapshot(self, _point: Point) -> Optional[float]: return None
    def store_snapshot(self, _point: Point) -> None: pass
    def export_region(self, point: Point, radius_m: float) -> dict:
        return {"map_id": "simulated_map", "center_3d_m": _point3(point), "radius_m": radius_m}


class SimulatedVehicle:
    """Minimal vehicle adapter; move methods spend energy and update position."""
    def __init__(self, position: Point = (0.0, 0.0), battery: float = 500.0) -> None:
        self.position, self.battery, self.airborne, self.altitude_m = position, battery, False, 0.0

    def move_to(self, point: Point, energy_per_metre: float) -> None:
        self.battery -= dist(self.position, point) * energy_per_metre
        self.position = point

    def hover(self, seconds: float, energy_per_second: float) -> None:
        self.battery -= seconds * energy_per_second

    def land(self) -> None:
        self.airborne, self.altitude_m = False, 0.0

    def ascend_to(self, altitude_m: float) -> None:
        self.airborne, self.altitude_m = True, altitude_m

    def stable_hover(self) -> bool: return self.airborne


class BCDRAP:
    def __init__(self, vehicle: SimulatedVehicle, local_map: ObstacleMap,
                 sensors: Iterable[Sensor], config: FlightConfig,
                 origin: Point = (0.0, 0.0), comms: Optional[CommsLink] = None,
                 mimo_radar: Optional[MIMORadar] = None) -> None:
        self.vehicle, self.map, self.sensors = vehicle, local_map, list(sensors)
        self.config, self.origin = config, origin
        self.log: list[dict] = []
        self.unreached: list[dict] = []
        self.coverage_map: list[dict] = []
        self.triage_records: list[dict] = []
        self.comms, self.mimo_radar = comms or CommsLink(), mimo_radar or MIMORadar()
        self.mission_mode, self.comms_state, self.comms_lost_since = "AUTONOMOUS", "CONNECTED", None
        self._cached_records: list[dict] = []
        self._detection_number = 0
        self._returning = False

    # ---- Stage A ---------------------------------------------------------
    def plan(self, boundary: list[Point]) -> list[list[Waypoint]]:
        """Create an axis-aligned boustrophedon sweep for a simple polygon.

        A conventional BCD needs a polygon-geometry package and explicit
        critical-point decomposition.  This raster sweep is the single-cell
        BCD case from the pseudocode and clips every row to the boundary.
        """
        if len(boundary) < 3:
            raise ValueError("boundary requires at least three points")
        ys = [p[1] for p in boundary]
        y, row, path = min(ys) + self.config.sensor_spacing / 2, 0, []
        while y <= max(ys) + 1e-9:
            intervals = _horizontal_intervals(boundary, y)
            points: list[Point] = []
            for left, right in intervals:
                x = left + self.config.sensor_spacing / 2
                while x <= right + 1e-9:
                    points.append((x, y)); x += self.config.sensor_spacing
            path.extend(points if row % 2 == 0 else list(reversed(points)))
            row += 1; y += self.config.sensor_spacing
        return [[Waypoint(point) for point in path]]

    # ---- Shared movement, pseudocode lines 9--60 -----------------------
    def travel_to(self, target: Point, queue: Optional[Deque[Waypoint]],
                  record: Optional[CoverageRecord]) -> str:
        attempts = consecutive_blocked = 0
        while True:
            if self.comms.override_requested:
                self.enter_manual_mode()
                continue
            self.handle_comms_status()
            position = self.vehicle.position
            self.map = self.map.update(position)
            if not self._returning and self._battery_insufficient(position):
                self.execute_return_to_base()
                return "battery_abort"
            if self.map.path_clear(position, target, self.config.safety_radius):
                if self.monitored_execute([position, target], queue, record) == "completed":
                    self.sensor_fusion_check(target, {"attempts": attempts, "consecutive_blocked": consecutive_blocked})
                    return "reached"
                continue
            local_goal = self.nearest_clear_point_towards(target)
            path = self.a_star(position, local_goal)
            if path and self.monitored_execute(path, queue, record) == "completed":
                consecutive_blocked = 0
                if self.map.location_safe(target, self.config.safety_radius):
                    self.sensor_fusion_check(
                        target,
                        {"attempts": attempts, "consecutive_blocked": consecutive_blocked},
                    )
                    return "reached"
                self._log("standoff_scan", target=target, gap=dist(self.vehicle.position, target))
                if record:
                    record.standoff += 1
                return "standoff"

            attempts += 1
            consecutive_blocked += 1
            position = self.vehicle.position
            if (consecutive_blocked >= self.config.persistence_limit or attempts >= self.config.max_attempts
                    or dist(position, target) <= self.config.standoff_distance):
                self._log("standoff_scan", target=target, gap=dist(position, target))
                if record: record.standoff += 1
                return "standoff"

    def monitored_execute(self, path: list[Point], queue: Optional[Deque[Waypoint]],
                          record: Optional[CoverageRecord]) -> str:
        for start, end in zip(path, path[1:]):
            length = dist(start, end)
            for step in range(1, max(1, ceil(length / self.config.execution_step)) + 1):
                point = _lerp(start, end, min(1.0, step * self.config.execution_step / length) if length else 1.0)
                self.vehicle.move_to(point, self.config.energy_per_metre)
                self.map = self.map.update(point)
                if self.comms.override_requested:
                    self.enter_manual_mode()
                    return "interrupted"
                self.handle_comms_status()
                if queue:
                    for waypoint in queue:
                        if waypoint.status == "pending" and dist(point, waypoint.point) <= self.config.sensor_spacing:
                            waypoint.status = "credited"
                            if record: record.credited += 1
                if not self.map.path_clear(point, end, self.config.safety_radius):
                    return "interrupted"
        return "completed"

    def nearest_clear_point_towards(self, target: Point) -> Point:
        # Prefer the real target so A* can route *around* a blocking object.
        # If the target itself is unsafe, find a safe standoff point nearest it.
        if self.map.location_safe(target, self.config.safety_radius):
            return target
        for radius in (self.config.planner_resolution * n for n in range(1, 81)):
            for angle_index in range(16):
                angle = angle_index * 2 * 3.141592653589793 / 16
                candidate = (target[0] + radius * cos(angle), target[1] + radius * sin(angle))
                if self.map.location_safe(candidate, self.config.safety_radius):
                    return candidate
        return self.vehicle.position

    def a_star(self, start: Point, goal: Point) -> list[Point]:
        """Grid A* local detour. Returns an empty path if no local route exists."""
        r = self.config.planner_resolution
        to_grid = lambda p: (round(p[0] / r), round(p[1] / r))
        to_point = lambda p: (p[0] * r, p[1] * r)
        source, destination = to_grid(start), to_grid(goal)
        frontier: list[tuple[float, tuple[int, int]]] = [(0.0, source)]
        cost, parent = {source: 0.0}, {}
        while frontier:
            frontier.sort(reverse=True); _, node = frontier.pop()
            if node == destination:
                route = [node]
                while node in parent: node = parent[node]; route.append(node)
                return [start] + [to_point(p) for p in reversed(route[1:-1])] + [goal]
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = (node[0] + dx, node[1] + dy); point = to_point(nxt)
                if (not self.map.location_safe(point, self.config.safety_radius) or not self.map.path_clear(to_point(node), point, self.config.safety_radius)): continue
                candidate = cost[node] + hypot(dx, dy)
                if candidate < cost.get(nxt, inf):
                    cost[nxt], parent[nxt] = candidate, node
                    frontier.append((candidate + hypot(destination[0]-nxt[0], destination[1]-nxt[1]), nxt))
        return []

    # ---- Sensing / return ------------------------------------------------
    def sensor_fusion_check(self, position: Point, approach: Optional[dict] = None) -> None:
        surface_distance = min((dist(position, o.center) - o.radius for o in self.map.obstacles), default=inf)
        active = [s for s in self.sensors if surface_distance <= s.range_m]
        readings = {s.name: s.read(position) for s in active}
        triggered = [s for s in active if readings[s.name] >= s.threshold]
        if triggered: self.hover_and_confirm(position, active, triggered, approach)
        else: self._log("scanned", confidence=_fuse(readings.values()), sensors=[s.name for s in active])

    def hover_and_confirm(self, position: Point, active: list[Sensor], triggered: list[Sensor], approach: Optional[dict] = None) -> None:
        wait = max((s.confirmation_s for s in active), default=0.0)
        if self._battery_insufficient(position, hover_seconds=wait): self.execute_return_to_base(); return
        elapsed = 0.0
        while elapsed < wait:
            if self.comms.override_requested:
                self.enter_manual_mode()
                return
            self.handle_comms_status()
            dt = min(0.1, wait - elapsed); self.vehicle.hover(dt, self.config.energy_per_hover_second); elapsed += dt
            self.map = self.map.update(position)
            if not self.map.location_safe(position, self.config.safety_radius):
                safe = self.nearest_clear_point_towards(position); self.vehicle.move_to(safe, self.config.energy_per_metre)
                self._log("hover_aborted_unsafe", sensors=[s.name for s in active]); return
        readings = [s.read(position) for s in active]
        flags = self.structural_risk_check(position)
        score, depth_m, obstruction = self.compute_accessibility_score(position, active, approach, flags)
        self._detection_number += 1
        triage = {"detection_id": f"det-{self._detection_number:05d}", "timestamp_utc": _timestamp(),
                  "map_frame": "rtabmap_world", "position_3d_m": _point3(position, self.vehicle.altitude_m),
                  "confidence": _fuse(readings), "depth_m": depth_m,
                  "depth_data": self.map.export_region(position, self.config.map_export_radius_m),
                  "path_obstruction_ratio": obstruction, "structural_risk_flags": sorted(flags),
                  "accessibility_score": score, "delivery_status": "pending"}
        triage["delivery_status"] = "sent" if self.comms_state == "CONNECTED" and self.comms.send(triage) else "cached"
        if triage["delivery_status"] == "cached": self._cached_records.append(triage)
        self.triage_records.append(triage)
        self._log("hover_confirmed", confidence=triage["confidence"], sensors=[s.name for s in active], triggered_by=[s.name for s in triggered], structural_risk=sorted(flags), accessibility_score=score, detection_id=triage["detection_id"], delivery=triage["delivery_status"])

    # ---- Preflight, comms, manual control, and triage (final revision) ---
    def execute_takeoff(self, boundary: list[Point]) -> str:
        estimate = self.full_mission_estimate(boundary)
        if self.vehicle.battery < estimate + self.config.return_reserve + self.config.energy_margin:
            return "aborted_insufficient_battery"
        if not self.mimo_radar.healthy() or not all(sensor.healthy() for sensor in self.sensors):
            return "aborted_sensor_fault"
        if self.check_comms_status() != "CONNECTED": return "aborted_no_comms"
        self.map = self.map.update(self.vehicle.position)
        if not self.map.vertical_path_clear(self.config.sweep_altitude_m, self.config.safety_radius):
            return "aborted_overhead_obstruction"
        self.vehicle.ascend_to(self.config.sweep_altitude_m)
        self.vehicle.hover(self.config.takeoff_settle_s, self.config.energy_per_hover_second)
        if not self.vehicle.stable_hover(): return "aborted_unstable_hover"
        self._log("takeoff_complete")
        return "success"

    def full_mission_estimate(self, boundary: list[Point]) -> float:
        points = [waypoint.point for cell in self.plan(boundary) for waypoint in cell]
        return (sum(dist(a, b) for a, b in zip(points, points[1:])) + self.config.sweep_altitude_m) * self.config.energy_per_metre

    def check_comms_status(self) -> str:
        elapsed = time() - self.comms.last_heartbeat
        if elapsed < self.config.comms_short_timeout_s: return "CONNECTED"
        if elapsed < self.config.comms_long_timeout_s: return "DEGRADED"
        return "LOST"

    def handle_comms_status(self) -> None:
        status = self.check_comms_status()
        if status == "CONNECTED" and self.comms_state in {"DEGRADED", "LOST"}:
            for record in self._cached_records[:]:
                if self.comms.send(record): self._cached_records.remove(record); record["delivery_status"] = "sent"
            self.comms_state, self.comms_lost_since = "CONNECTED", None
        elif status == "DEGRADED": self.comms_state = "DEGRADED"
        else:
            if self.comms_state != "LOST": self.comms_lost_since = time()
            self.comms_state = "LOST"
            if self.comms_lost_since and time() - self.comms_lost_since > self.config.comms_lost_abort_s:
                self._log("comms_lost_auto_return", delivery="cached")
                self.execute_return_to_base()

    def enter_manual_mode(self) -> None:
        self.mission_mode = "MANUAL"; self._log("manual_override_engaged")
        while self.mission_mode == "MANUAL":
            position = self.vehicle.position; self.map = self.map.update(position)
            self.sensor_fusion_check(position); self.structural_risk_check(position)
            if self._battery_insufficient(position): self._log("battery_critical_manual_return_recommended")
            if self.comms.resume_autonomous_requested:
                self.mission_mode = "AUTONOMOUS"; self._log("manual_override_released"); return
            sleep(self.config.manual_poll_interval_s)

    def structural_risk_check(self, position: Point) -> set[str]:
        flags: set[str] = set()
        displacement = self.map.displacement_since_snapshot(position)
        if displacement is not None and displacement > self.config.surface_change_threshold_m: flags.add("surface_change")
        if self.map.point_density(position) < self.config.min_point_density: flags.add("low_confidence_geometry")
        if self.map.max_slope_deg(position) > self.config.slope_threshold_deg or self.map.has_overhang(position): flags.add("slope_or_overhang")
        deformation = self.map.boundary_change_since_snapshot(position)
        if deformation is not None and deformation > self.config.deformation_threshold_m: flags.add("clearance_deformation")
        if self.mimo_radar.motion_at(position): flags.add("unexpected_structural_motion")
        self.map.store_snapshot(position)
        return flags

    def compute_accessibility_score(self, position: Point, active: list[Sensor], approach: Optional[dict], flags: set[str]) -> tuple[float, float, float]:
        uwb = next((sensor for sensor in active if sensor.name.lower() in {"uwbradar", "uwb_radar"}), None)
        depth_m = uwb.target_range(position) if uwb else None
        depth_m = self.config.expected_max_depth_m if depth_m is None else depth_m
        normalized_depth = max(0.0, min(1.0, depth_m / self.config.expected_max_depth_m))
        obstruction = max(0.0, min(1.0, (approach or {}).get("attempts", 0) / self.config.max_attempts))
        risk = min(1.0, len(flags) / self.config.max_structural_flags)
        return 0.4*(1-normalized_depth) + 0.4*(1-obstruction) + 0.2*(1-risk), depth_m, obstruction

    def run(self, boundary: list[Point]) -> tuple[list[dict], list[dict], list[CoverageRecord], list[dict]]:
        cells, takeoff = self.plan(boundary), self.execute_takeoff(boundary)
        if takeoff != "success":
            self._log(takeoff)
            return self.log, self.coverage_map, [], self.unreached
        return self.execute(cells)

    def execute_return_to_base(self) -> None:
        if self._returning: return
        self._returning = True
        result = self.travel_to(self.origin, None, None)
        self.vehicle.land()
        self._log("returned_to_base" if result == "reached" else "return_to_base_incomplete")

    # ---- Stage B ---------------------------------------------------------
    def execute(self, cells: list[list[Waypoint]]) -> tuple[list[dict], list[dict], list[CoverageRecord], list[dict]]:
        records: list[CoverageRecord] = []
        for index, cell in enumerate(cells):
            if not cell: continue
            queue, record = deque(cell), CoverageRecord(total=len(cell))
            records.append(record)
            transit = self.travel_to(queue[0].point, queue, record)
            if transit == "battery_abort": break
            while queue:
                waypoint = queue[0]
                if waypoint.status == "credited": queue.popleft(); continue
                result = self.travel_to(waypoint.point, queue, record)
                if result == "reached" and waypoint.status != "credited":
                    record.visited += 1
                elif result == "standoff":
                    if waypoint.status == "credited":
                        record.credited = max(0, record.credited - 1)
                        waypoint.status = "pending"
                    self.unreached.append({"cell": index, "target": waypoint.point})
                if result == "battery_abort": return self.log, self.coverage_map, records, self.unreached
                queue.popleft()
            self._log("cell_complete", cell=index, cell_status="FULL" if not record.standoff else "PARTIAL_STANDOFF", coverage_pct=record.percentage)
            self.coverage_map.append({"cell": index, "status": "FULL" if not record.standoff else "PARTIAL_STANDOFF", "coverage_pct": record.percentage})
        self.execute_return_to_base()
        return self.log, self.coverage_map, records, self.unreached

    def _battery_insufficient(self, position: Point, hover_seconds: float = 0.0) -> bool:
        need = dist(position, self.origin) * self.config.energy_per_metre + hover_seconds * self.config.energy_per_hover_second + self.config.return_reserve + self.config.energy_margin
        return self.vehicle.battery < need

    def _log(self, status: str, **details: object) -> None:
        self.log.append({"timestamp_utc": _timestamp(), "map_frame": "rtabmap_world", "position_3d_m": _point3(self.vehicle.position, self.vehicle.altitude_m), "status": status, **details})


def _point_segment_distance(point: Point, start: Point, end: Point) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx*dx + dy*dy
    t = 0.0 if not length_squared else max(0.0, min(1.0, ((point[0]-start[0])*dx + (point[1]-start[1])*dy) / length_squared))
    return dist(point, (start[0] + t*dx, start[1] + t*dy))


def _lerp(a: Point, b: Point, t: float) -> Point:
    return (a[0] + (b[0]-a[0])*t, a[1] + (b[1]-a[1])*t)


def _horizontal_intervals(polygon: list[Point], y: float) -> list[tuple[float, float]]:
    intersections = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if (a[1] <= y < b[1]) or (b[1] <= y < a[1]):
            intersections.append(a[0] + (y-a[1])*(b[0]-a[0])/(b[1]-a[1]))
    intersections.sort()
    return list(zip(intersections[::2], intersections[1::2]))


def _fuse(values: Iterable[float]) -> float:
    data = list(values)
    return sum(data) / len(data) if data else 0.0


def _point3(point: Point, z: float = 0.0) -> dict:
    return {"x": point[0], "y": point[1], "z": z}


def _timestamp() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


if __name__ == "__main__":
    boundary = [(1, 1), (8, 1), (8, 6), (1, 6)]
    controller = BCDRAP(SimulatedVehicle(), ObstacleMap([Obstacle((4, 3), .6)]), [], FlightConfig(sensor_spacing=1.0, safety_radius=.3))
    log, coverage_map, records, unreached = controller.run(boundary)
    print(f"coverage={records[0].percentage:.1f}%  events={len(log)}  unreached={len(unreached)}  detections={len(controller.triage_records)}")
