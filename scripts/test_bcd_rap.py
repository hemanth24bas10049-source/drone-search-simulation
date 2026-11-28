from bcd_rap import (
    BCDRAP,
    CoverageRecord,
    FlightConfig,
    Obstacle,
    ObstacleMap,
    SimulatedVehicle,
)

def check(condition, description):
    if not condition:
        raise AssertionError(f"FAIL: {description}")
    print(f"PASS: {description}")

def main():
    config = FlightConfig(sensor_spacing=1.0, safety_radius=0.3)

    # Test 1: Planner produces a sweep within a rectangular boundary.
    boundary = [(1, 1), (8, 1), (8, 6), (1, 6)]
    planner = BCDRAP(
        SimulatedVehicle(),
        ObstacleMap(),
        [],
        config,
    )
    rows = planner.plan(boundary)
    points = [wp.point for row in rows for wp in row]

    check(bool(points), "planner generates waypoints")
    check(
        all(1 <= x <= 8 and 1 <= y <= 6 for x, y in points),
        "waypoints stay within rectangular boundary",
    )

    # Test 2: Obstacle clearance and path checking.
    obstacle_map = ObstacleMap([Obstacle((4, 3), 0.6)])
    check(
        not obstacle_map.location_safe((4, 3), 0.3),
        "obstacle centre is unsafe",
    )
    check(
        obstacle_map.location_safe((5, 3), 0.3),
        "point beyond required clearance is safe",
    )
    check(
        not obstacle_map.path_clear((2, 3), (6, 3), 0.3),
        "path crossing obstacle is blocked",
    )
    check(
        obstacle_map.path_clear((2, 1), (6, 1), 0.3),
        "path away from obstacle is clear",
    )

    # Test 2b: A* route must keep every segment outside obstacle clearance.
    detour = BCDRAP(SimulatedVehicle(position=(2, 3)), obstacle_map, [], config)
    route = detour.a_star((2, 3), (6, 3))
    check(bool(route), "A* finds a route around the obstacle")
    check(
        all(obstacle_map.path_clear(a, b, config.safety_radius) for a, b in zip(route, route[1:])),
        "A* route segments maintain obstacle clearance",
    )

    # Test 2c: Unsafe target results in safe standoff, not reached.
    standoff_controller = BCDRAP(
        SimulatedVehicle(position=(2, 3)), obstacle_map, [], config
    )
    standoff_record = CoverageRecord(total=1)
    result = standoff_controller.travel_to((4, 3), None, standoff_record)
    check(result == "standoff", "unsafe target returns standoff status")
    check(standoff_record.standoff == 1, "standoff is recorded")
    check(
        obstacle_map.location_safe(standoff_controller.vehicle.position, config.safety_radius),
        "vehicle ends at a safe standoff position",
    )

    # Test 3: Coverage excludes a standoff waypoint.
    coverage = CoverageRecord(total=10, visited=4, credited=4, standoff=1)
    check(
        abs(coverage.percentage - 80.0) < 1e-9,
        "coverage percentage excludes standoff",
    )
    check(
        CoverageRecord(total=0).percentage == 100.0,
        "empty coverage record returns 100 percent",
    )

    # Test 4: Simulated vehicle movement and energy.
    vehicle = SimulatedVehicle(position=(0, 0), battery=100)
    vehicle.move_to((3, 4), energy_per_metre=2)
    check(
        vehicle.position == (3, 4),
        "vehicle position updates after movement",
    )
    check(
        abs(vehicle.battery - 90.0) < 1e-9,
        "vehicle battery accounts for movement distance",
    )

    print("\\nAll standalone BCD-RAP tests passed.")

if __name__ == "__main__":
    main()
