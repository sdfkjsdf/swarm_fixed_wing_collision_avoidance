"""Prepare seeded, position-only Gazebo Classic formation cases (no ROS required)."""

import argparse
import json
import math
import random
from itertools import combinations
from pathlib import Path

import yaml


CONFIG = Path(__file__).resolve().parents[1] / "config"
# Match the extent, centre and spawn height of the reference pentagon.
CENTER = (300.0, 300.0)  # Gazebo east, north [m]
RADIUS = 250.0
HEIGHT = 0.83
MIN_DISTANCE = 10.0  # initial centre-to-centre distance, not an AD test
PROTOCOL = "standard_vtol_random_xy_v1"


SWEEP = "parallel_sweep"
EAST_SWEEP = "eastbound_sweep"
# East/north launch positions digitized from the mission diagram (metres, aircraft 0–4).
DIAGRAM_START = ((-160., -752.), (-125., -360.), (230., 0.), (-240., 340.), (115., 820.))
COURSE = math.radians(35.)
GAP = (310., 365.)
INBOUND = "three_lap_inbound"
OUTWARD = "diverging_departure"
OUTWARD_RANGE = (140., 315.)
INBOUND_RANGE = (6800., 7800.)


def protocol_metadata(pattern="disk"):
    if pattern == EAST_SWEEP:
        return dict(protocol="eastbound_sweep_v1", diagram_east_north_m=[list(p) for p in DIAGRAM_START],
                    diagram_to_gazebo_m=[CENTER[0]-DIAGRAM_START[0][0], CENTER[1]-DIAGRAM_START[0][1]],
                    spawn_z_m=HEIGHT, course_rad=math.pi/2)
    if pattern == SWEEP:
        return dict(protocol="parallel_sweep_v1", leader_east_north_m=list(CENTER),
                    adjacent_east_gap_m=list(GAP), spawn_z_m=HEIGHT,
                    min_distance_m=300., course_rad=COURSE)
    if pattern == OUTWARD:
        return dict(protocol="diverging_departure_v1", centre_east_north_m=list(CENTER),
                    spawn_range_m=list(OUTWARD_RANGE), spawn_z_m=HEIGHT,
                    min_distance_exclusive_m=MIN_DISTANCE)
    if pattern == INBOUND:
        return dict(protocol="three_lap_inbound_v1", centre_east_north_m=list(CENTER),
                    leader_radius_m=RADIUS, follower_range_m=list(INBOUND_RANGE),
                    spawn_z_m=HEIGHT, min_distance_exclusive_m=MIN_DISTANCE)
    return dict(protocol=PROTOCOL, centre_east_north_m=list(CENTER), radius_m=RADIUS,
                spawn_z_m=HEIGHT, min_distance_exclusive_m=MIN_DISTANCE)


def disk_point(rng):
    # Uniform over the disk on a 1 mm grid. Test the actual rounded spawn positions.
    radius_mm = int(RADIUS * 1000)
    while True:
        x, y = (rng.randint(-radius_mm, radius_mm) for _ in range(2))
        if x*x + y*y <= radius_mm**2:
            return [CENTER[0] + x / 1000, CENTER[1] + y / 1000]


def min_distance(points):
    mm = [(round(x*1000), round(y*1000)) for x, y in points]
    nearest_squared = min((ax-bx)**2 + (ay-by)**2
                          for (ax, ay), (bx, by) in combinations(mm, 2))
    return math.sqrt(nearest_squared) / 1000


def make_case(seed, case_id):
    rng = random.Random(seed)
    attempts = 0
    while True:
        attempts += 1
        points = [[round(v, 3) for v in disk_point(rng)] for _ in range(5)]
        d = min_distance(points)
        if d > MIN_DISTANCE:
            return dict(case_id=case_id, seed=seed, draws=attempts,
                        east_north_m=points, spawn_min_distance_m=round(d, 6))


def inbound_case(seed, case_id):
    rng = random.Random(seed)
    leader = disk_point(rng)
    points = [[round(v, 3) for v in leader]]
    courses = [rng.uniform(-math.pi, math.pi)]
    rotation = rng.uniform(-math.pi, math.pi)
    quadrants = rng.sample(range(4), 4)
    for quadrant in quadrants:
        bearing = rotation + quadrant * math.pi / 2 + rng.uniform(-math.pi / 6, math.pi / 6)
        distance = rng.uniform(*INBOUND_RANGE)
        east = round(CENTER[0] + distance * math.sin(bearing), 3)
        north = round(CENTER[1] + distance * math.cos(bearing), 3)
        points.append([east, north])
        courses.append(math.atan2(CENTER[0] - east, CENTER[1] - north))
    return dict(
        case_id=case_id,
        seed=seed,
        east_north_m=points,
        courses_rad=courses,
        spawn_min_distance_m=round(min_distance(points), 6),
    )


def outward_case(seed, case_id):
    rng = random.Random(seed)
    sectors = rng.sample(range(5), 5)
    rotation = rng.uniform(-math.pi, math.pi)
    points, courses = [], []
    for sector in sectors:
        bearing = rotation + (sector + rng.uniform(-.29, .29)) * 2 * math.pi / 5
        radius = rng.uniform(*OUTWARD_RANGE)
        east = round(CENTER[0] + radius * math.sin(bearing), 3)
        north = round(CENTER[1] + radius * math.cos(bearing), 3)
        points.append([east, north])
        courses.append(math.atan2(east - CENTER[0], north - CENTER[1]))
    return dict(case_id=case_id, seed=seed, east_north_m=points, courses_rad=courses,
                spawn_min_distance_m=round(min_distance(points), 6))


def sweep_case(seed, case_id):
    rng = random.Random(seed)
    # Right edge leader, ordered outer-to-inner offsets matching the final V.
    east, north = CENTER
    points = [list(CENTER)] + [None]*4
    for aircraft in (2, 1, 3, 4):
        east -= rng.uniform(*GAP)
        points[aircraft] = [round(east, 3), round(north+rng.uniform(-25., 25.), 3)]
    return dict(case_id=case_id, seed=seed, east_north_m=points, courses_rad=[COURSE]*5,
                spawn_min_distance_m=round(min_distance(points), 6))


def make_plan(first_seed, count, pattern="disk"):
    if count < 1:
        raise ValueError("count must be positive")
    draw = {"disk": make_case, INBOUND: inbound_case, OUTWARD: outward_case, SWEEP: sweep_case,
            EAST_SWEEP: east_sweep_case}[pattern]
    return {**protocol_metadata(pattern), "cases": [draw(first_seed+i, i+1) for i in range(count)]}


def save_json(path, obj):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(obj, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def east_sweep_case(seed, case_id):
    # Keep the leader at the sweep controller's map anchor. This is a translation only.
    dx, dy = protocol_metadata(EAST_SWEEP)["diagram_to_gazebo_m"]
    points = [[east+dx, north+dy] for east, north in DIAGRAM_START]
    return dict(case_id=case_id, seed=seed, east_north_m=points, courses_rad=[math.pi/2]*5,
                spawn_min_distance_m=round(min_distance(points), 6))


def prepare(plan, case_id, output, pattern="disk"):
    """Use a frozen draw, not a fresh RNG draw, for both coordinate consumers."""
    metadata = {k: v for k, v in plan.items() if k != "cases"}
    if metadata != protocol_metadata(pattern) or not 1 <= case_id <= len(plan["cases"]):
        raise ValueError("unsupported plan or case ID")
    case = plan["cases"][case_id - 1]
    points = case["east_north_m"]
    if (case["case_id"] != case_id or len(points) != 5
            or any(len(p) != 2 or not all(math.isfinite(v) and round(v, 3) == v for v in p)
                   for p in points)
            or min_distance(points) <= MIN_DISTANCE
            or round(min_distance(points), 6) != case["spawn_min_distance_m"]):
        raise ValueError("invalid initial positions or separation")
    radii = [math.dist(p,CENTER) for p in points]
    if pattern == EAST_SWEEP:
        if case != east_sweep_case(case["seed"], case_id):
            raise ValueError("invalid eastbound sweep layout or headings")
    elif pattern == SWEEP:
        if min_distance(points) < 300. or case != sweep_case(case["seed"], case_id):
            raise ValueError("invalid parallel sweep layout or headings")
    elif pattern == INBOUND:
        courses = case.get("courses_rad", [])
        if (radii[0] > RADIUS or any(not INBOUND_RANGE[0]-.001 <= r <= INBOUND_RANGE[1]+.001 for r in radii[1:])
                or len(courses)!=5 or not all(math.isfinite(c) and abs(c)<=math.pi for c in courses)):
            raise ValueError("invalid inbound cruise layout or course")
    elif pattern == OUTWARD:
        courses = case.get("courses_rad", [])
        expected = [math.atan2(e-CENTER[0], n-CENTER[1]) for e,n in points]
        if (any(not OUTWARD_RANGE[0]-.001 <= r <= OUTWARD_RANGE[1]+.001 for r in radii)
                or courses != expected):
            raise ValueError("invalid outward departure positions or headings")
    elif any(r>RADIUS for r in radii):
        raise ValueError("invalid disk layout")
    spawn = {"total_agent_num": 5, "spawn_positions": {
        f"px4_{i}": dict(x=float(x), y=float(y), z=HEIGHT) for i, (x, y) in enumerate(points)}}
    coord = yaml.safe_load((CONFIG / "coordinate_point_convergence.yaml").read_text())
    ros = coord["coordinate_transformer_node"]["ros__parameters"]
    if pattern in (OUTWARD, SWEEP, EAST_SWEEP):
        # Gazebo uses counterclockwise yaw from east. PX4 courses run clockwise from north.
        for i, course in enumerate(case["courses_rad"]):
            spawn["spawn_positions"][f"px4_{i}"]["yaw"] = round(math.pi/2 - course, 7)
    if pattern in (INBOUND, OUTWARD, SWEEP, EAST_SWEEP):
        ros["transform_mode"] = "px4_map_reference"
    for axis in "xyz":
        ros["spawn_offset_"+axis] = [p[axis] for p in spawn["spawn_positions"].values()]
    output.mkdir(parents=True, exist_ok=False)
    for name, data in [("spawn.yaml", spawn), ("coordinate.yaml", coord)]:
        with (output / name).open("x") as stream:
            # Existing launcher reads a single inline mapping/list per vehicle/axis.
            yaml.safe_dump(data, stream, sort_keys=False, default_flow_style=None, width=160)
    save_json(output / "case.json", {**metadata, **case})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest="action", required=True)
    create = subs.add_parser("plan", help="freeze the draws without starting any simulator")
    create.add_argument("--seed", type=int, required=True, help="seed of case 1")
    create.add_argument("--count", type=int, default=30)
    create.add_argument("--output", type=Path, required=True)
    use = subs.add_parser("prepare", help="write matched launch files for one frozen case")
    use.add_argument("--plan", type=Path, required=True)
    use.add_argument("--case", type=int, required=True)
    use.add_argument("--output", type=Path, required=True)
    for cmd in (create,use):
        cmd.add_argument("--pattern",choices=("disk",INBOUND,OUTWARD,SWEEP,EAST_SWEEP),default="disk")
    args = parser.parse_args()
    try:
        if args.action == "plan":
            plan = make_plan(args.seed, args.count, args.pattern)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            save_json(args.output, plan)
            print(f"Saved {args.count} initial layouts to {args.output}")
        else:
            prepare(json.loads(args.plan.read_text()), args.case, args.output, args.pattern)
            print(f"Prepared random formation case {args.case}: {args.output}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f"layout: {exc}\n")


if __name__ == "__main__":
    main()
