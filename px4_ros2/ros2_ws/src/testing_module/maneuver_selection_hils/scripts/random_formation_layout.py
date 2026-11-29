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


def protocol_metadata():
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


def make_plan(first_seed, count):
    if count < 1:
        raise ValueError("count must be positive")
    return {**protocol_metadata(), "cases": [make_case(first_seed+i, i+1) for i in range(count)]}


def save_json(path, obj):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(obj, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def prepare(plan, case_id, output):
    """Use a frozen draw, not a fresh RNG draw, for both coordinate consumers."""
    metadata = {k: v for k, v in plan.items() if k != "cases"}
    if metadata != protocol_metadata() or not 1 <= case_id <= len(plan["cases"]):
        raise ValueError("unsupported plan or case ID")
    case = plan["cases"][case_id - 1]
    points = case["east_north_m"]
    if (case["case_id"] != case_id or len(points) != 5
            or any(len(p) != 2 or not all(math.isfinite(v) and round(v, 3) == v for v in p)
                   or math.dist(p, CENTER) > RADIUS for p in points)
            or min_distance(points) <= MIN_DISTANCE
            or round(min_distance(points), 6) != case["spawn_min_distance_m"]):
        raise ValueError("invalid initial positions or separation")
    spawn = {"total_agent_num": 5, "spawn_positions": {
        f"px4_{i}": dict(x=float(x), y=float(y), z=HEIGHT) for i, (x, y) in enumerate(points)}}
    coord = yaml.safe_load((CONFIG / "coordinate_point_convergence.yaml").read_text())
    ros = coord["coordinate_transformer_node"]["ros__parameters"]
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
    args = parser.parse_args()
    try:
        if args.action == "plan":
            plan = make_plan(args.seed, args.count)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            save_json(args.output, plan)
            print(f"Saved {args.count} initial layouts to {args.output}")
        else:
            prepare(json.loads(args.plan.read_text()), args.case, args.output)
            print(f"Prepared random formation case {args.case}: {args.output}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f"layout: {exc}\n")


if __name__ == "__main__":
    main()
