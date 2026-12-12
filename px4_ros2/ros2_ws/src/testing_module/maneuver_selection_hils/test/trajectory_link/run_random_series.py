"""Run the frozen XY cases serially in the hybrid zero-injection control fixture."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from datetime import datetime, timezone
import yaml


HERE = Path(__file__).resolve().parent
HILS = HERE.parents[1]
ROOT = Path(os.environ.get("RESULT_ROOT", HILS / "result")).resolve()


def read(path):
    return json.loads(path.read_text())


def flight_result(score, case):
    if score["case"] != "control" or score["measurement_window_s"] != 200:
        raise ValueError("unexpected fixture or evaluation window")
    return dict(flight_status="scored", case_id=case["case_id"], seed=case["seed"], run=score["run"],
                spawn_min_m=case["spawn_min_distance_m"],
                formation_start_min_m=score["formation_start_minimum_separation_m"],
                min_m=score["minimum_separation_m"], closest_time_s=score["closest_time_s"],
                closest_pair=score["closest_pair"], under_10_s=score["under_10m_s"],
                safety_pass=score["minimum_separation_m"] >= 10,
                end_course_spread_deg=score["final_course_spread_deg"],
                end_velocity_sigma_mps=score["final_velocity_sigma_mps"],
                end_diameter_m=score["final_fleet_diameter_m"],
                last20s_max_velocity_sigma_mps=score["last20s_max_velocity_sigma_mps"])


def formation_failure(root, run, case):
    """A complete recorded attempt, not a substitute 200 s safety score."""
    bag = root / "rosbag" / run
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    paths = meta["relative_file_paths"]
    counts = {x["topic_metadata"]["name"]: x["message_count"] for x in meta["topics_with_message_count"]}
    if (not paths or not all((bag / p).is_file() for p in paths)
            or meta["duration"]["nanoseconds"] < 225_000_000_000
            or not all(counts.get(f"/common/px4_{v}/trans_vehicle_odometry", 0) for v in range(5))):
        raise ValueError("incomplete bag; preserve for review")
    entered = []
    for v in range(5):
        registered = active = False
        with (root / "log" / run / f"guidance_{v}.log").open("rb") as log:
            for line in log:
                registered |= b"doRegister() succeeded" in line or "doRegister() 성공".encode() in line
                active |= b"[Formation] activated" in line or "[Formation] 활성화".encode() in line
                if registered and active:
                    break
        if not registered:
            raise ValueError(f"guidance {v} did not register; preserve for review")
        if active:
            entered.append(v)
    if len(entered) == 5:
        raise ValueError("all entered Formation but score missing; preserve for review")
    return dict(flight_status="formation_not_reached", case_id=case["case_id"], seed=case["seed"],
                run=run, spawn_min_m=case["spawn_min_distance_m"], formation_entered_ids=entered,
                recorded_bag_s=meta["duration"]["nanoseconds"] / 1e9, safety_pass=None,
                min_m=None, under_10_s=None)


def main(plan_path, series):
    if not re.fullmatch(r"[a-zA-Z0-9_-]+", series):
        raise ValueError("invalid series ID")
    raw = plan_path.read_bytes()
    plan = json.loads(raw)
    plan_hash = hashlib.sha256(raw).hexdigest()
    cases = plan["cases"]
    if (plan["protocol"] != "standard_vtol_random_xy_v1" or not cases or
            [c["case_id"] for c in cases] != list(range(1, len(cases) + 1))):
        raise ValueError("invalid ordered case list")
    report = ROOT / "summary" / series
    report.mkdir(parents=True, exist_ok=True)
    state_file = report / "progress.json"
    if state_file.exists() and read(state_file)["plan_sha256"] != plan_hash:
        raise ValueError("existing series uses a different initial-condition plan")
    results = []

    def status(stage, case_id, detail=None):
        state = dict(series=series, updated_utc=datetime.now(timezone.utc).isoformat(),
                     stage=stage, current_case=case_id, planned=len(cases), completed=len(results),
                     scored=sum(x["flight_status"] == "scored" for x in results),
                     plan_sha256=plan_hash, requested_added_delay_ms=0,
                     note=detail, cases=results)
        tmp = state_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(state, indent=2, allow_nan=False) + "\n")
        tmp.replace(state_file)

    for case in cases:
        i = case["case_id"]
        run = f"{series}_case{i:02d}"
        flight_logs = ROOT / "log" / run
        metrics = ROOT / "summary" / run / "link_test" / "score.json"
        try:
            if plan_path.read_bytes() != raw:
                raise ValueError("frozen layout plan changed")
            if not any((ROOT / d / run).exists() for d in ("summary", "log", "rosbag")):
                status("flying", i)
                env = dict(os.environ, RESULT_ROOT=str(ROOT), FLOCKING_LAYOUT="random",
                           FORMATION_PLAN=str(plan_path), FORMATION_CASE_ID=str(i), RUN_ID=run)
                subprocess.run(["bash", str(HERE / "run_case.sh"), "control"],
                               env=env, cwd=HILS, check=False)
            snapshot = read(flight_logs / "initial_layout" / "case.json")
            if any(snapshot[k] != v for k, v in case.items()):
                raise ValueError("recorded layout differs from frozen case")
            if metrics.exists():
                score = read(metrics)
                if score["run"] != run:
                    raise ValueError("score belongs to another run")
                results.append(flight_result(score, case))
            else:
                results.append(formation_failure(ROOT, run, case))
            status(results[-1]["flight_status"], i)
        except Exception as exc:
            status("stopped_for_review", i, str(exc))
            raise
    status("complete", None)


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), sys.argv[2])
