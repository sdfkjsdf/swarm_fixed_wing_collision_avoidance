"""Preserve closed hybrid SILS files without subscribing to ROS or changing the runner."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import time

import yaml


def write_json(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + "\n")
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text())


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def retain(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    if not dst.exists():
        os.link(src, dst)  # No large copies or hashing while other aircraft are flying.
    elif not src.samefile(dst):
        raise ValueError(f"refusing to overwrite {dst}")


def retain_case(result, rootfs, archive, run, case):
    dest = archive / f"case_{case['case_id']:02d}"
    for kind in ("rosbag", "log", "summary"):
        source = result / kind / run
        for src in sorted(source.rglob("*")):
            if src.is_file():
                retain(src, dest / kind / src.relative_to(source))
    sim = dest / "log/simulation.log"
    reported = set(re.findall(
        r"Opened full log file:\s*\./(log/[0-9-]+/[0-9_]+\.ulg)\b", sim.read_text(errors="replace")))
    sources = {}
    for i in range(5):
        # The five PX4s share stdout. Use the actual file in each instance's rootfs,
        # not the order of potentially interleaved lines or "the latest log".
        matches = [rootfs / str(i) / p for p in reported if (rootfs / str(i) / p).is_file()]
        if len(matches) != 1:
            raise ValueError(f"{run} px4_{i}: {len(matches)} matching full ULogs")
        src, = matches
        with src.open("rb") as f:
            if f.read(7) != b"ULog\x01\x12\x35" or src.stat().st_size <= 16:
                raise ValueError(f"invalid ULog {src}")
        retain(src, dest / "px4" / f"px4_{i}.ulg")
        sources[f"px4_{i}"] = str(src)
    bag_meta = yaml.safe_load((dest / "rosbag/metadata.yaml").read_text())["rosbag2_bagfile_information"]
    dbs = bag_meta["relative_file_paths"]
    if not dbs or not all((dest / "rosbag" / p).is_file() for p in dbs):
        raise ValueError(f"{run}: missing SQLite file listed by rosbag")
    counts = {x["topic_metadata"]["name"]: x["message_count"] for x in bag_meta["topics_with_message_count"]}
    for i in range(5):
        if counts.get(f"/common/px4_{i}/trans_vehicle_odometry", 0) <= 0:
            raise ValueError(f"{run}: missing odometry for px4_{i}")
    snapshot = read(dest / "log/initial_layout/case.json")
    if not all(snapshot[k] == v for k, v in case.items()):
        raise ValueError(f"{run}: frozen layout mismatch")
    return dict(run=run, seed=case["seed"], folder=dest.name, ulogs=sources,
                rosbag_messages=bag_meta["message_count"], sqlite_files=dbs)


def main(args):
    result, archive, rootfs, series = args.result, args.archive, args.rootfs, args.series
    archive.mkdir(parents=True, exist_ok=True)
    plan_file = archive / "initial_conditions.json"
    if not plan_file.exists():
        shutil.copyfile(args.plan, plan_file)
    plan_hash = digest(plan_file)
    if plan_hash != digest(args.plan):
        raise ValueError("archived plan differs from the requested plan")
    cases = read(plan_file)["cases"]
    state_file = result / "summary" / series / "progress.json"
    index = archive / "index.json"
    entries = {}
    while True:
        state = read(state_file)
        if state["plan_sha256"] != plan_hash or state["planned"] != len(cases):
            raise ValueError("running campaign differs from archive")
        errors = {}
        done_ids = {c["case_id"] for c in state["cases"]}
        terminal = state["stage"] in ("complete", "stopped_for_review")
        for c in cases:
            i = c["case_id"]
            if i in entries or (i not in done_ids and not (terminal and state["current_case"] == i)):
                continue
            try:
                entries[i] = retain_case(result, rootfs, archive, f"{series}_case{i:02d}", c)
            except (KeyError, OSError, ValueError, yaml.YAMLError) as exc:
                errors[i] = str(exc)
        report = dict(series=series, planned=len(cases), archived=len(entries),
                      plan_sha256=plan_hash, flight_stage=state["stage"], flight_completed=state["completed"],
                      active_or_last_case=state["current_case"], archive_errors=errors,
                      storage="Same-volume hard links to closed originals; not an off-site backup",
                      cases=[entries[k] for k in sorted(entries)])
        write_json(index, report)
        if terminal:
            shutil.copyfile(state_file, archive / "flight_results.json")
            if errors or len(entries) != len(cases):
                raise RuntimeError("campaign incomplete: inspect index.json and flight_results.json")
            # Large reads are deferred until *after* the last flight.
            sums = {}
            for entry in entries.values():
                dest = archive / entry["folder"]
                total = 0
                for name in entry["sqlite_files"]:
                    with sqlite3.connect(f"file:{dest / 'rosbag' / name}?mode=ro", uri=True) as db:
                        if db.execute("pragma quick_check").fetchone() != ("ok",):
                            raise ValueError(f"damaged bag: {dest} / {name}")
                        total += db.execute("select count(*) from messages").fetchone()[0]
                if total != entry["rosbag_messages"]:
                    raise ValueError(f"rosbag count mismatch: {dest}")
                for f in sorted(dest.rglob("*")):
                    if f.is_file():
                        sums[str(f.relative_to(archive))] = digest(f)
            write_json(archive / "sha256.json", sums)
            write_json(index, dict(report, integrity="SQLite quick_check + message counts; SHA-256 for case files"))
            return
        if args.once:
            return
        time.sleep(20)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("result", "archive", "rootfs", "plan"):
        p.add_argument(f"--{key}", required=True, type=Path)
    p.add_argument("--series", required=True)
    p.add_argument("--once", action="store_true")
    main(p.parse_args())
